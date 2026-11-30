"""Read-only, bounded observability snapshot for the local EVACS sandbox."""

from __future__ import annotations

import json
from datetime import datetime, timezone
from concurrent.futures import ThreadPoolExecutor
from typing import Any, Callable
from urllib.error import HTTPError
from urllib.request import urlopen

MAX_DISPATCHES = 50
ALERT_READ_COUNT = 50
ACTIVE_DISPATCHES_KEY = "dispatch:active"
EMERGENCY_STATE_STREAM = "stream:vehicle:state"
EMERGENCY_STATE_GROUP = "emergency-worker:vehicle-state"
LOCATION_INPUT_STREAM = "stream:vehicle:location"
LOCATION_INPUT_GROUP = "location-worker"
ALERT_STREAM = "stream:alert:event"
DLQ_STREAM = "stream:emergency-worker:dlq"


def _text(value: bytes | str | None) -> str:
    if value is None:
        return ""
    return value.decode(errors="replace") if isinstance(value, bytes) else str(value)


def _default_redis_factory(url: str, **kwargs: Any):
    # Keep unit tests dependency-free on the host; the Docker image installs redis.
    import redis

    return redis.Redis.from_url(url, **kwargs)


def _default_http_get(url: str, timeout: float) -> dict[str, Any]:
    try:
        with urlopen(url, timeout=timeout) as response:  # nosec B310: configured local URLs only
            value = json.loads(response.read().decode("utf-8"))
    except HTTPError as error:
        value = json.loads(error.read().decode("utf-8"))
    if not isinstance(value, dict):
        raise ValueError("readiness response must be an object")
    return value


class OpsSnapshotReader:
    def __init__(
        self,
        redis_url: str,
        location_ready_url: str,
        emergency_ready_url: str,
        timeout_seconds: float = 0.5,
        *,
        redis_factory: Callable[..., Any] = _default_redis_factory,
        http_get: Callable[[str, float], dict[str, Any]] = _default_http_get,
        now: Callable[[], datetime] | None = None,
    ) -> None:
        self.redis_url = redis_url
        self.location_ready_url = location_ready_url
        self.emergency_ready_url = emergency_ready_url
        self.timeout_seconds = timeout_seconds
        self.redis_factory = redis_factory
        self.http_get = http_get
        self.now = now or (lambda: datetime.now(timezone.utc))

    def snapshot(self) -> dict[str, object]:
        with ThreadPoolExecutor(max_workers=2, thread_name_prefix="ops-ready") as executor:
            location = executor.submit(self._worker_snapshot, self.location_ready_url)
            emergency = executor.submit(self._worker_snapshot, self.emergency_ready_url)
            workers = {"location": location.result(), "emergency": emergency.result()}
        result: dict[str, object] = {
            "observedAt": self.now().astimezone(timezone.utc).isoformat().replace("+00:00", "Z"),
            "workers": workers,
            "sources": {"redis": {"ok": True}},
            "streams": self._empty_streams(),
            "dispatches": [],
            "alerts": [],
            "malformedAlertCount": 0,
        }
        try:
            client = self.redis_factory(
                self.redis_url,
                socket_connect_timeout=self.timeout_seconds,
                socket_timeout=self.timeout_seconds,
                decode_responses=False,
            )
            redis_result = self._redis_snapshot(client)
            result.update(redis_result)
        except Exception as error:  # an observation outage must not fail the page
            result["sources"] = {"redis": {"ok": False, "error": str(error)}}
        return result

    def _worker_snapshot(self, url: str) -> dict[str, object]:
        try:
            payload = self.http_get(url, self.timeout_seconds)
            return {
                "ok": True,
                "ready": bool(payload.get("ready")),
                "degraded": list(payload.get("degraded", [])),
                "reasons": list(payload.get("reasons", [])),
                "details": payload,
            }
        except Exception as error:
            return {"ok": False, "error": str(error)}

    def _redis_snapshot(self, client: Any) -> dict[str, object]:
        dispatches = self._read_dispatches(client)
        alerts, malformed = self._read_alerts(client)
        return {
            "streams": {
                "locationInput": self._group_status(client, LOCATION_INPUT_STREAM, LOCATION_INPUT_GROUP),
                "emergencyInput": self._group_status(client, EMERGENCY_STATE_STREAM, EMERGENCY_STATE_GROUP),
                "deadLetterCount": int(client.xlen(DLQ_STREAM)),
                "canonicalAlertCount": int(client.xlen(ALERT_STREAM)),
            },
            "dispatches": dispatches,
            "alerts": alerts,
            "malformedAlertCount": malformed,
        }

    def _read_dispatches(self, client: Any) -> list[dict[str, object]]:
        dispatches: list[dict[str, object]] = []
        _cursor, raw_dispatch_ids = client.sscan(ACTIVE_DISPATCHES_KEY, cursor=0, count=MAX_DISPATCHES)
        for raw_dispatch_id in sorted(raw_dispatch_ids)[:MAX_DISPATCHES]:
            dispatch_id = _text(raw_dispatch_id)
            fields = {_text(name): _text(value) for name, value in client.hgetall(f"dispatch:{dispatch_id}:state").items()}
            if fields.get("status") in {"COMPLETED", "FAILED", "CANCELED"}:
                continue
            targets = self._decision_targets(client, dispatch_id)
            dispatches.append({
                "dispatchId": dispatch_id,
                "status": fields.get("status", "UNKNOWN"),
                "emergencyVehicleId": fields.get("emergencyVehicleId", ""),
                "yieldTargetVehicleIds": targets,
                "route": self._route_summary(fields),
            })
        return dispatches

    @staticmethod
    def _decision_targets(client: Any, dispatch_id: str) -> list[str]:
        try:
            raw = client.get(f"dispatch:{dispatch_id}:decisions")
            values = json.loads(_text(raw)) if raw is not None else {}
            if not isinstance(values, dict):
                return []
            return sorted(str(value["targetVehicleId"]) for value in values.values() if isinstance(value, dict)
                          and isinstance(value.get("targetVehicleId"), str))
        except (TypeError, ValueError, json.JSONDecodeError):
            return []

    @staticmethod
    def _route_summary(fields: dict[str, str]) -> dict[str, int] | None:
        try:
            accepted = json.loads(fields.get("acceptedRoute", ""))
            route = accepted["route"]
            return {"version": int(fields.get("routeVersion", "0")),
                    "estimatedTravelSeconds": int(route["estimatedTravelSeconds"]), "distanceM": int(route["distanceM"])}
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            return None

    def _read_alerts(self, client: Any) -> tuple[list[dict[str, str]], int]:
        alerts: list[dict[str, str]] = []
        malformed = 0
        rows = client.xrevrange(ALERT_STREAM, "+", "-", count=ALERT_READ_COUNT)
        for _entry_id, fields in rows:
            event_value = (
                fields.get(b"event") or fields.get("event")
                if isinstance(fields, dict)
                else self._field(fields, "event")
            )
            if event_value is None:
                malformed += 1
                continue
            try:
                event = json.loads(_text(event_value))
                payload = event["payload"]
                alerts.append({
                    "eventType": str(event["eventType"]),
                    "occurredAt": str(event["occurredAt"]),
                    "dispatchId": str(payload["dispatchId"]),
                    "targetVehicleId": str(payload["targetVehicleId"]),
                })
            except (KeyError, TypeError, ValueError, json.JSONDecodeError):
                malformed += 1
        return alerts, malformed

    @staticmethod
    def _field(fields: dict[bytes | str, bytes | str] | list[bytes | str], name: str) -> bytes | str | None:
        if isinstance(fields, dict):
            for field_name, value in fields.items():
                if _text(field_name) == name:
                    return value
            return None
        for index in range(0, len(fields) - 1, 2):
            if _text(fields[index]) == name:
                return fields[index + 1]
        return None

    @staticmethod
    def _group_status(client: Any, stream: str, expected_group: str) -> dict[str, object]:
        try:
            groups = client.xinfo_groups(stream)
        except Exception as error:
            return {"available": False, "group": expected_group, "error": str(error)}
        for group in groups:
            name = _text(group.get(b"name") if b"name" in group else group.get("name"))
            if name == expected_group:
                pending = group.get(b"pending") if b"pending" in group else group.get("pending", 0)
                lag = group.get(b"lag") if b"lag" in group else group.get("lag", 0)
                return {"available": True, "pending": int(pending), "lag": int(lag or 0), "group": name}
        return {"available": False, "group": expected_group, "error": "consumer group not found"}

    @staticmethod
    def _empty_streams() -> dict[str, object]:
        return {
            "locationInput": {"available": False, "group": LOCATION_INPUT_GROUP, "error": "Redis unavailable"},
            "emergencyInput": {"available": False, "group": EMERGENCY_STATE_GROUP, "error": "Redis unavailable"},
            "deadLetterCount": 0,
            "canonicalAlertCount": 0,
        }
