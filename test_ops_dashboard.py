"""Regression tests for the local, read-only operations dashboard."""

from __future__ import annotations

import json
import io
import importlib.util
import time
import unittest
from datetime import datetime, timezone
from pathlib import Path
from unittest.mock import patch
from urllib.error import HTTPError

from ops_snapshot import OpsSnapshotReader, _default_http_get


class FakeRedis:
    def __init__(self) -> None:
        self.active_key: str | None = None
        self.stream_count: int | None = None

    def scan_iter(self, **_kwargs):
        raise AssertionError("dashboard must read dispatch:active, not SCAN the whole keyspace")

    def sscan(self, key: str, *, cursor: int, count: int):
        self.active_key = key
        self.assert_count = count
        return 0, {b"active", b"completed"}

    def hgetall(self, key: str):
        states = {
            "dispatch:active:state": {
                b"status": b"DISPATCHED", b"emergencyVehicleId": b"EVACS_EMG_1", b"routeVersion": b"3",
                b"acceptedRoute": json.dumps({"route": {"estimatedTravelSeconds": 42, "distanceM": 350}}).encode(),
            },
            "dispatch:completed:state": {b"status": b"COMPLETED", b"emergencyVehicleId": b"EVACS_EMG_2"},
        }
        return states[key]

    def get(self, key: str):
        return json.dumps({"car-1": {"targetVehicleId": "car-1"}}).encode() if key == "dispatch:active:decisions" else None

    def xrevrange(self, _stream: str, _maximum: str, _minimum: str, *, count: int):
        self.stream_count = count
        return [
            (b"2-0", [b"event", json.dumps({
                "eventType": "YIELD_ALERT_CLEAR_REQUESTED",
                "occurredAt": "2026-11-19T00:00:02Z",
                "payload": {"dispatchId": "active", "targetVehicleId": "car-1"},
            }).encode()]),
            (b"1-0", [b"event", b"not-json"]),
        ]

    def xlen(self, stream: str):
        return {"stream:emergency-worker:dlq": 2, "stream:alert:event": 9}[stream]

    def xinfo_groups(self, stream: str):
        groups = {
            "stream:vehicle:state": [{b"name": b"emergency-worker:vehicle-state", b"pending": 0, b"lag": 3}],
            "stream:vehicle:location": [{b"name": b"location-worker", b"pending": 1, b"lag": 4}],
        }
        return groups[stream]


class OpsSnapshotReaderTest(unittest.TestCase):
    def test_snapshot_keeps_healthy_emergency_worker_when_location_readiness_times_out(self):
        """Removing source isolation would hide a healthy worker from the operator."""
        def http_get(url: str, _timeout: float):
            if "location" in url:
                raise TimeoutError("location timed out")
            return {"ready": True, "reasons": [], "degraded": ["GRAPH_UNAVAILABLE"]}

        reader = OpsSnapshotReader(
            "redis://unused",
            "http://location/readyz",
            "http://emergency/readyz",
            redis_factory=lambda _url, **_kwargs: FakeRedis(),
            http_get=http_get,
            now=lambda: datetime(2026, 11, 19, tzinfo=timezone.utc),
        )

        snapshot = reader.snapshot()

        self.assertFalse(snapshot["workers"]["location"]["ok"])
        self.assertIn("timed out", snapshot["workers"]["location"]["error"])
        self.assertTrue(snapshot["workers"]["emergency"]["ok"])
        self.assertTrue(snapshot["workers"]["emergency"]["ready"])
        self.assertEqual(snapshot["alerts"], [{
            "eventType": "YIELD_ALERT_CLEAR_REQUESTED",
            "occurredAt": "2026-11-19T00:00:02Z",
            "dispatchId": "active",
            "targetVehicleId": "car-1",
        }])
        self.assertEqual(snapshot["malformedAlertCount"], 1)
        self.assertEqual(snapshot["dispatches"], [{
            "dispatchId": "active", "status": "DISPATCHED", "emergencyVehicleId": "EVACS_EMG_1",
            "yieldTargetVehicleIds": ["car-1"], "route": {"version": 3, "estimatedTravelSeconds": 42, "distanceM": 350},
        }])
        self.assertEqual(snapshot["streams"]["emergencyInput"], {
            "available": True, "pending": 0, "lag": 3, "group": "emergency-worker:vehicle-state",
        })
        self.assertEqual(snapshot["streams"]["locationInput"], {"available": True, "pending": 1, "lag": 4, "group": "location-worker"})
        self.assertEqual(snapshot["streams"]["deadLetterCount"], 2)
        self.assertEqual(snapshot["sources"]["redis"], {"ok": True})
        self.assertEqual(snapshot["observedAt"], "2026-11-19T00:00:00Z")

    def test_snapshot_reads_the_bounded_active_dispatch_set_and_alerts(self):
        """Scanning every terminal dispatch could make the dashboard unusable as history grows."""
        redis = FakeRedis()
        reader = OpsSnapshotReader(
            "redis://unused", "http://location/readyz", "http://emergency/readyz",
            redis_factory=lambda _url, **_kwargs: redis,
            http_get=lambda _url, _timeout: {"ready": True},
        )

        reader.snapshot()

        self.assertEqual(redis.active_key, "dispatch:active")
        self.assertEqual(redis.assert_count, 50)
        self.assertEqual(redis.stream_count, 50)

    def test_workers_are_polled_in_parallel_and_keep_readiness_details(self):
        """Serial polling hides a healthy worker behind another worker's timeout."""
        def http_get(url: str, _timeout: float):
            time.sleep(.08)
            return {"ready": url.endswith("emergency/readyz"), "edgeDensity": "disabled:table-not-configured", "pending": 2}

        reader = OpsSnapshotReader(
            "redis://unused", "http://location/readyz", "http://emergency/readyz",
            redis_factory=lambda _url, **_kwargs: FakeRedis(), http_get=http_get,
        )
        started = time.monotonic()
        snapshot = reader.snapshot()

        self.assertLess(time.monotonic() - started, .14)
        self.assertEqual(snapshot["workers"]["location"]["details"]["pending"], 2)
        self.assertEqual(snapshot["workers"]["emergency"]["details"]["edgeDensity"], "disabled:table-not-configured")

    def test_malformed_non_utf8_field_name_is_skipped_without_hiding_valid_alerts(self):
        """Decoding an unrelated broken stream field must not mark Redis itself unavailable."""
        class BrokenFieldRedis(FakeRedis):
            def xrevrange(self, _stream, _maximum, _minimum, *, count):
                self.stream_count = count
                return [(b"3-0", {b"\xff": b"broken", b"event": json.dumps({
                    "eventType": "YIELD_ALERT_REQUESTED", "occurredAt": "2026-11-19T00:00:03Z",
                    "payload": {"dispatchId": "active", "targetVehicleId": "car-2"},
                }).encode()})]

        snapshot = OpsSnapshotReader(
            "redis://unused", "http://location/readyz", "http://emergency/readyz",
            redis_factory=lambda _url, **_kwargs: BrokenFieldRedis(), http_get=lambda *_: {"ready": True},
        ).snapshot()

        self.assertTrue(snapshot["sources"]["redis"]["ok"])
        self.assertEqual(snapshot["alerts"][0]["targetVehicleId"], "car-2")


class ReadinessHttpErrorTest(unittest.TestCase):
    def test_readiness_503_body_is_preserved_as_structured_unready_data(self):
        """Dropping a reachable worker's 503 body hides the reason an operator needs."""
        body = io.BytesIO(b'{"ready":false,"reasons":["REDIS_DOWN"]}')
        error = HTTPError("http://worker/readyz", 503, "unavailable", {}, body)
        with patch("ops_snapshot.urlopen", side_effect=error):
            payload = _default_http_get("http://worker/readyz", .1)

        self.assertEqual(payload, {"ready": False, "reasons": ["REDIS_DOWN"]})


class RedisFailureTest(unittest.TestCase):
    def test_snapshot_returns_http_source_status_when_redis_is_unavailable(self):
        """A Redis outage must not turn the entire local SUMO page into a 500."""
        reader = OpsSnapshotReader(
            "redis://unused", "http://location/readyz", "http://emergency/readyz",
            redis_factory=lambda _url, **_kwargs: (_ for _ in ()).throw(ConnectionError("redis down")),
            http_get=lambda _url, _timeout: {"ready": True},
        )

        snapshot = reader.snapshot()

        self.assertEqual(snapshot["sources"]["redis"], {"ok": False, "error": "redis down"})
        self.assertEqual(snapshot["dispatches"], [])
        self.assertEqual(snapshot["alerts"], [])
        self.assertTrue(snapshot["workers"]["location"]["ok"])
        self.assertTrue(snapshot["workers"]["emergency"]["ok"])


class RedisClientShapeTest(unittest.TestCase):
    def test_snapshot_reads_the_mapping_field_shape_returned_by_real_redis_py(self):
        """Treating redis-py's stream mapping as a positional list hides every Redis observation."""
        class RedisPyShape(FakeRedis):
            def xrevrange(self, _stream: str, _maximum: str, _minimum: str, *, count: int):
                self.stream_count = count
                return [(b"3-0", {b"event": json.dumps({
                    "eventType": "YIELD_ALERT_REQUESTED",
                    "occurredAt": "2026-11-19T00:00:03Z",
                    "payload": {"dispatchId": "active", "targetVehicleId": "car-2"},
                }).encode()})]

        reader = OpsSnapshotReader(
            "redis://unused", "http://location/readyz", "http://emergency/readyz",
            redis_factory=lambda _url, **_kwargs: RedisPyShape(),
            http_get=lambda _url, _timeout: {"ready": True},
        )

        snapshot = reader.snapshot()

        self.assertEqual(snapshot["sources"]["redis"], {"ok": True})
        self.assertEqual(snapshot["alerts"][0]["targetVehicleId"], "car-2")


class OpsSnapshotRouteTest(unittest.TestCase):
    def test_snapshot_route_returns_a_reader_payload_without_turning_source_errors_into_http_errors(self):
        """Removing the route or propagating a source error would blank the operations panel."""
        from app import app

        class Reader:
            def snapshot(self):
                return {
                    "observedAt": "2026-11-19T00:00:00Z",
                    "sources": {"redis": {"ok": False, "error": "redis down"}},
                    "workers": {}, "streams": {}, "dispatches": [], "alerts": [],
                    "malformedAlertCount": 0,
                }

        app.config["OPS_SNAPSHOT_READER"] = Reader()
        response = app.test_client().get("/api/ops/snapshot")

        self.assertEqual(response.status_code, 200)
        self.assertFalse(response.get_json()["sources"]["redis"]["ok"])


class OpsDashboardPageTest(unittest.TestCase):
    def test_index_exposes_an_operations_panel_without_replacing_sumo_controls(self):
        """Removing the panel or existing controls would leave operators blind or unable to run SUMO."""
        from app import app

        page = app.test_client().get("/").get_data(as_text=True)

        self.assertIn("워커 현황", page)
        self.assertIn('id="ops-workers"', page)
        self.assertIn('id="ops-alerts"', page)
        self.assertIn("/api/ops/snapshot", page)
        self.assertIn("Location 입력", page)
        self.assertIn('id="apply"', page)
        self.assertIn("/api/state", page)


class OpsDashboardVerifierTest(unittest.TestCase):
    @staticmethod
    def _module():
        path = Path(__file__).parent / "tools" / "verify-ops-dashboard.py"
        spec = importlib.util.spec_from_file_location("verify_ops_dashboard", path)
        assert spec and spec.loader
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    @staticmethod
    def _healthy_snapshot() -> dict[str, object]:
        return {
            "sources": {"redis": {"ok": True}},
            "workers": {"location": {"ok": True, "ready": True}, "emergency": {"ok": True, "ready": True}},
            "streams": {
                "locationInput": {"available": True, "pending": 0, "lag": 0},
                "emergencyInput": {"available": True, "pending": 0, "lag": 0},
            },
        }

    def test_verifier_rejects_a_redis_source_outage_even_when_workers_are_ready(self):
        """Worker readiness cannot validate a dashboard that is inventing zero Redis observations."""
        module = self._module()
        snapshot = self._healthy_snapshot()
        snapshot["sources"] = {"redis": {"ok": False, "error": "connection refused"}}

        with self.assertRaisesRegex(RuntimeError, "Redis"):
            module.assert_healthy_workers(snapshot)

    def test_verifier_requires_both_events_for_the_current_scenario_dispatch(self):
        """Old alert history must not make a newly failed scenario look successful."""
        module = self._module()
        snapshot = self._healthy_snapshot()
        snapshot["alerts"] = [
            {"eventType": "YIELD_ALERT_REQUESTED", "dispatchId": "old", "targetVehicleId": "car-old"},
            {"eventType": "YIELD_ALERT_CLEAR_REQUESTED", "dispatchId": "old", "targetVehicleId": "car-old"},
            {"eventType": "YIELD_ALERT_REQUESTED", "dispatchId": "current", "targetVehicleId": "car-1"},
        ]

        with self.assertRaisesRegex(RuntimeError, "current scenario"):
            module.assert_scenario_events(snapshot, "current", "car-1")


if __name__ == "__main__":
    unittest.main()
