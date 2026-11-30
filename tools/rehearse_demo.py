"""시연영상용 "최적의 경우" 파라미터를 찾는 리허설 스크립트.

app.py(Flask + 지도 UI + TraCI 다중 클라이언트)를 띄우지 않고, 같은 투입 루프만
헤드리스로 재현해서 **배경 차량 target / 투입 간격 / 긴급차량 speedMode** 조합을
연달아 돌려 보고 지표를 뽑는다. 영상 촬영 자체는 도커 스택(seoki/evacs-sumo:*)으로
하고, 여기서 나온 값을 compose 환경변수 / 시나리오 evacs.json / POST /api/settings
로 넣는다.

파라미터 탐색은 호스트 SUMO로 돌리는 게 빠르고(맥은 arm64 네이티브), **영상에 자막으로
넣을 최종 수치는 촬영에 쓸 sumo-sim 이미지 안에서 다시 잰다** — 이미지는 traci 1.28.0,
맥은 1.27.1이라 같은 시드에서도 숫자가 조금 다르다. amd64 이미지를 맥에서 돌리면
에뮬레이션이라 몇 배 느리니 반복 탐색에는 쓰지 않는다.

    # 탐색 (호스트)
    cd EVACS-Test/EVACS-SUMO-Continuous
    ../../evacs-sumo-adapter/python-adapter/.venv/bin/python tools/rehearse_demo.py \
      --scenario ../scenario-inhadae-wide --targets 40,70,100 --repeats 2

    # 확정값 재측정 (촬영에 쓸 이미지 안에서)
    cd evacs-sumo-adapter
    docker compose run --rm --no-deps sumo-sim \
      python3 tools/rehearse_demo.py --scenario ../scenario-inhadae-wide --targets 70

양보(2단계) 효과는 서버 체인(Emergency-Worker → Alert-Worker → ws-server → 클라이언트)
없이는 재현할 수 없으므로, 이 스크립트는 **어댑터의 양보 규칙만 TraCI로 모사**한다
(긴급차량과 같은 엣지·같은 차로의 차량에 반응 지연 후 오른쪽 우선 차선변경).
따라서 ON/OFF 숫자는 "실스택 측정값"이 아니라 **파라미터를 고르기 위한 대리 지표**다.
영상에 쓸 최종 수치는 도커 스택에서 다시 재야 한다.

## 실측으로 확인된 제약 (inhadae-wide, 2026-11)

- **투입 간격을 1초 미만으로 줘도 아무 변화가 없다.** app.py 루프는 스텝당 최대 1대를
  넣고 `--step-length`가 1초라, interval 0.2/0.4/1.0이 전부 "매 스텝 1대"로 같아진다
  (실제로 0.2와 0.4 결과가 소수점까지 동일했다). 밀도를 더 올리려면 warmup을 늘리거나
  시나리오를 좁혀야 한다.
- **target을 올려도 평균 주행 대수는 ~175대에서 멈춘다**(wide 시나리오의 삽입·수용 한계).
  target 250과 450이 같은 결과를 낸다. 그래서 요약에 "평균 N대 < target" 경고를 넣었다.
- **정지 비율 30% 이상의 혼잡에서는 양보 효과가 지표로 잡히지 않는다.** 옆 차로도 막혀
  `couldChangeLane`이 거짓이 되어 지시가 10건 내외로 떨어지고, 대기시간 차이가 노이즈에
  묻힌다(3시드 평균 80.7s → 80.3s). 설계상으로도 정체에서 양보 반응은 `CHANGE_LANE`
  하나뿐이라 옮겨갈 공간이 없다 — 시연은 "차는 있지만 흐르는" 중간 밀도로 잡아야 한다.

## 리허설 결론 (inhadae-wide, 3시드 평균, warmup 400 / limit 900)

촬영 프리셋: **target 120 / interval 1.0** — 실제 평균 116대, 배경 39km/h, 정지 27%로
화면이 흐르면서도 차가 충분히 많고, 긴급차량은 2분 안에 목적지에 도착한다.
target 180 이상은 포화(정지 34%+, teleport 발생)라 영상에서 "멈춘 지도"로 보인다.

영상에 넣을 대조 비교는 **양보 ON/OFF가 아니라 speedMode 7 vs 31**로 간다
(양보 대리 지표는 차이가 3s 수준으로 노이즈에 묻힌다):

    speedMode 31 (일반 차량과 같은 준법 주행): 소요 172.3s, 대기 53.3s, 평균 40.0km/h
    speedMode  7 (EVACS 긴급차량 주행):        소요 117.7s, 대기 12.7s, 평균 58.3km/h
    → 소요 32% 단축, 신호·정체 대기 76% 감소

    # 대조군 재현
    tools/rehearse_demo.py --targets 120 --intervals 1.0 --repeats 3 \
      --yield-mode off --speed-mode 31
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, cast

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SCENARIO = ROOT.parent / "scenario-inhadae-wide"
STEP_SECONDS = 1.0
EMERGENCY_TYPE = "emergency"
EMERGENCY_ID = "EVACS_EMG_CALL_DEMO"

# app.py의 DEFAULT_DEPOTS와 같은 좌표(scenario/map.osm의 amenity=fire_station).
DEFAULT_ORIGIN = (37.454087, 126.648956)   # 용현소방파출소
DEFAULT_DEST = (37.447700, 126.653200)     # 인하대 정문


def find_proj_data() -> None:
    """macOS EclipseSUMO는 proj.db가 중첩 프레임워크 안에 있어 convertGeo가 깨진다."""
    current = os.environ.get("PROJ_DATA", "")
    if current and (Path(current) / "proj.db").is_file():
        return
    for pattern in (
        "/Library/Frameworks/EclipseSUMO.framework/**/share/proj/proj.db",
        "/opt/homebrew/share/proj/proj.db",
        "/usr/local/share/proj/proj.db",
    ):
        files = glob.glob(pattern, recursive=True)
        if files:
            parent = str(Path(files[0]).parent)
            os.environ["PROJ_DATA"] = parent
            os.environ["PROJ_LIB"] = parent
            return


def route_templates(path: Path) -> list[tuple[str, ...]]:
    """app.py와 같은 방식으로 cars.rou.xml의 route edges를 읽는다."""
    root = ET.parse(path).getroot()
    unique: set[tuple[str, ...]] = set()
    result: list[tuple[str, ...]] = []
    for element in root.iter("route"):
        edges = tuple(element.attrib.get("edges", "").split())
        if not edges or edges in unique:
            continue
        unique.add(edges)
        result.append(edges)
    return result


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    radius = 6371000.0
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    d_phi = phi2 - phi1
    d_lambda = math.radians(lon2 - lon1)
    a = math.sin(d_phi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(d_lambda / 2) ** 2
    return 2 * radius * math.asin(math.sqrt(a))


def snap_to_drivable_edge(traci, lat: float, lon: float) -> tuple[str, float]:
    """app.py의 snap_to_drivable_edge 축약판. 교차로 내부 엣지는 주변을 훑어 피한다."""

    def snap(plat: float, plon: float) -> tuple[str, float]:
        edge, pos, lane = traci.simulation.convertRoad(
            plon, plat, isGeo=True, vClass="passenger")
        slon, slat = traci.simulation.convert2D(edge, pos, lane, toGeo=True)
        return edge, haversine_m(lat, lon, slat, slon)

    edge, distance = snap(lat, lon)
    if not edge.startswith(":"):
        return edge, distance
    best: tuple[str, float] | None = None
    for radius_m in (20, 40, 80):
        for bearing in range(0, 360, 45):
            theta = math.radians(bearing)
            plat = lat + (radius_m * math.cos(theta)) / 111320
            plon = lon + (radius_m * math.sin(theta)) / (111320 * math.cos(math.radians(lat)))
            try:
                candidate = snap(plat, plon)
            except Exception:
                continue
            if candidate[0].startswith(":"):
                continue
            if best is None or candidate[1] < best[1]:
                best = candidate
        if best:
            return best
    return edge, distance


class YieldSimulator:
    """어댑터(ClientReactionCoordinator + DriverBehaviorModel)의 양보 규칙만 모사한다.

    실스택에서는 Emergency-Worker가 대상 차량을 고르고 Alert-Worker가 알림을 발행하지만,
    파라미터 탐색에는 "같은 엣지·같은 차로의 앞차가 반응 지연 뒤 비킨다"는 핵심만 있으면
    충분하다. 규칙은 어댑터와 같다: 긴급차량 차로가 아니면 아무 것도 하지 않고,
    같은 차로면 오른쪽 우선 → 없으면 왼쪽 → 둘 다 없으면 포기.
    """

    def __init__(self, traci, reaction_s: float, ahead_m: float, hold_s: float) -> None:
        self.traci = traci
        self.reaction_s = reaction_s
        self.ahead_m = ahead_m
        self.hold_s = hold_s
        self.scheduled: dict[str, float] = {}   # 차량 → 반응 시각
        self.acted: dict[str, float] = {}       # 차량 → 마지막 지시 시각
        self.alerts = 0
        self.actions = 0
        self.no_action = 0

    def step(self, emergency_id: str, now: float) -> None:
        traci = self.traci
        try:
            edge = cast(str, traci.vehicle.getRoadID(emergency_id))
            if edge.startswith(":"):
                return
            emg_lane = cast(int, traci.vehicle.getLaneIndex(emergency_id))
            emg_pos = cast(float, traci.vehicle.getLanePosition(emergency_id))
            lane_count = cast(int, traci.edge.getLaneNumber(edge))
        except Exception:
            return

        for lane_index in range(lane_count):
            try:
                members = traci.lane.getLastStepVehicleIDs(f"{edge}_{lane_index}")
            except Exception:
                continue
            for vid in members:
                if vid == emergency_id:
                    continue
                try:
                    if cast(str, traci.vehicle.getTypeID(vid)).startswith(EMERGENCY_TYPE):
                        continue
                    gap = cast(float, traci.vehicle.getLanePosition(vid)) - emg_pos
                except Exception:
                    continue
                if not 0 <= gap <= self.ahead_m:
                    continue
                if vid not in self.scheduled and now - self.acted.get(vid, -1e9) > self.hold_s:
                    self.scheduled[vid] = now + self.reaction_s
                    self.alerts += 1

        for vid, due in list(self.scheduled.items()):
            if now < due:
                continue
            self.scheduled.pop(vid, None)
            self._react(vid, emg_lane, now)

    def _react(self, vid: str, avoid_lane: int, now: float) -> None:
        traci = self.traci
        try:
            edge = cast(str, traci.vehicle.getRoadID(vid))
            if edge.startswith(":"):
                return
            index = cast(int, traci.vehicle.getLaneIndex(vid))
            lane_count = cast(int, traci.edge.getLaneNumber(edge))
        except Exception:
            return
        # 긴급차량 차로가 아니면 움직이지 않는다(움직이면 오히려 그 차로로 들어간다).
        if index != avoid_lane:
            self.no_action += 1
            return
        for direction in (-1, 1):  # 오른쪽(0=최우측) 우선 → 없으면 왼쪽
            target = index + direction
            if not 0 <= target < lane_count:
                continue
            try:
                if not traci.vehicle.couldChangeLane(vid, direction):
                    continue
                traci.vehicle.changeLane(vid, target, self.hold_s)
            except Exception:
                continue
            self.acted[vid] = now
            self.actions += 1
            return
        self.no_action += 1


def run_once(args, target: int, interval: float, yield_on: bool, seed: int) -> dict[str, Any]:
    """한 조건을 끝까지 돌리고 지표를 돌려준다. SUMO는 매 런마다 새로 띄운다."""
    import random
    import traci

    scenario = Path(args.scenario).resolve()
    net_file = scenario / "roads.net.xml"
    route_file = scenario / "cars.rou.xml"

    traci.start(
        [
            "sumo", "-n", str(net_file),
            "--step-length", str(STEP_SECONDS),
            "--no-step-log", "true",
            "--collision.action", "warn",
            "--seed", str(seed),
        ],
        port=args.port,
    )
    result: dict[str, Any] = {
        "target": target, "interval": interval, "yield": yield_on, "seed": seed,
        "speedMode": args.speed_mode,
    }
    try:
        templates = route_templates(route_file)
        registered: list[str] = []
        for i, edges in enumerate(templates):
            try:
                traci.route.add(f"evacs_route_{i}", list(edges))
                registered.append(f"evacs_route_{i}")
            except traci.TraCIException:
                continue
        if not registered:
            raise RuntimeError("등록 가능한 경로가 없다 (net과 rou를 같은 지역에서 만들었는지 확인)")

        # 긴급차량 vType — app.py와 같은 설정.
        traci.vehicletype.copy("DEFAULT_VEHTYPE", EMERGENCY_TYPE)
        traci.vehicletype.setVehicleClass(EMERGENCY_TYPE, "emergency")
        traci.vehicletype.setSpeedFactor(EMERGENCY_TYPE, args.speed_factor)
        traci.vehicletype.setAccel(EMERGENCY_TYPE, args.accel)
        traci.vehicletype.setTau(EMERGENCY_TYPE, max(args.tau, STEP_SECONDS))

        rng = random.Random(seed)
        yielder = YieldSimulator(traci, args.reaction, args.ahead, args.hold) if yield_on else None

        pending: dict[str, float] = {}
        emergency_flags: dict[str, bool] = {}
        stopped_since: dict[str, float] = {}
        vehicle_seq = 0
        next_spawn = 0.0
        collisions = 0
        teleports = 0

        inject_at = args.warmup
        injected = False
        inject_time = 0.0
        emg_arrived = False
        emg_wait_s = 0.0
        emg_speed_sum = 0.0
        emg_samples = 0
        emg_distance = 0.0
        route_plan: dict[str, Any] = {}

        bg_speed_sum = 0.0
        bg_stopped = 0
        bg_samples = 0
        on_road_sum = 0
        measure_steps = 0

        max_time = args.warmup + args.limit
        while True:
            traci.simulationStep()
            now = cast(float, traci.simulation.getTime())
            if now > max_time:
                break

            collisions += cast(int, traci.simulation.getCollidingVehiclesNumber())
            teleports += cast(int, traci.simulation.getStartingTeleportNumber())
            for vid in traci.simulation.getDepartedIDList():
                pending.pop(vid, None)
                try:
                    if cast(str, traci.vehicle.getTypeID(vid)).startswith(EMERGENCY_TYPE):
                        emergency_flags[vid] = True
                        traci.vehicle.setSpeedMode(vid, args.speed_mode)
                except traci.TraCIException:
                    continue
            if injected and EMERGENCY_ID in traci.simulation.getArrivedIDList():
                emg_arrived = True
                result["emergencyTravelS"] = round(now - inject_time, 1)
                break

            live_ids = cast(tuple[str, ...], traci.vehicle.getIDList())

            # 배경 차량 투입 — app.py의 루프와 같은 조건식.
            pending_limit = 0 if target <= 0 else max(10, min(50, target // 3))
            if (now >= next_spawn and len(live_ids) + len(pending) < target
                    and len(pending) < pending_limit):
                vid = f"EVACS_CAR_{vehicle_seq:06d}"
                vehicle_seq += 1
                try:
                    traci.vehicle.add(vehID=vid, routeID=rng.choice(registered),
                                      depart="now", departLane="best", departSpeed="max")
                    pending[vid] = now
                except traci.TraCIException:
                    pass
                next_spawn = now + interval

            # 긴급차량 수동 투입(대시보드 POST /api/emergency와 같은 경로 계산).
            if not injected and now >= inject_at:
                origin_edge, origin_d = snap_to_drivable_edge(traci, *args.origin)
                dest_edge, dest_d = snap_to_drivable_edge(traci, *args.dest)
                route = cast(Any, traci.simulation.findRoute(
                    origin_edge, dest_edge, vType=EMERGENCY_TYPE, routingMode=0))
                if not route.edges:
                    raise RuntimeError(
                        f"경로 없음: {origin_edge} → {dest_edge}. 목적지 좌표를 바꿔라.")
                traci.route.add("evacs_emg_demo", list(route.edges))
                traci.vehicle.add(vehID=EMERGENCY_ID, routeID="evacs_emg_demo",
                                  typeID=EMERGENCY_TYPE, depart="now",
                                  departLane="best", departSpeed="max")
                injected = True
                inject_time = now
                route_plan = {
                    "originEdge": origin_edge, "originSnapM": round(origin_d, 1),
                    "destEdge": dest_edge, "destSnapM": round(dest_d, 1),
                    "edges": len(route.edges),
                    "distanceM": round(getattr(route, "length", 0.0) or 0.0),
                    "freeFlowS": round(getattr(route, "travelTime", 0.0) or 0.0, 1),
                }
                continue

            if not injected:
                continue

            # 측정 구간 = 긴급차량 투입 이후.
            measure_steps += 1
            on_road_sum += len(live_ids)
            for vid in live_ids:
                try:
                    speed = cast(float, traci.vehicle.getSpeed(vid))
                except traci.TraCIException:
                    continue
                if vid == EMERGENCY_ID:
                    emg_speed_sum += speed
                    emg_samples += 1
                    if speed < 0.1:
                        emg_wait_s += STEP_SECONDS
                    continue
                bg_speed_sum += speed
                bg_samples += 1
                if speed < 0.1:
                    bg_stopped += 1

            if EMERGENCY_ID in live_ids:
                try:
                    emg_distance = cast(float, traci.vehicle.getDistance(EMERGENCY_ID))
                except traci.TraCIException:
                    pass
                # app.py의 "빈 차로 활용" 넛지도 같이 재현한다(설정 그대로).
                if args.empty_lane:
                    nudge_to_empty_lane(traci, EMERGENCY_ID, stopped_since, now, args)
                if yielder is not None:
                    yielder.step(EMERGENCY_ID, now)

        result.update(route_plan)
        result["emergencyArrived"] = emg_arrived
        result.setdefault("emergencyTravelS", None)
        result["emergencyWaitS"] = round(emg_wait_s, 1)
        result["emergencyMeanKmh"] = round(
            (emg_speed_sum / emg_samples) * 3.6, 1) if emg_samples else 0.0
        result["emergencyDistanceM"] = round(emg_distance)
        result["bgMeanKmh"] = round((bg_speed_sum / bg_samples) * 3.6, 1) if bg_samples else 0.0
        result["bgStopRatio"] = round(bg_stopped / bg_samples, 3) if bg_samples else 0.0
        result["onRoadAvg"] = round(on_road_sum / measure_steps, 1) if measure_steps else 0.0
        result["collisions"] = collisions
        result["teleports"] = teleports
        if yielder is not None:
            result["yieldAlerts"] = yielder.alerts
            result["yieldActions"] = yielder.actions
            result["yieldNoAction"] = yielder.no_action
        return result
    finally:
        try:
            traci.close()
        except Exception:
            pass


def nudge_to_empty_lane(traci, vehicle_id: str, stopped_since: dict[str, float],
                        now: float, args) -> None:
    """app.py의 nudge_emergency_to_empty_lane 축약판 (왼쪽 먼저, 완전히 빈 차로만)."""
    try:
        if cast(float, traci.vehicle.getSpeed(vehicle_id)) > 0.5:
            stopped_since.pop(vehicle_id, None)
            return
        since = stopped_since.setdefault(vehicle_id, now)
        if now - since < args.empty_lane_hold:
            return
        edge = cast(str, traci.vehicle.getRoadID(vehicle_id))
        if edge.startswith(":"):
            return
        lane_count = cast(int, traci.edge.getLaneNumber(edge))
        index = cast(int, traci.vehicle.getLaneIndex(vehicle_id))
        for direction in (1, -1):
            target = index + direction
            if not 0 <= target < lane_count:
                continue
            if cast(int, traci.lane.getLastStepVehicleNumber(f"{edge}_{target}")) > 0:
                continue
            if not traci.vehicle.couldChangeLane(vehicle_id, direction):
                continue
            traci.vehicle.changeLane(vehicle_id, target, args.empty_lane_duration)
            stopped_since.pop(vehicle_id, None)
            return
    except Exception:
        stopped_since.pop(vehicle_id, None)


def latlon(raw: str) -> tuple[float, float]:
    lat, lon = raw.split(",")
    return float(lat), float(lon)


Combo = tuple[int, float, bool]


def summarize(rows: list[dict[str, Any]]) -> dict[Combo, dict[str, Any]]:
    """(target, interval, yield)별 평균. 도착 못한 런은 travel 평균에서 뺀다."""
    groups: dict[Combo, list[dict[str, Any]]] = {}
    for row in rows:
        groups.setdefault((row["target"], row["interval"], row["yield"]), []).append(row)

    def mean(values: list[float]) -> float | None:
        return round(sum(values) / len(values), 1) if values else None

    out: dict[Combo, dict[str, Any]] = {}
    for key, items in groups.items():
        travel = [r["emergencyTravelS"] for r in items if r.get("emergencyTravelS")]
        out[key] = {
            "runs": len(items),
            "arrived": sum(1 for r in items if r.get("emergencyArrived")),
            "travelS": mean(travel),
            "waitS": mean([r["emergencyWaitS"] for r in items]),
            "emgKmh": mean([r["emergencyMeanKmh"] for r in items]),
            "bgKmh": mean([r["bgMeanKmh"] for r in items]),
            "bgStop": mean([r["bgStopRatio"] * 100 for r in items]),
            "onRoad": mean([r["onRoadAvg"] for r in items]),
            "actions": mean([float(r.get("yieldActions", 0)) for r in items]),
            "collisions": sum(r["collisions"] for r in items),
            "teleports": sum(r["teleports"] for r in items),
        }
    return out


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scenario", default=str(DEFAULT_SCENARIO),
                        help="시나리오 디렉터리 (기본 ../scenario-inhadae-wide)")
    parser.add_argument("--targets", default="40,70,100",
                        help="배경 차량 target 후보 (쉼표 구분)")
    parser.add_argument("--repeats", type=int, default=1, help="조합별 반복 횟수(시드 변경)")
    parser.add_argument("--seed", type=int, default=42, help="첫 런의 시드")
    parser.add_argument("--intervals", default="1.5",
                        help="배경 차량 투입 간격 후보(초, 쉼표 구분). "
                             "target만 올려도 이 값이 병목이면 밀도가 안 올라간다")
    parser.add_argument("--warmup", type=float, default=240.0,
                        help="긴급차량 투입 전 채우기 시간(시뮬 초)")
    parser.add_argument("--limit", type=float, default=900.0,
                        help="투입 후 최대 관측 시간(시뮬 초)")
    parser.add_argument("--origin", type=latlon, default=DEFAULT_ORIGIN,
                        metavar="LAT,LON", help="차고지 좌표")
    parser.add_argument("--dest", type=latlon, default=DEFAULT_DEST,
                        metavar="LAT,LON", help="목적지 좌표(대시보드 클릭 지점)")
    parser.add_argument("--yield-mode", default="both", choices=("on", "off", "both"),
                        help="양보 모사 ON/OFF/둘 다 (대조 지표)")
    parser.add_argument("--speed-mode", type=int, default=7,
                        help="긴급차량 speedMode (7=신호 무시, 31=준법 대조군)")
    parser.add_argument("--speed-factor", type=float, default=1.3)
    parser.add_argument("--accel", type=float, default=4.0)
    parser.add_argument("--tau", type=float, default=1.0)
    parser.add_argument("--reaction", type=float, default=1.5, help="운전자 반응 지연(초)")
    parser.add_argument("--ahead", type=float, default=120.0, help="양보 대상 전방 거리(m)")
    parser.add_argument("--hold", type=float, default=15.0, help="차선변경 유지(초)")
    parser.add_argument("--empty-lane", action="store_true", default=True,
                        help="app.py의 긴급차량 빈 차로 활용 재현(기본 on)")
    parser.add_argument("--no-empty-lane", dest="empty_lane", action="store_false")
    parser.add_argument("--empty-lane-hold", type=float, default=2.0)
    parser.add_argument("--empty-lane-duration", type=float, default=10.0)
    parser.add_argument("--port", type=int, default=8897, help="전용 TraCI 포트")
    parser.add_argument("--out", default="rehearse-demo.json", help="결과 JSON 경로")
    args = parser.parse_args()

    scenario = Path(args.scenario).resolve()
    for name in ("roads.net.xml", "cars.rou.xml"):
        if not (scenario / name).is_file():
            print(f"FAIL 파일 없음: {scenario / name}")
            return 1
    args.scenario = str(scenario)

    find_proj_data()
    targets = [int(t) for t in args.targets.split(",") if t.strip()]
    intervals = [float(i) for i in args.intervals.split(",") if i.strip()]
    modes = {"on": [True], "off": [False], "both": [False, True]}[args.yield_mode]

    out_path = Path(args.out).resolve()
    rows: list[dict[str, Any]] = []
    if out_path.is_file():
        try:
            rows = json.loads(out_path.read_text()).get("runs", [])
        except ValueError:
            rows = []

    total = len(targets) * len(intervals) * len(modes) * args.repeats
    done = 0
    for target in targets:
      for interval in intervals:
        for yield_on in modes:
            for repeat in range(args.repeats):
                seed = args.seed + repeat
                done += 1
                label = (f"target={target} interval={interval} "
                         f"yield={'on' if yield_on else 'off'} seed={seed}")
                print(f"\n[{done}/{total}] {label} — SUMO 기동(net 로딩에 수십 초)", flush=True)
                try:
                    row = run_once(args, target, interval, yield_on, seed)
                except Exception as error:  # 한 조합이 깨져도 나머지는 계속 돈다
                    print(f"  ERROR {error}", flush=True)
                    rows.append({"target": target, "interval": interval,
                                 "yield": yield_on, "seed": seed, "error": str(error)})
                else:
                    rows.append(row)
                    print(
                        "  긴급: 소요 {travel}s 대기 {wait}s 평균 {kmh}km/h 도착={arrived} | "
                        "배경: {bg}km/h 정지 {stop:.0%} 평균 {road}대 | "
                        "양보 {act} | 충돌 {col} 텔레포트 {tp}".format(
                            travel=row.get("emergencyTravelS") or "미도착",
                            wait=row["emergencyWaitS"], kmh=row["emergencyMeanKmh"],
                            arrived=row["emergencyArrived"], bg=row["bgMeanKmh"],
                            stop=row["bgStopRatio"], road=row["onRoadAvg"],
                            act=row.get("yieldActions", "-"),
                            col=row["collisions"], tp=row["teleports"]),
                        flush=True)
                # 중간에 끊겨도 결과가 남게 매 런마다 쓴다.
                out_path.write_text(json.dumps(
                    {"scenario": scenario.name, "args": {
                        k: (list(v) if isinstance(v, tuple) else v)
                        for k, v in vars(args).items()},
                     "runs": rows}, ensure_ascii=False, indent=2))

    print(f"\n결과 파일: {out_path}")
    summary = summarize([r for r in rows if "error" not in r])
    if not summary:
        return 1

    print("\n=== 요약 (조합별 평균) ===")
    header = (f"{'target':>6} {'간격':>5} {'양보':>4} {'런':>3} {'도착':>4} {'소요s':>7} {'대기s':>7} "
              f"{'긴급km/h':>8} {'배경km/h':>8} {'정지%':>6} {'평균대수':>7} {'양보지시':>7} "
              f"{'충돌':>4} {'TP':>4}")
    print(header)
    for (target, interval, yield_on) in sorted(summary):
        s = summary[(target, interval, yield_on)]
        print(f"{target:>6} {interval:>5} {'on' if yield_on else 'off':>4} {s['runs']:>3} "
              f"{s['arrived']:>4} {str(s['travelS']):>7} {str(s['waitS']):>7} "
              f"{str(s['emgKmh']):>8} {str(s['bgKmh']):>8} "
              f"{(s['bgStop'] or 0):>6.1f} {str(s['onRoad']):>7} {str(s['actions']):>7} "
              f"{s['collisions']:>4} {s['teleports']:>4}")

    print("\n=== 시연에 쓸 조합 판정 ===")
    print("기준: (1) 양보 ON에서 긴급차량이 끝까지 도착 (2) 양보 지시가 실제로 발생 "
          "(3) 배경 정지 비율 45% 미만(= 화면이 포화로 멈춰 보이지 않음) "
          "(4) ON/OFF 대기시간 차이가 큼")
    best: tuple[float, int, float] | None = None
    for target in targets:
      for interval in intervals:
        on = summary.get((target, interval, True))
        off = summary.get((target, interval, False))
        if not on:
            continue
        verdicts: list[str] = []
        if on["arrived"] < on["runs"]:
            verdicts.append("긴급차량 미도착 런 있음(관측 시간/포화 확인)")
        if not on["actions"]:
            verdicts.append("양보 지시 0건 — 긴급차량 차로에 앞차가 없다"
                            "(target을 올리고 --intervals를 줄여 밀도를 높여라)")
        if (on["bgStop"] or 0) >= 45:
            verdicts.append(f"배경 정지 {on['bgStop']:.0f}% — 포화로 화면이 멈춰 보인다")
        # 실제 평균 대수가 target에 한참 못 미치면 병목은 target이 아니다
        # (투입 간격·warmup·네트워크 수용량). target만 올려도 화면은 그대로다.
        if (on["onRoad"] or 0) < target * 0.8:
            verdicts.append(
                f"평균 {on['onRoad']}대 < target {target} — 병목은 target이 아니라 "
                f"투입 간격({interval}s)/warmup/네트워크 수용량이다")
        gain = None
        if off and off["waitS"] is not None and on["waitS"] is not None:
            gain = off["waitS"] - on["waitS"]
            if gain <= 0:
                verdicts.append(
                    f"양보 ON이 대기시간 {-gain:.1f}s 더 걸렸다 — 대리 지표의 한계이거나 "
                    "반응 지연(--reaction)/유지시간(--hold)/대상 범위(--ahead)가 안 맞는다")
        line = (f"  target={target} interval={interval}: "
                + ("OK" if not verdicts else " / ".join(verdicts)))
        if gain is not None:
            label = "감소" if gain > 0 else "증가"
            line += f" | 양보로 대기시간 {abs(gain):.1f}s {label}"
        print(line)
        if not verdicts and gain is not None and gain > 0 and (best is None or gain > best[0]):
            best = (gain, target, interval)
    if best:
        gain, target, interval = best
        print(f"\n추천: 배경 차량 target={target}, 투입 간격 {interval}s "
              f"(양보로 대기시간 {gain:.1f}s 감소)")
        print("  촬영 스택(도커)에 넣는 방법:")
        print(f"    curl -s -X POST :8000/api/settings -H 'Content-Type: application/json' "
              f"-d '{{\"target\":{target},\"interval\":{interval}}}'   # 재기동 불필요")
        print(f"    대조군(양보 없음) 컷: 시나리오 evacs.json의 emergencySpeedMode를 31로 "
              f"두거나 긴급차량 알림을 끈 상태로 같은 target에서 1회 더 촬영")
    else:
        print("\n추천 없음 — target 후보를 넓히거나(--targets) --warmup/--limit을 늘려라.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
