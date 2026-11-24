"""EVACS continuous city demo: SUMO (headless) -> TraCI -> Flask -> Leaflet.

Place roads.net.xml + cars.rou.xml in ../scenario (or set EVACS_SCENARIO_DIR).
The route file is used
ONLY as a library of valid routes; vehicles are injected dynamically via TraCI.
"""
from __future__ import annotations

import glob
import json
import os
import random
import threading
import time
import traceback
import xml.etree.ElementTree as ET
from pathlib import Path

from flask import Flask, jsonify, render_template, request
from gps_push import GpsBroadcaster

# Only the background worker talks to TraCI. Flask request handlers read a
# cached snapshot and update settings; they never call traci directly.
import traci

ROOT = Path(__file__).resolve().parent
# 실험 파일(도로망·경로)은 코드와 분리해 ../scenario 에 둔다.
# 다른 시나리오를 쓰려면 EVACS_SCENARIO_DIR 로 폴더를 지정한다.
SCENARIO_DIR = Path(os.environ.get("EVACS_SCENARIO_DIR") or ROOT.parent / "scenario").resolve()
NET_FILE = SCENARIO_DIR / "roads.net.xml"
ROUTE_FILE = SCENARIO_DIR / "cars.rou.xml"
STEP_SECONDS = 1.0
MAX_ROAD_FEATURES = 20000


def load_scenario_config(path: Path) -> dict:
    """시나리오 폴더의 `evacs.json`(선택). 그 시나리오에 고정된 기본값을 담는다.

    환경변수 > 이 파일 > 코드 기본값 순서로 적용한다. 시나리오마다 다른 값
    (긴급차량 자동 생성 여부, 기준 교차로 등)을 실행 명령에 매번 적지 않게 하려는 것이다.
    """
    if not path.is_file():
        return {}
    try:
        with path.open(encoding="utf-8") as handle:
            config = json.load(handle)
        if not isinstance(config, dict):
            raise ValueError("객체(JSON object)가 아닙니다.")
        print(f"[EVACS] 시나리오 설정 적용: {path} {sorted(config)}", flush=True)
        return config
    except (OSError, ValueError) as error:
        print(f"[EVACS] 시나리오 설정 무시({path}): {error}", flush=True)
        return {}


SCENARIO_CONFIG = load_scenario_config(SCENARIO_DIR / "evacs.json")


def scenario_setting(env_name: str, key: str, default, cast):
    raw = os.environ.get(env_name)
    if raw not in (None, ""):
        return cast(raw)
    if key in SCENARIO_CONFIG:
        return cast(SCENARIO_CONFIG[key])
    return default
# 교차로 상세 탭: 기준점 반경 이 거리(m) 안의 차로만 하나씩 따로 그린다.
# 단, net 전체 차로 수가 FOCUS_FULL_NET_LANES 이하면(= 교차로만 잘라낸 시나리오)
# 반경을 무시하고 전부 그린다. 그러지 않으면 축소했을 때 차로가 그려지지 않은
# 구간에 차량만 떠 있어 "도로 밖에 차가 있다"처럼 보인다.
FOCUS_RADIUS = scenario_setting("EVACS_FOCUS_RADIUS", "focusRadius", 350.0, float)
FOCUS_FULL_NET_LANES = scenario_setting(
    "EVACS_FOCUS_FULL_NET_LANES", "focusFullNetLanes", 4000, int)
FOCUS_JUNCTION = scenario_setting("EVACS_FOCUS_JUNCTION", "focusJunction", "", str)
# SUMO Adapter를 2번 TraCI 클라이언트로 붙일 때 2로 올린다(기본 1 = 기존 동작).
NUM_CLIENTS = int(os.environ.get("EVACS_NUM_CLIENTS", "1"))
TRACI_PORT = int(os.environ.get("EVACS_TRACI_PORT", "8813"))
# 긴급차량. 항상 이 대수를 유지하도록 빠지면 다시 투입한다(0이면 자동 생성 안 함 =
# 대시보드에서 수동 투입한 차량만 긴급차량으로 돌아다닌다).
EMERGENCY_TARGET = scenario_setting("EVACS_EMERGENCY_TARGET", "emergencyTarget", 3, int)
EMERGENCY_TYPE = "emergency"
EMERGENCY_PREFIX = "EVACS_EMG_"

app = Flask(__name__)
gps_broadcaster = GpsBroadcaster()
mutex = threading.Lock()
play = threading.Event()
play.set()

settings = {
    "target": 60,          # desired vehicles driving / waiting to enter
    "interval": 1.5,      # minimum simulated seconds between injection requests
    "speed": 1.0,         # simulated seconds per wall-clock second
}
state = {
    "status": "starting", "time": 0.0, "vehicles": [],
    "on_road": 0, "pending": 0, "spawned_total": 0,
    "arrived_total": 0, "routes": 0, "error": None,
}
road_geojson = {"type": "FeatureCollection", "features": []}
road_ready = False
# 교차로 상세 탭용. 차로 하나당 feature 하나.
focus_geojson = {"type": "FeatureCollection", "features": []}
focus_center = None   # {"lat":…, "lon":…, "junction":…, "radius":…}
focus_ready = False


def find_proj_data() -> None:
    """macOS EclipseSUMO .pkg commonly bundles proj.db in a nested framework."""
    current = os.environ.get("PROJ_DATA", "")
    if current and (Path(current) / "proj.db").is_file():
        return
    patterns = [
        "/Library/Frameworks/EclipseSUMO.framework/**/share/proj/proj.db",
        "/opt/homebrew/share/proj/proj.db",
        "/usr/local/share/proj/proj.db",
    ]
    for pattern in patterns:
        files = glob.glob(pattern, recursive=True)
        if files:
            parent = str(Path(files[0]).parent)
            os.environ["PROJ_DATA"] = parent
            os.environ["PROJ_LIB"] = parent
            print(f"[PROJ] {parent}", flush=True)
            return


def route_templates(path: Path) -> list[tuple[str, ...]]:
    """Read explicit valid edge routes from randomTrips-generated *.rou.xml.

    Supports top-level <route edges=...> and <vehicle><route edges=...></route></vehicle>.
    Unrouted <trip> requests are intentionally not supported: use -r with
    randomTrips to generate the routed cars.rou.xml file.
    """
    root = ET.parse(path).getroot()
    unique = set()
    result = []
    for element in root.iter("route"):
        edges = tuple(element.attrib.get("edges", "").split())
        if len(edges) < 1 or edges in unique:
            continue
        unique.add(edges)
        result.append(edges)
    return result


def get_roads() -> dict:
    """Convert SUMO lane shapes to true WGS84 coordinates via TraCI."""
    features = []
    cache = {}
    root = ET.parse(NET_FILE).getroot()
    for edge in root.findall("edge"):
        if edge.get("function") == "internal" or edge.get("id", "").startswith(":"):
            continue
        lane = edge.find("lane")
        if lane is None or not lane.get("shape"):
            continue
        coordinates = []
        for point in lane.get("shape").split():
            parts = point.split(",")
            xy = (float(parts[0]), float(parts[1]))
            if xy not in cache:
                cache[xy] = traci.simulation.convertGeo(*xy)
            lon, lat = cache[xy]
            coordinates.append([lon, lat])
        if len(coordinates) >= 2:
            features.append({
                "type": "Feature",
                "properties": {"id": edge.get("id"), "lanes": len(edge.findall("lane"))},
                "geometry": {"type": "LineString", "coordinates": coordinates},
            })
        if len(features) >= MAX_ROAD_FEATURES:
            break
    return {"type": "FeatureCollection", "features": features}


def _lane_allows_car(lane: ET.Element, edge: ET.Element) -> bool:
    """SUMO allow/disallow 속성에서 승용차 통행 가능 여부만 뽑는다."""
    for element in (lane, edge):
        allow = element.get("allow")
        if allow is not None:
            return "passenger" in allow.split() or "all" in allow.split()
        disallow = element.get("disallow")
        if disallow is not None:
            return "passenger" not in disallow.split() and "all" not in disallow.split()
    return True


def pick_focus_junction(root: ET.Element) -> tuple[str, float, float] | None:
    """상세 보기의 기준 교차로. 유입 차로가 가장 많은 신호등 교차로를 고른다.

    EVACS_FOCUS_JUNCTION으로 net의 junction id를 직접 지정하면 그걸 쓴다.
    신호등이 하나도 없는 net이면 유입 차로가 가장 많은 교차로로 떨어진다.
    """
    best = None
    for junction in root.findall("junction"):
        jid = junction.get("id", "")
        if jid.startswith(":"):
            continue
        inc = len(junction.get("incLanes", "").split())
        if FOCUS_JUNCTION:
            if jid != FOCUS_JUNCTION:
                continue
            return jid, float(junction.get("x")), float(junction.get("y"))
        # 신호등 교차로를 항상 우선한다(유입 차로가 더 많은 비신호 교차로가 있어도).
        rank = (junction.get("type") == "traffic_light", inc)
        if best is None or rank > best[0]:
            best = (rank, jid, float(junction.get("x")), float(junction.get("y")))
    if best is None:
        return None
    return best[1], best[2], best[3]


def get_focus_lanes() -> tuple[dict, dict | None]:
    """기준 교차로 반경 FOCUS_RADIUS 안의 차로를 '하나씩 따로' GeoJSON으로 만든다.

    get_roads()는 엣지당 lane 0 하나만 그려서 차로를 구분할 수 없다. 이쪽은
    차로마다 feature를 만들고 index/width를 실어보내 UI가 개별 차로로 그린다.
    """
    root = ET.parse(NET_FILE).getroot()
    picked = pick_focus_junction(root)
    if picked is None:
        return {"type": "FeatureCollection", "features": []}, None
    jid, jx, jy = picked

    all_lanes = sum(len(edge.findall("lane")) for edge in root.findall("edge"))
    # 작은 net(교차로만 잘라낸 시나리오)이면 반경으로 자르지 않고 전부 그린다.
    whole_net = all_lanes <= FOCUS_FULL_NET_LANES

    features = []
    cache = {}

    def to_geo(x: float, y: float) -> list[float]:
        if (x, y) not in cache:
            cache[(x, y)] = traci.simulation.convertGeo(x, y)
        lon, lat = cache[(x, y)]
        return [lon, lat]

    for edge in root.findall("edge"):
        internal = edge.get("function") == "internal" or edge.get("id", "").startswith(":")
        for lane in edge.findall("lane"):
            shape = lane.get("shape")
            if not shape:
                continue
            points = []
            for point in shape.split():
                parts = point.split(",")
                points.append((float(parts[0]), float(parts[1])))
            # 교차로에서 반경 밖이면 통째로 제외(일부만 걸치는 차로는 포함).
            if not whole_net and all((x - jx) ** 2 + (y - jy) ** 2 > FOCUS_RADIUS ** 2 for x, y in points):
                continue
            features.append({
                "type": "Feature",
                "properties": {
                    "id": lane.get("id"),
                    "edge": edge.get("id"),
                    "index": int(lane.get("index", "0")),
                    "lanes": len(edge.findall("lane")),
                    "width": float(lane.get("width", "3.2")),
                    "speed": round(float(lane.get("speed", "0")) * 3.6),
                    "internal": internal,
                    "car": _lane_allows_car(lane, edge),
                },
                "geometry": {"type": "LineString", "coordinates": [to_geo(x, y) for x, y in points]},
            })

    lon, lat = traci.simulation.convertGeo(jx, jy)
    center = {
        "lat": lat, "lon": lon, "junction": jid,
        "radius": None if whole_net else FOCUS_RADIUS,
        "wholeNet": whole_net,
        "scenario": SCENARIO_DIR.name,
        "netLanes": all_lanes,
    }
    return {"type": "FeatureCollection", "features": features}, center


def worker() -> None:
    global road_geojson, road_ready, focus_geojson, focus_center, focus_ready
    connected = False
    try:
        if not NET_FILE.is_file():
            raise FileNotFoundError(f"도로망 파일 없음: {NET_FILE}")
        if not ROUTE_FILE.is_file():
            raise FileNotFoundError(f"경로 파일 없음: {ROUTE_FILE}")

        templates = route_templates(ROUTE_FILE)
        if not templates:
            raise ValueError("cars.rou.xml에 route edges가 없습니다. randomTrips.py -r 옵션으로 재생성하세요.")

        find_proj_data()
        # SUMO Adapter(EVACS-SUMO-Adapter)를 두 번째 TraCI 클라이언트로 붙이려면
        # EVACS_NUM_CLIENTS=2 로 실행한다. 이 경우 SUMO는 모든 클라이언트가
        # simulationStep()을 호출해야 한 스텝 진행하며, app.py가 1번(스텝 주도)이다.
        sumo_cmd = [
            "sumo", "-n", str(NET_FILE),
            "--step-length", str(STEP_SECONDS),
            "--no-step-log", "true",
        ]
        if NUM_CLIENTS > 1:
            sumo_cmd += ["--num-clients", str(NUM_CLIENTS)]
        traci.start(sumo_cmd, port=TRACI_PORT)
        if NUM_CLIENTS > 1:
            traci.setOrder(1)
            print(
                f"[EVACS] TraCI 다중 클라이언트 모드: port={TRACI_PORT}, clients={NUM_CLIENTS}. "
                "어댑터가 접속할 때까지 시뮬레이션이 진행되지 않습니다.",
                flush=True,
            )
        else:
            print(
                f"[EVACS] TraCI 단독 모드: port={TRACI_PORT}. SUMO Adapter는 접속할 수 없습니다. "
                "붙이려면 EVACS_NUM_CLIENTS=2 로 다시 실행하세요.",
                flush=True,
            )
        connected = True

        # Do NOT pass cars.rou.xml to SUMO: the same sample route would otherwise
        # also spawn its original, finite set of cars automatically.
        registered = []
        for i, edges in enumerate(templates):
            route_id = f"evacs_route_{i}"
            try:
                traci.route.add(route_id, list(edges))
                registered.append(route_id)
            except traci.TraCIException:
                continue
        if not registered:
            raise RuntimeError("SUMO에 등록 가능한 차량 경로가 없습니다. roads.net.xml과 cars.rou.xml을 같은 지역에서 생성했는지 확인하세요.")

        # 긴급차량용 vType 등록. SUMO Adapter는 typeID가 "emergency"로 시작하는지로
        # 일반/긴급을 구분하므로 이름을 바꾸려면 state_collector.py도 같이 고쳐야 한다.
        # 주의: SUMO 내장 bluelight device는 일부러 켜지 않는다. 그걸 켜면 SUMO가
        # 알아서 주변 차량을 비키게 해버려서 EVACS 양보 로직이 동작했는지 알 수 없다.
        try:
            traci.vehicletype.copy("DEFAULT_VEHTYPE", EMERGENCY_TYPE)
            traci.vehicletype.setVehicleClass(EMERGENCY_TYPE, "emergency")
            traci.vehicletype.setColor(EMERGENCY_TYPE, (220, 38, 38, 255))
            traci.vehicletype.setSpeedFactor(EMERGENCY_TYPE, 1.3)
            print(f"[EVACS] 긴급차량 vType 등록: {EMERGENCY_TYPE} (목표 {EMERGENCY_TARGET}대)", flush=True)
        except traci.TraCIException as error:
            raise RuntimeError(f"긴급차량 vType 등록 실패: {error}") from error

        roads = get_roads()
        lanes, center = get_focus_lanes()
        with mutex:
            road_geojson = roads
            road_ready = True
            focus_geojson = lanes
            focus_center = center
            focus_ready = center is not None
            state.update(status="running", routes=len(registered))
        print(f"[EVACS] 도로 {len(roads['features'])}개, 차량 경로 {len(registered)}개 등록", flush=True)
        if center:
            scope = "net 전체" if center["wholeNet"] else f"반경 {FOCUS_RADIUS:.0f}m"
            print(
                f"[EVACS] 교차로 상세: {center['junction']} "
                f"({center['lat']:.5f},{center['lon']:.5f}) {scope}, "
                f"차로 {len(lanes['features'])}개",
                flush=True,
            )
            if not center["wholeNet"]:
                print(
                    "[EVACS] 전체 도시 시나리오입니다. 교차로 탭에는 기준 교차로 반경 안의 차량만 "
                    "보이므로 대부분 비어 있습니다. 교차로 실험은 "
                    "EVACS_SCENARIO_DIR=../scenario-inhadae 로 실행하세요.",
                    flush=True,
                )

        pending: dict[str, float] = {}
        vehicle_seq = 0
        emergency_seq = 0
        spawned = 0
        arrived = 0
        next_spawn = 0.0
        rng = random.Random(42)
        while True:  # never end just because no cars remain
            if not play.is_set():
                time.sleep(0.1)
                continue

            tick_start = time.monotonic()
            traci.simulationStep()
            now = traci.simulation.getTime()
            departed = traci.simulation.getDepartedIDList()
            for vehicle_id in departed:
                pending.pop(vehicle_id, None)
            arrived += traci.simulation.getArrivedNumber()
            live_ids = traci.vehicle.getIDList()

            with mutex:
                target = settings["target"]
                interval = settings["interval"]
                speed = settings["speed"]

            # SUMO may postpone injection when the selected departure lane is full.
            # Track pending injections to prevent an unbounded queue.
            pending_limit = max(10, min(50, target // 3))
            if target <= 0:
                pending_limit = 0
            if (now >= next_spawn and
                    len(live_ids) + len(pending) < target and
                    len(pending) < pending_limit):
                route_id = rng.choice(registered)
                vehicle_id = f"EVACS_CAR_{vehicle_seq:06d}"
                vehicle_seq += 1
                try:
                    traci.vehicle.add(
                        vehID=vehicle_id,
                        routeID=route_id,
                        depart="now",
                        departLane="best",
                        departSpeed="max",
                    )
                    pending[vehicle_id] = now
                    spawned += 1
                except traci.TraCIException as error:
                    print(f"[SUMO] 차량 투입 보류: {error}", flush=True)
                next_spawn = now + interval

            # 긴급차량은 목표 대수를 항상 유지한다. 일반 차량 목표(target)와
            # 투입 간격(interval)에 영향을 받지 않고 빠지는 즉시 다시 넣는다.
            live_emergency = [vid for vid in live_ids if vid.startswith(EMERGENCY_PREFIX)]
            if len(live_emergency) + sum(
                1 for vid in pending if vid.startswith(EMERGENCY_PREFIX)
            ) < EMERGENCY_TARGET:
                route_id = rng.choice(registered)
                vehicle_id = f"{EMERGENCY_PREFIX}{emergency_seq:03d}"
                emergency_seq += 1
                try:
                    traci.vehicle.add(
                        vehID=vehicle_id,
                        routeID=route_id,
                        typeID=EMERGENCY_TYPE,
                        depart="now",
                        departLane="best",
                        departSpeed="max",
                    )
                    pending[vehicle_id] = now
                    spawned += 1
                    print(f"[EVACS] 긴급차량 투입: {vehicle_id}", flush=True)
                except traci.TraCIException as error:
                    print(f"[SUMO] 긴급차량 투입 보류: {error}", flush=True)

            vehicles = []
            for vehicle_id in live_ids:
                x, y = traci.vehicle.getPosition(vehicle_id)
                lon, lat = traci.simulation.convertGeo(x, y)
                vehicles.append({
                    "id": vehicle_id,
                    "lat": lat,
                    "lon": lon,
                    "speed": round(traci.vehicle.getSpeed(vehicle_id) * 3.6, 1),
                    "speedMps": traci.vehicle.getSpeed(vehicle_id),
                    "heading": round(traci.vehicle.getAngle(vehicle_id), 1),
                    "class": traci.vehicle.getVehicleClass(vehicle_id),
                    # 교차로 상세 탭에서 어느 차로에 있는지 보여주기 위해 싣는다.
                    "edge": traci.vehicle.getRoadID(vehicle_id),
                    "laneIndex": traci.vehicle.getLaneIndex(vehicle_id),
                })
            with mutex:
                state.update(
                    status="running", time=now, vehicles=vehicles,
                    on_road=len(vehicles), pending=len(pending),
                    spawned_total=spawned, arrived_total=arrived,
                )
            gps_broadcaster.publish({
                "status": "running",
                "simulationTime": now,
                "vehicles": [
                    {
                        "vehicleId": vehicle["id"],
                        "latitude": vehicle["lat"],
                        "longitude": vehicle["lon"],
                        "speedMps": vehicle["speedMps"],
                        "headingDegrees": vehicle["heading"],
                    }
                    for vehicle in vehicles
                ],
            })

            # Wall-clock pacing: at 1x, 1 simulated second / approx 1 real second.
            # Do not accumulate CPU work on top of a fixed sleep every frame.
            remaining = STEP_SECONDS / speed - (time.monotonic() - tick_start)
            if remaining > 0:
                time.sleep(remaining)
    except traci.FatalTraCIError as exc:
        # 다중 클라이언트 모드에서 SUMO Adapter(2번 클라이언트)가 끊기면
        # SUMO가 통째로 종료되고 app.py도 여기로 떨어진다. TraCI의 구조적 제약이라
        # app.py 쪽에서 복구할 방법이 없다. 어댑터와 함께 다시 시작해야 한다.
        message = (
            f"SUMO와의 TraCI 연결이 끊겼습니다 ({exc}). "
            "다중 클라이언트 모드에서는 SUMO Adapter가 종료되면 SUMO도 함께 종료됩니다. "
            "app.py와 어댑터를 모두 다시 시작하세요."
            if NUM_CLIENTS > 1
            else f"SUMO와의 TraCI 연결이 끊겼습니다 ({exc})."
        )
        print(f"[EVACS] {message}", flush=True)
        with mutex:
            state.update(status="error", error=message)
    except Exception as exc:
        traceback.print_exc()
        with mutex:
            state.update(status="error", error=f"{type(exc).__name__}: {exc}")
    finally:
        if connected:
            try:
                traci.close()
            except Exception:
                pass


@app.get("/")
def index():
    return render_template("index.html")


@app.get("/api/roads")
def roads():
    with mutex:
        return jsonify({"ready": road_ready, "roads": road_geojson if road_ready else None})


@app.get("/api/lanes")
def lanes():
    """교차로 상세 탭: 차로 하나당 feature 하나인 GeoJSON."""
    with mutex:
        return jsonify({
            "ready": focus_ready,
            "center": focus_center,
            "lanes": focus_geojson if focus_ready else None,
        })


@app.get("/api/state")
def get_state():
    with mutex:
        result = dict(state)
        result["settings"] = dict(settings)
        if result["status"] == "running" and not play.is_set():
            result["status"] = "paused"
    return jsonify(result)


@app.get("/api/gps")
def gps_adapter():
    """Small vehicle GPS feed; TraCI is accessed only by the worker above."""
    with mutex:
        return jsonify({
            "status": "paused" if state["status"] == "running" and not play.is_set() else state["status"],
            "simulationTime": state["time"],
            "vehicles": [
                {
                    "vehicleId": vehicle["id"],
                    "latitude": vehicle["lat"],
                    "longitude": vehicle["lon"],
                    "speedMps": vehicle["speedMps"],
                    "headingDegrees": vehicle["heading"],
                }
                for vehicle in state["vehicles"]
            ],
        })


@app.post("/api/control")
def control():
    body = request.get_json(silent=True) or {}
    action = body.get("action")
    if action not in ("pause", "resume"):
        return jsonify(error="action은 pause 또는 resume이어야 합니다."), 400
    with mutex:
        if state["status"] != "running":
            return jsonify(error="현재 시뮬레이션을 제어할 수 없습니다."), 409
        if action == "pause":
            play.clear()
        else:
            play.set()
    return jsonify(ok=True)


@app.post("/api/settings")
def update_settings():
    body = request.get_json(silent=True) or {}
    proposed = {}
    try:
        if "target" in body:
            target = int(body["target"])
            if not (0 <= target <= 500):
                raise ValueError("목표 차량 수는 0~500대 사이여야 합니다.")
            proposed["target"] = target
        if "interval" in body:
            interval = float(body["interval"])
            if not (0.5 <= interval <= 60):
                raise ValueError("차량 생성 간격은 0.5~60초 사이여야 합니다.")
            proposed["interval"] = interval
        if "speed" in body:
            speed = float(body["speed"])
            if speed not in (0.5, 1.0, 2.0, 5.0, 10.0):
                raise ValueError("지원 속도는 0.5x, 1x, 2x, 5x, 10x입니다.")
            proposed["speed"] = speed
    except (TypeError, ValueError) as error:
        return jsonify(error=str(error)), 400

    if not proposed:
        return jsonify(error="변경할 설정이 없습니다."), 400
    with mutex:
        settings.update(proposed)
        result = dict(settings)
    return jsonify(ok=True, settings=result)


if __name__ == "__main__":
    # 도커로 띄울 때는 컨테이너 밖에서 붙어야 하므로 0.0.0.0 이 필요하다.
    # 기본값은 기존과 같은 127.0.0.1.
    BIND_HOST = os.environ.get("EVACS_BIND_HOST", "127.0.0.1")
    print(f"[EVACS] 시나리오 폴더: {SCENARIO_DIR}", flush=True)
    print(f"[EVACS] 필요한 파일: {NET_FILE.name}, {ROUTE_FILE.name}", flush=True)
    threading.Thread(
        target=gps_broadcaster.serve,
        kwargs={"host": BIND_HOST},
        name="GPS-WebSocket",
        daemon=True,
    ).start()
    thread = threading.Thread(target=worker, name="SUMO-TraCI", daemon=True)
    thread.start()
    app.run(host=BIND_HOST, port=8000, debug=False, use_reloader=False, threaded=True)
