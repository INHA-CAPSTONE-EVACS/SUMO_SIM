"""EVACS continuous city demo: SUMO (headless) -> TraCI -> Flask -> Leaflet.

Place roads.net.xml + cars.rou.xml in ../scenario (or set EVACS_SCENARIO_DIR).
The route file is used
ONLY as a library of valid routes; vehicles are injected dynamically via TraCI.
"""
from __future__ import annotations

import glob
import json
import math
import os
import random
import threading
import tempfile
import time
import traceback
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path

from flask import Flask, jsonify, render_template, request
from gps_push import GpsBroadcaster
from ops_snapshot import OpsSnapshotReader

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
# 대시보드에서 수동 투입한 긴급차량. EMERGENCY_PREFIX로도 시작하므로 어댑터·UI에서는
# 같은 긴급차량이지만, EMERGENCY_TARGET 상시 유지 대수에는 포함하지 않는다
# (수동 투입이 자동 보충을 막아버리면 "넣었는데 전체 대수가 그대로"가 된다).
EMERGENCY_CALL_PREFIX = EMERGENCY_PREFIX + "CALL_"
# 긴급차량 주행 특성. "빨리 간다"가 아니라 "일반 차량과 다르게 간다"가 목적이다.
#
# 모든 특성은 아래 설정 키로 끌 수 있고, 전부 끈 상태(= 대조군, 준법 주행)는
#   emergencySpeedMode: 31, emergencyTlsPreempt: false, emergencyLateralResolution: 0,
#   emergencyUseEmptyLane: false, emergencyJmIgnoreFoeProb: 0
# 이다. A/B 측정은 tools/verify_emergency.py 가 이 키들만 바꿔 돌린다.
#
# 중앙선 침범(lcOpposite)은 여전히 주지 않는다 — 반대 차도 주행은 EVACS 양보 로직과
# 무관하게 혼자 전부 뚫고 가버려서 양보 효과 측정이 불가능해진다.
EMERGENCY_SPEED_FACTOR = scenario_setting(
    "EVACS_EMG_SPEED_FACTOR", "emergencySpeedFactor", 1.3, float)
EMERGENCY_ACCEL = scenario_setting("EVACS_EMG_ACCEL", "emergencyAccel", 4.0, float)
# 앞차와의 최소 시간간격(초). step-length보다 작으면 SUMO가 추돌을 막을 수 없으므로
# 아래 vType 등록에서 step-length까지 끌어올린다.
EMERGENCY_TAU = scenario_setting("EVACS_EMG_TAU", "emergencyTau", 1.0, float)
# TraCI speedMode 비트마스크(기본 31 = 전부 준수).
#   7 = "교차로 우선권 준수"와 "적신호 앞 정지" 비트를 끈 상태
#       → 신호를 무시하고 교차로에 진입한다. 앞차 안전거리 비트는 남겨두므로
#         비켜준 차를 추돌하지는 않는다.
#   31로 두면 일반 차량과 같은 준법 주행 = 대조군 실행.
EMERGENCY_SPEED_MODE = scenario_setting(
    "EVACS_EMG_SPEED_MODE", "emergencySpeedMode", 7, int)


def as_bool(raw) -> bool:
    if isinstance(raw, bool):
        return raw
    return str(raw).strip().lower() in ("1", "true", "yes", "on")


# 멈춘 긴급차량을 "완전히 빈 옆 차로"로 내보낸다. LC2013은 지금 차로가 경로(회전 차로)에
# 맞으면 옆이 비어 있어도 STAY,STRATEGIC으로 버틴다 — 일반 운전자에겐 맞지만 긴급차량에겐
# 틀린 판단이다. 남을 밀어내는 게 아니라 "이미 빈 공간"만 쓰므로, 공간을 만드는 일은
# 그대로 EVACS 양보 알림의 몫으로 남는다.
EMERGENCY_USE_EMPTY_LANE = scenario_setting(
    "EVACS_EMG_USE_EMPTY_LANE", "emergencyUseEmptyLane", True, as_bool)
# 이 시간(초) 이상 멈춰 있어야 비켜 나간다(= 운전자가 판단하는 시간).
EMERGENCY_EMPTY_LANE_HOLD_S = scenario_setting(
    "EVACS_EMG_EMPTY_LANE_HOLD_S", "emergencyEmptyLaneHoldS", 2.0, float)
# 차선변경 유지 시간(초). 지나면 SUMO가 다시 경로에 맞는 차로로 돌아간다.
EMERGENCY_EMPTY_LANE_DURATION_S = scenario_setting(
    "EVACS_EMG_EMPTY_LANE_DURATION_S", "emergencyEmptyLaneDurationS", 10.0, float)

# ---------------------------------------------------------------------------
# 긴급차량 vType XML 파라미터
#
# vType을 TraCI(`vehicletype.copy`)로 만들면 차량모델 기본값만 바꿀 수 있고
# 차선변경(lc*)·교차로(jm*) 파라미터는 **조용히 무시된다**(LC2013은 런타임 변경을
# 거부하고, setParameter는 저장만 되고 반영되지 않는다). 그래서 아래 값들로
# `--additional-files`에 넣을 vType XML을 런타임에 만들어 SUMO에 넘긴다.
# ---------------------------------------------------------------------------
# 운전자 불완전성. 0 = 완벽한 운전자(속도 흔들림 없음).
EMERGENCY_SIGMA = scenario_setting("EVACS_EMG_SIGMA", "emergencySigma", 0.0, float)
# 정지 시 앞차와의 최소 간격(m). 기본 2.5보다 좁게 붙어 큐를 짧게 쓴다.
EMERGENCY_MIN_GAP = scenario_setting("EVACS_EMG_MIN_GAP", "emergencyMinGap", 1.5, float)
# 평시 감속(m/s^2)과 비상 감속. emergencyDecel이 커야 신호 무시 진입 후에도
# 추돌 대신 급제동으로 피한다(--collision.action warn과 함께 동작).
EMERGENCY_DECEL = scenario_setting("EVACS_EMG_DECEL", "emergencyDecel", 6.0, float)
EMERGENCY_EMERGENCY_DECEL = scenario_setting(
    "EVACS_EMG_EMERGENCY_DECEL", "emergencyEmergencyDecel", 9.0, float)
# 1 = 항상 서두른다. 양보 상대가 없을 때 틈을 더 적극적으로 파고든다.
EMERGENCY_IMPATIENCE = scenario_setting(
    "EVACS_EMG_IMPATIENCE", "emergencyImpatience", 1.0, float)

# 교차로 모델(junction model). 비보호 좌회전·합류에서 상대 차량을 무시하고 진입한다.
# jmIgnoreFoeSpeed 이하로 움직이는 상대만 무시하므로(기본 15m/s=54km/h) 고속으로
# 달려오는 차 앞으로 튀어나가지는 않는다.
EMERGENCY_JM_IGNORE_FOE_PROB = scenario_setting(
    "EVACS_EMG_JM_IGNORE_FOE_PROB", "emergencyJmIgnoreFoeProb", 1.0, float)
EMERGENCY_JM_IGNORE_FOE_SPEED = scenario_setting(
    "EVACS_EMG_JM_IGNORE_FOE_SPEED", "emergencyJmIgnoreFoeSpeed", 15.0, float)
# 교차로 내부에 멈춰 있는 상대도 무시(= box를 막고 있는 차 옆으로 빠져나간다).
EMERGENCY_JM_IGNORE_JUNCTION_FOE_PROB = scenario_setting(
    "EVACS_EMG_JM_IGNORE_JUNCTION_FOE_PROB", "emergencyJmIgnoreJunctionFoeProb", 1.0, float)
# 비우선 도로에서 진입할 때 요구하는 최소 차간 시간(초). 기본 1.0보다 짧게.
EMERGENCY_JM_TIMEGAP_MINOR = scenario_setting(
    "EVACS_EMG_JM_TIMEGAP_MINOR", "emergencyJmTimegapMinor", 0.5, float)

# 차선변경 모델. lcStrategicParam을 낮춰 "회전 차로 고집"을 줄이고,
# lcAssertive로 더 작은 틈도 받아들인다. 남의 차로를 빼앗는 능력이 아니라
# "생긴 틈을 더 빨리 쓰는" 쪽이므로 양보 알림의 역할은 그대로 남는다.
EMERGENCY_LC_STRATEGIC = scenario_setting(
    "EVACS_EMG_LC_STRATEGIC", "emergencyLcStrategicParam", 0.5, float)
EMERGENCY_LC_ASSERTIVE = scenario_setting(
    "EVACS_EMG_LC_ASSERTIVE", "emergencyLcAssertive", 2.5, float)
EMERGENCY_LC_SPEED_GAIN = scenario_setting(
    "EVACS_EMG_LC_SPEED_GAIN", "emergencyLcSpeedGain", 2.0, float)
EMERGENCY_LC_IMPATIENCE = scenario_setting(
    "EVACS_EMG_LC_IMPATIENCE", "emergencyLcImpatience", 1.0, float)
# 긴급차량이 남을 위해 양보하는 정도. 0 = 양보하지 않는다(일반 차량 vType은 건드리지 않는다).
EMERGENCY_LC_COOPERATIVE = scenario_setting(
    "EVACS_EMG_LC_COOPERATIVE", "emergencyLcCooperative", 0.0, float)
# 차로 변경 소요 시간(초). 짧을수록 즉시 꺾는다.
EMERGENCY_LC_SIGMA = scenario_setting(
    "EVACS_EMG_LC_SIGMA", "emergencyLcSigma", 0.0, float)

# ---------------------------------------------------------------------------
# 신호 우선권 선점 (TLS preemption)
#
# speedMode 7은 "신호를 무시"하지만 "우선권을 받는" 것은 아니다. 긴급차량이
# 접근하는 진입로를 실제로 녹색으로 바꿔주면 교차 방향이 먼저 비워지므로
# 교차로 안에 갇히는(blocking the box) 상황이 줄어든다.
# ---------------------------------------------------------------------------
EMERGENCY_TLS_PREEMPT = scenario_setting(
    "EVACS_EMG_TLS_PREEMPT", "emergencyTlsPreempt", True, as_bool)
# 이 거리(m) 안으로 들어오면 선점한다.
EMERGENCY_TLS_PREEMPT_DIST_M = scenario_setting(
    "EVACS_EMG_TLS_PREEMPT_DIST_M", "emergencyTlsPreemptDistanceM", 150.0, float)
# 다른 방향이 녹색이었다면 곧바로 바꾸지 않고 황색을 이 시간(초)만큼 거친다.
# 0으로 두면 즉시 전환한다(현실성 없음 + 교차로 내 충돌 위험).
EMERGENCY_TLS_YELLOW_S = scenario_setting(
    "EVACS_EMG_TLS_YELLOW_S", "emergencyTlsYellowS", 3.0, float)
# 녹색을 유지하는 동안 매 스텝 이 값으로 현재 phase 잔여시간을 다시 세팅한다.
EMERGENCY_TLS_HOLD_S = scenario_setting(
    "EVACS_EMG_TLS_HOLD_S", "emergencyTlsHoldS", 15.0, float)
# 긴급차량이 통과(= 더 이상 접근 목록에 없음)한 뒤 원래 프로그램으로 돌아갈 때까지의 유예(초).
EMERGENCY_TLS_RELEASE_S = scenario_setting(
    "EVACS_EMG_TLS_RELEASE_S", "emergencyTlsReleaseS", 3.0, float)

# ---------------------------------------------------------------------------
# 서브레인(측방) 모델
#
# 0보다 크면 SUMO를 `--lateral-resolution`으로 띄운다. 이것만이 "차로 사이로
# 파고든다", "반쯤 비킨 틈으로 바로 들어간다"를 가능하게 한다.
# 주의: 이 옵션은 시뮬레이션 전역이다 — 모든 차량의 차선변경 모델이 SL2015가 되고
# 스텝 비용이 늘어난다. 기존 측정치(LC2013 기준)와는 직접 비교할 수 없다.
# ---------------------------------------------------------------------------
EMERGENCY_LATERAL_RESOLUTION = scenario_setting(
    "EVACS_EMG_LATERAL_RESOLUTION", "emergencyLateralResolution", 0.8, float)
# 서브레인 모드에서 긴급차량의 차로 내 선호 위치. arbitrary = 선호 없음(어디든 쓴다).
EMERGENCY_LAT_ALIGNMENT = scenario_setting(
    "EVACS_EMG_LAT_ALIGNMENT", "emergencyLatAlignment", "arbitrary", str)
# 옆 차량과의 최소 측방 간격(m). 좁을수록 틈을 파고든다.
EMERGENCY_MIN_GAP_LAT = scenario_setting(
    "EVACS_EMG_MIN_GAP_LAT", "emergencyMinGapLat", 0.3, float)
# 측방 이동 속도 상한(m/s)과 서브레인 변경 성향(lcSublane이 크면 측방으로 더 적극적).
EMERGENCY_MAX_SPEED_LAT = scenario_setting(
    "EVACS_EMG_MAX_SPEED_LAT", "emergencyMaxSpeedLat", 1.5, float)
EMERGENCY_LC_SUBLANE = scenario_setting(
    "EVACS_EMG_LC_SUBLANE", "emergencyLcSublane", 3.0, float)
# 빈 차로가 없어 차로 변경이 막혔을 때, 멈춘 긴급차량을 이만큼(m) 측방으로 밀어
# 차로 사이 틈으로 빠져나가게 한다(서브레인 모드에서만 동작).
EMERGENCY_SQUEEZE_LAT_M = scenario_setting(
    "EVACS_EMG_SQUEEZE_LAT_M", "emergencySqueezeLateralM", 1.0, float)
# 서브레인 모드 사용 여부. XML 속성 구성과 측방 이동 가능 여부를 한 곳에서 판정한다.
LATERAL_ENABLED = EMERGENCY_LATERAL_RESOLUTION > 0
# 차고지(소방서) 좌표를 가장 가까운 도로에 붙일 때 허용하는 최대 거리(m).
# 이보다 멀면 그 차고지는 "이 시나리오 밖"으로 보고 쓰지 않는다. 안 막으면
# 교차로만 잘라낸 시나리오에서 엉뚱한 도로에 차가 생긴다.
DEPOT_MAX_SNAP_M = scenario_setting(
    "EVACS_DEPOT_MAX_SNAP_M", "depotMaxSnapM", 400.0, float)
# 출발 차고지 프리셋. 좌표는 scenario/map.osm의 OSM 노드/빌딩 중심에서 뽑았다
# (amenity=fire_station, 인하대병원). EVACS_DEPOTS에 JSON 배열을 주면 교체된다:
#   [{"id":"x","name":"이름","lat":37.4,"lon":126.6}]
DEFAULT_DEPOTS = [
    {"id": "yonghyeon", "name": "용현소방파출소", "lat": 37.454087, "lon": 126.648956},
    {"id": "nambu", "name": "인천남부소방서", "lat": 37.448507, "lon": 126.669030},
    {"id": "sungui", "name": "숭의119안전센터", "lat": 37.465013, "lon": 126.642492},
    {"id": "inha-hospital", "name": "인하대병원", "lat": 37.459144, "lon": 126.633290},
]


def load_depots() -> list[dict]:
    raw = os.environ.get("EVACS_DEPOTS", "").strip()
    source: object
    if raw:
        try:
            source = json.loads(raw)
        except ValueError as error:
            print(f"[EVACS] EVACS_DEPOTS 파싱 실패, 기본 차고지를 씁니다: {error}", flush=True)
            source = DEFAULT_DEPOTS
    else:
        # 시나리오 폴더 evacs.json의 depots → 없으면 코드 기본값.
        source = SCENARIO_CONFIG.get("depots") or DEFAULT_DEPOTS
    try:
        return [
            {"id": str(d["id"]), "name": str(d.get("name") or d["id"]),
             "lat": float(d["lat"]), "lon": float(d["lon"])}
            for d in source  # type: ignore[union-attr]
        ]
    except (TypeError, ValueError, KeyError) as error:
        print(f"[EVACS] 차고지 목록이 올바르지 않아 기본값을 씁니다: {error}", flush=True)
        return [dict(depot) for depot in DEFAULT_DEPOTS]

app = Flask(__name__)
app.config["OPS_SNAPSHOT_READER"] = OpsSnapshotReader(
    os.environ.get("EVACS_REDIS_URL", "redis://127.0.0.1:6401/0"),
    os.environ.get("EVACS_LOCATION_READY_URL", "http://127.0.0.1:18081/readyz"),
    os.environ.get("EVACS_EMERGENCY_READY_URL", "http://127.0.0.1:18082/readyz"),
)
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
    "preempted_tls": [],
}
road_geojson = {"type": "FeatureCollection", "features": []}
road_ready = False
# 교차로 상세 탭용. 차로 하나당 feature 하나.
focus_geojson = {"type": "FeatureCollection", "features": []}
focus_center = None   # {"lat":…, "lon":…, "junction":…, "radius":…}
focus_ready = False
# 긴급차량 수동 투입. Flask 핸들러는 TraCI를 직접 못 부르므로(worker 전용)
# 요청을 큐에 넣고 worker가 다음 스텝에서 처리한 뒤 결과를 Event로 돌려준다.
depots: list[dict] = []     # resolve 결과: id/name/lat/lon/edge/available/reason
depots_ready = False
spawn_queue: list[dict] = []
congestion_queue: list[dict] = []
congestion_vehicles: set[str] = set()
SPAWN_WAIT_SECONDS = 4.0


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


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6371008.8
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = p2 - p1
    dl = math.radians(lon2 - lon1)
    h = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(h))


def snap_to_edge(lat: float, lon: float) -> tuple[str, float, int, float]:
    """위경도를 가장 가까운 차량 주행 가능 엣지에 붙인다 (worker 스레드 전용).

    반환: (edgeID, 엣지 위 위치, laneIndex, 원래 좌표와의 거리 m).
    convertRoad는 네트워크 밖 좌표도 거리 상관없이 '가장 가까운' 엣지로 붙이므로,
    호출한 쪽에서 거리를 보고 버릴 수 있도록 같이 돌려준다.
    """
    edge, pos, lane_index = traci.simulation.convertRoad(lon, lat, isGeo=True, vClass="passenger")
    snapped_lon, snapped_lat = traci.simulation.convert2D(edge, pos, lane_index, toGeo=True)
    return edge, pos, lane_index, haversine_m(lat, lon, snapped_lat, snapped_lon)


def snap_to_drivable_edge(lat: float, lon: float) -> tuple[str, float]:
    """출발·도착으로 쓸 수 있는 일반 엣지에 붙인다. 반환: (edgeID, 원점과의 거리 m).

    클릭 지점이 교차로 한가운데면 convertRoad가 내부 엣지(':'로 시작)를 돌려주는데,
    findRoute는 내부 엣지를 출발·도착으로 받지 못한다. 그래서 주변을 조금씩 벌려가며
    일반 엣지를 다시 찾는다(실제로 교차로를 클릭하면 바로 이 경로를 탄다).
    """
    edge, _pos, _lane, distance = snap_to_edge(lat, lon)
    if not edge.startswith(":"):
        return edge, distance

    best: tuple[str, float] | None = None
    for radius_m in (20, 40, 80):
        for bearing in range(0, 360, 45):
            theta = math.radians(bearing)
            probe_lat = lat + (radius_m * math.cos(theta)) / 111320
            probe_lon = lon + (radius_m * math.sin(theta)) / (111320 * math.cos(math.radians(lat)))
            try:
                probe_edge, probe_pos, probe_lane, _d = snap_to_edge(probe_lat, probe_lon)
            except traci.TraCIException:
                continue
            if probe_edge.startswith(":"):
                continue
            # 거리는 '사용자가 클릭한 지점'에서 재야 UI 메시지가 말이 된다.
            snapped_lon, snapped_lat = traci.simulation.convert2D(
                probe_edge, probe_pos, probe_lane, toGeo=True)
            candidate = (probe_edge, haversine_m(lat, lon, snapped_lat, snapped_lon))
            if best is None or candidate[1] < best[1]:
                best = candidate
        if best:
            return best
    return edge, distance


def resolve_depots(fallback: dict | None) -> list[dict]:
    """차고지 프리셋을 네트워크의 엣지로 해석한다 (worker 스레드 전용).

    쓸 수 있는 차고지가 하나도 없으면(= 교차로만 잘라낸 시나리오처럼 소방서가 범위
    밖인 경우) fallback 좌표에 임시 차고지 하나를 만들어 기능이 죽지 않게 한다.
    """
    resolved = []
    for depot in load_depots():
        entry: dict = dict(depot, edge=None, available=False, reason=None, snapDistanceM=None)
        try:
            edge, distance = snap_to_drivable_edge(depot["lat"], depot["lon"])
        except traci.TraCIException as error:
            entry["reason"] = f"도로 탐색 실패: {error}"
            resolved.append(entry)
            continue
        entry["snapDistanceM"] = round(distance, 1)
        if edge.startswith(":"):
            entry["reason"] = "주변에서 일반 도로를 찾지 못했습니다."
        elif distance > DEPOT_MAX_SNAP_M:
            entry["reason"] = f"이 시나리오 범위 밖입니다(가장 가까운 도로까지 {distance / 1000:.1f}km)."
        else:
            entry.update(edge=edge, available=True)
        resolved.append(entry)

    if not any(entry["available"] for entry in resolved) and fallback:
        try:
            edge, distance = snap_to_drivable_edge(fallback["lat"], fallback["lon"])
            if not edge.startswith(":"):
                resolved.append({
                    "id": "scenario-center", "name": f"임시 차고지({fallback['junction']})",
                    "lat": fallback["lat"], "lon": fallback["lon"], "edge": edge,
                    "available": True, "reason": None, "snapDistanceM": round(distance, 1),
                })
                print(
                    "[EVACS] 소방서 프리셋이 모두 시나리오 범위 밖입니다. "
                    f"기준 교차로({fallback['junction']})에 임시 차고지를 만듭니다.",
                    flush=True,
                )
        except traci.TraCIException as error:
            print(f"[EVACS] 임시 차고지 생성 실패: {error}", flush=True)
    return resolved


def process_spawn_queue(pending: dict[str, float], now: float, call_seq: int) -> tuple[int, int]:
    """대시보드에서 들어온 긴급차량 투입 요청을 처리한다 (worker 스레드 전용).

    경로는 traci.simulation.findRoute(routingMode=0) = 교통량을 보지 않는 자유흐름
    최단경로다. 혼잡을 반영하는 routingMode=1을 쓰면 같은 출발·도착인데도 투입
    시점마다 경로가 달라져 양보 실험의 재현성이 떨어진다.
    """
    with mutex:
        requests_ = spawn_queue[:]
        spawn_queue.clear()

    added = 0
    for req in requests_:
        result: dict = {}
        try:
            origin_edge = req.get("originEdge")
            if not origin_edge:
                # 차고지 대신 좌표로 출발지를 지정한 요청. 스냅은 TraCI를 타므로 여기서 한다.
                origin_edge, origin_distance = snap_to_drivable_edge(
                    req["originLat"], req["originLng"])
                if origin_edge.startswith(":"):
                    raise ValueError("출발지 주변에서 주행 가능한 도로를 찾지 못했습니다.")
                if origin_distance > DEPOT_MAX_SNAP_M:
                    raise ValueError(
                        f"출발지에서 가장 가까운 도로가 {origin_distance:.0f}m 떨어져 있습니다. "
                        "도로망 위를 클릭하세요."
                    )
            dest_edge, dest_distance = snap_to_drivable_edge(
                req["destinationLat"], req["destinationLng"])
            if dest_edge.startswith(":"):
                raise ValueError("목적지 주변에서 주행 가능한 도로를 찾지 못했습니다.")
            if dest_distance > DEPOT_MAX_SNAP_M:
                raise ValueError(
                    f"목적지에서 가장 가까운 도로가 {dest_distance:.0f}m 떨어져 있습니다. "
                    "도로망 위를 클릭하세요."
                )
            route = traci.simulation.findRoute(origin_edge, dest_edge, vType=EMERGENCY_TYPE)
            if not route.edges:
                raise ValueError("출발지에서 목적지로 가는 경로가 없습니다.")

            vehicle_id = req["vehicleId"] or f"{EMERGENCY_CALL_PREFIX}{call_seq:03d}"
            call_seq += 1
            route_id = f"evacs_emg_call_{vehicle_id}_{call_seq}"
            traci.route.add(route_id, list(route.edges))
            traci.vehicle.add(
                vehID=vehicle_id,
                routeID=route_id,
                typeID=EMERGENCY_TYPE,
                depart="now",
                departLane="best",
                departSpeed="max",
            )
            pending[vehicle_id] = now
            added += 1
            result = {
                "ok": True, "vehicleId": vehicle_id,
                "originEdge": origin_edge, "destinationEdge": dest_edge,
                "edges": len(route.edges),
                "distanceM": round(getattr(route, "length", 0.0) or 0.0),
                "travelTimeS": round(getattr(route, "travelTime", 0.0) or 0.0),
            }
            print(
                f"[EVACS] 긴급차량 수동 투입: {vehicle_id} "
                f"{origin_edge} → {dest_edge} ({result['distanceM']}m)",
                flush=True,
            )
        except (traci.TraCIException, ValueError) as error:
            result = {"ok": False, "error": str(error)}
            print(f"[EVACS] 긴급차량 수동 투입 실패: {error}", flush=True)

        req["result"] = result
        req["done"].set()
    return call_seq, added


def process_congestion_queue(jam_seq: int) -> int:
    """정체 구간 주입/해제 요청을 처리한다 (worker 스레드 전용)."""
    with mutex:
        requests_ = congestion_queue[:]
        congestion_queue.clear()

    for req in requests_:
        result: dict = {}
        try:
            action = req.get("action")
            if action == "clear":
                live = set(traci.vehicle.getIDList())
                removed = 0
                for vid in list(congestion_vehicles):
                    if vid in live:
                        try:
                            traci.vehicle.remove(vid)
                            removed += 1
                        except traci.TraCIException:
                            pass
                congestion_vehicles.clear()
                result = {"ok": True, "removed": removed}
                print(f"[EVACS] 정체 차량 해제: {removed}대 제거", flush=True)
            elif action == "inject":
                edges = req.get("edges") or []
                per_lane = int(req.get("vehiclesPerLane", 5))
                max_speed = float(req.get("maxSpeedMps", 1.0))
                spacing_m = float(req.get("spacingM", 8.5))
                stop_duration = float(req.get("stopDurationS", 60.0))
                placed = []
                for edge in edges:
                    try:
                        lane_count = int(traci.edge.getLaneNumber(edge))
                        edge_len = float(traci.lane.getLength(f"{edge}_0"))
                    except traci.TraCIException:
                        continue
                    route_id = f"evacs_jam_route_{jam_seq}"
                    jam_seq += 1
                    try:
                        traci.route.add(route_id, [edge])
                    except traci.TraCIException:
                        pass
                    for lane_idx in range(lane_count):
                        for k in range(per_lane):
                            pos = edge_len - 5.0 - k * spacing_m
                            if pos < 4.0:
                                break
                            vid = f"EVACS_JAM_{jam_seq:04d}"
                            jam_seq += 1
                            try:
                                traci.vehicle.add(
                                    vehID=vid,
                                    routeID=route_id,
                                    depart="now",
                                    departLane=str(lane_idx),
                                    departPos=f"{pos:.1f}",
                                    departSpeed="0",
                                )
                                traci.vehicle.setMaxSpeed(vid, max_speed)
                                traci.vehicle.setLaneChangeMode(vid, 0)
                                traci.vehicle.setColor(vid, (239, 68, 68, 255))
                                if k == 0 and stop_duration > 0:
                                    stop_pos = min(edge_len - 1.5, pos + 2.0)
                                    traci.vehicle.setStop(
                                        vid, edge, pos=stop_pos, laneIndex=lane_idx, duration=stop_duration
                                    )
                                congestion_vehicles.add(vid)
                                placed.append({"id": vid, "edge": edge, "lane": lane_idx, "pos": round(pos, 1)})
                            except traci.TraCIException:
                                continue
                result = {
                    "ok": True,
                    "placed": len(placed),
                    "activeJamVehicles": len(congestion_vehicles),
                    "edges": edges,
                }
                print(
                    f"[EVACS] 정체 구간 주입: {len(placed)}대 배치 "
                    f"(edges={edges}, maxSpeed={max_speed}m/s)",
                    flush=True,
                )
        except Exception as error:
            result = {"ok": False, "error": str(error)}
            print(f"[EVACS] 정체 처리 실패: {error}", flush=True)

        req["result"] = result
        req["done"].set()
    return jam_seq


def is_emergency_vehicle(vehicle_id: str, cache: dict[str, bool] | None = None) -> bool:
    """긴급차량 판별은 차량 ID가 아니라 vType으로 한다.

    대시보드 수동 투입은 `vehicleId`를 요청자가 정할 수 있어(`emg_001` 등)
    `EVACS_EMG_` 접두사로 거르면 긴급차량 주행 특성(speedMode·빈 차로 활용)이
    통째로 빠진다 — vType은 emergency라서 UI와 어댑터에는 긴급차량으로 보이는데
    실제 주행은 준법 주행(신호 대기)이 되는, 눈에 안 띄는 버그였다.

    매 스텝 전 차량에 묻게 되므로 결과를 캐시한다(vType은 바뀌지 않는다).
    """
    if cache is not None and vehicle_id in cache:
        return cache[vehicle_id]
    try:
        flag = traci.vehicle.getTypeID(vehicle_id).startswith(EMERGENCY_TYPE)
    except traci.TraCIException:
        return False
    if cache is not None:
        cache[vehicle_id] = flag
    return flag


def apply_emergency_driving(vehicle_id: str) -> None:
    """출발한 긴급차량에 차량 단위 주행 특성을 입힌다.

    speedMode는 vType이 아니라 차량 단위 설정이라 `vehicle.add()` 시점에 줄 수 없고,
    실제로 출발(departed)한 뒤에 걸어야 한다. 아직 투입 대기 중인 차량에 부르면
    TraCI가 "unknown vehicle"로 거절한다.
    """
    try:
        traci.vehicle.setSpeedMode(vehicle_id, EMERGENCY_SPEED_MODE)
    except traci.TraCIException as error:
        print(f"[EVACS] 긴급차량 주행 특성 적용 실패({vehicle_id}): {error}", flush=True)


def nudge_emergency_to_empty_lane(vehicle_id: str, stopped_since: dict[str, float],
                                  now: float) -> bool:
    """멈춘 긴급차량을 완전히 빈 옆 차로로 내보낸다.

    실측(getLaneChangeState): 옆 차로가 0대이고 `couldChangeLane`이 True인데도
    LC2013이 `STAY,STRATEGIC`으로 버티는 경우가 정지 상황의 대부분이었다.
    "지금 차로가 내 경로(회전 차로)에 맞다"는 이유인데, 긴급차량에는 맞지 않는 판단이다.
    `lcStrategicParam`을 낮추는 쪽은 TraCI로 불가능하다 — LC2013은 런타임 변경을
    거부하고(`not supported for laneChangeModel of type 'LC2013'`),
    `vehicletype.setParameter`로 넣으면 값은 저장되지만 조용히 무시된다.
    바꾸려면 vType을 XML(--additional-files)로 선언하거나 SL2015로 갈아타야 한다.

    차로가 비어 있을 때만 쓰므로 "공간을 만드는" 일은 그대로 EVACS 양보 알림의 몫이다.
    """
    try:
        if traci.vehicle.getSpeed(vehicle_id) > 0.5:
            stopped_since.pop(vehicle_id, None)
            return False
        since = stopped_since.setdefault(vehicle_id, now)
        if now - since < EMERGENCY_EMPTY_LANE_HOLD_S:
            return False
        edge = traci.vehicle.getRoadID(vehicle_id)
        if edge.startswith(":"):  # 교차로 내부에서는 차로를 바꿀 수 없다
            return False
        lane_count = traci.edge.getLaneNumber(edge)
        index = traci.vehicle.getLaneIndex(vehicle_id)
        # 왼쪽(추월 차로) 먼저, 없으면 오른쪽(노견 쪽).
        for direction in (1, -1):
            target = index + direction
            if not 0 <= target < lane_count:
                continue
            if traci.lane.getLastStepVehicleNumber(f"{edge}_{target}") > 0:
                continue
            if not traci.vehicle.couldChangeLane(vehicle_id, direction):
                continue
            traci.vehicle.changeLane(vehicle_id, target, EMERGENCY_EMPTY_LANE_DURATION_S)
            stopped_since.pop(vehicle_id, None)
            print(
                f"[EVACS] 긴급차량 빈 차로 활용: {vehicle_id} {edge} "
                f"{index}→{target}차로",
                flush=True,
            )
            return True
        # 빈 차로가 없다 → 서브레인 모드에서는 차로 사이 틈으로 측방 이동을 시도한다.
        if squeeze_emergency_between_lanes(vehicle_id):
            stopped_since.pop(vehicle_id, None)
            return True
    except traci.TraCIException:
        stopped_since.pop(vehicle_id, None)
    return False


def squeeze_emergency_between_lanes(vehicle_id: str) -> bool:
    """멈춘 긴급차량을 앞차 옆 틈으로 비껴 보낸다(서브레인 모드 전용).

    `--lateral-resolution` 없이는 차량이 차로 중앙에만 있을 수 있어 아무 의미가 없다
    (그래서 비활성 시 조용히 False).

    **한 차로 안에서 앞차를 비껴갈 수는 없다.** 필요한 측방 간격이
    (내 폭 + 앞차 폭)/2 + minGapLat ≈ 2.1m 인데 차로 폭은 3.2m라, 차로 안쪽으로만
    1m 밀면 `side collision ... stage=laneChange` 가 실제로 난다(2026-11 실측 4건).
    그래서 **옆 차로 쪽으로 걸터 타고(straddle)**, 그만한 공간이 없으면 포기한다 —
    공간을 만드는 일은 여전히 양보 알림의 몫이다.
    """
    if not LATERAL_ENABLED or EMERGENCY_SQUEEZE_LAT_M <= 0:
        return False
    try:
        edge = traci.vehicle.getRoadID(vehicle_id)
        if edge.startswith(":"):
            return False
        # 앞을 막은 차가 없으면 측방으로 밀 이유가 없다(정지 원인이 신호 등 다른 것).
        leader = traci.vehicle.getLeader(vehicle_id, 30.0)
        if not leader:
            return False
        own_width = traci.vehicle.getWidth(vehicle_id)
        need = own_width / 2 + traci.vehicle.getWidth(leader[0]) / 2 + EMERGENCY_MIN_GAP_LAT
        index = traci.vehicle.getLaneIndex(vehicle_id)
        lane_count = traci.edge.getLaneNumber(edge)
        position = traci.vehicle.getLanePosition(vehicle_id)
        own_lane_width = traci.lane.getWidth(f"{edge}_{index}")
        for direction in (1, -1):   # 왼쪽(추월 차로 쪽) 먼저
            target = index + direction
            if not 0 <= target < lane_count:
                continue
            lane_id = f"{edge}_{target}"
            # 걸터 탈 차로의 종방향 창(뒤 10m ~ 앞 30m)이 비어 있어야 한다.
            if any(
                -10.0 <= traci.vehicle.getLanePosition(other) - position <= 30.0
                for other in traci.lane.getLastStepVehicleIDs(lane_id)
            ):
                continue
            room = (own_lane_width + traci.lane.getWidth(lane_id)) / 2 - own_width / 2
            offset = min(max(need, EMERGENCY_SQUEEZE_LAT_M), room)
            if offset < need:
                continue   # 비껴갈 폭이 모자라다 → 충돌 대신 대기한다
            if abs(traci.vehicle.getLateralLanePosition(vehicle_id)) >= offset * 0.9:
                continue   # 이미 그만큼 붙어 있다
            traci.vehicle.changeSublane(vehicle_id, offset * direction)
            print(
                f"[EVACS] 긴급차량 차로 걸터 통과: {vehicle_id} {edge} "
                f"{index}차로 → 측방 {offset * direction:+.1f}m (앞차 {leader[0]})",
                flush=True,
            )
            return True
        return False
    except traci.TraCIException:
        return False


def emergency_vtype_xml() -> str:
    """긴급차량 vType을 XML로 선언한다.

    TraCI(`vehicletype.copy` + setter)로는 차선변경(lc*)·교차로(jm*) 파라미터를
    바꿀 수 없다 — LC2013은 런타임 변경을 거부하고, `vehicletype.setParameter`는
    값만 저장되고 조용히 무시된다. 그래서 설정값으로 XML을 만들어
    `--additional-files`로 넘긴다.
    """
    tau = max(EMERGENCY_TAU, STEP_SECONDS)
    attrs: dict[str, str] = {
        "id": EMERGENCY_TYPE,
        "vClass": "emergency",
        "guiShape": "emergency",
        "color": "220,38,38",
        "speedFactor": f"{EMERGENCY_SPEED_FACTOR}",
        "accel": f"{EMERGENCY_ACCEL}",
        "decel": f"{EMERGENCY_DECEL}",
        # emergencyDecel < decel 이면 SUMO가 거부한다.
        "emergencyDecel": f"{max(EMERGENCY_EMERGENCY_DECEL, EMERGENCY_DECEL)}",
        "tau": f"{tau}",
        "sigma": f"{EMERGENCY_SIGMA}",
        "minGap": f"{EMERGENCY_MIN_GAP}",
        "impatience": f"{EMERGENCY_IMPATIENCE}",
        # 교차로 모델
        "jmIgnoreFoeProb": f"{EMERGENCY_JM_IGNORE_FOE_PROB}",
        "jmIgnoreFoeSpeed": f"{EMERGENCY_JM_IGNORE_FOE_SPEED}",
        "jmIgnoreJunctionFoeProb": f"{EMERGENCY_JM_IGNORE_JUNCTION_FOE_PROB}",
        "jmTimegapMinor": f"{EMERGENCY_JM_TIMEGAP_MINOR}",
        # 차선변경 모델
        "lcStrategicParam": f"{EMERGENCY_LC_STRATEGIC}",
        "lcCooperative": f"{EMERGENCY_LC_COOPERATIVE}",
        "lcSpeedGain": f"{EMERGENCY_LC_SPEED_GAIN}",
        "lcAssertive": f"{EMERGENCY_LC_ASSERTIVE}",
        "lcImpatience": f"{EMERGENCY_LC_IMPATIENCE}",
    }
    if LATERAL_ENABLED:
        # 서브레인(SL2015) 전용 속성. LC2013에 주면 SUMO가 경고/에러를 낸다.
        attrs.update({
            "laneChangeModel": "SL2015",
            "latAlignment": EMERGENCY_LAT_ALIGNMENT,
            "minGapLat": f"{EMERGENCY_MIN_GAP_LAT}",
            "maxSpeedLat": f"{EMERGENCY_MAX_SPEED_LAT}",
            "lcSublane": f"{EMERGENCY_LC_SUBLANE}",
            "lcSigma": f"{EMERGENCY_LC_SIGMA}",
        })
    rendered = " ".join(f'{key}="{value}"' for key, value in attrs.items())
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        "<!-- app.py가 런타임에 생성한다. 직접 고치지 말고 evacs.json / 환경변수를 쓸 것. -->\n"
        '<additional>\n'
        f"    <vType {rendered}/>\n"
        "</additional>\n"
    )


def write_emergency_vtype_file() -> Path:
    path = Path(tempfile.gettempdir()) / f"evacs-emergency-{os.getpid()}.add.xml"
    path.write_text(emergency_vtype_xml(), encoding="utf-8")
    return path


def _tls_phase_candidates(tls_id: str, link: int) -> tuple[int | None, int | None]:
    """(긴급차량 진입로가 녹색인 phase, 전환용 황색 phase) 인덱스.

    상태 문자열을 직접 만들어 넣지 않고 **프로그램에 이미 있는 phase를 고른다** —
    임의 조합을 넣으면 충돌 방향이 동시에 녹색이 될 수 있다.
    보호 녹색('G')을 비보호('g')보다 우선한다.
    """
    try:
        program = traci.trafficlight.getProgram(tls_id)
        logics = traci.trafficlight.getAllProgramLogics(tls_id)
    except traci.TraCIException:
        return None, None
    logic = next((item for item in logics if item.programID == program), None)
    if logic is None:
        logic = logics[0] if logics else None
    if logic is None:
        return None, None
    green: tuple[tuple[int, int], int] | None = None
    yellow: int | None = None
    for index, phase in enumerate(logic.phases):
        text = phase.state
        if link >= len(text):
            continue
        if text[link] in "Gg":
            # 보호 녹색 우선, 그다음 녹색 링크가 적은(= 충돌 적은) phase.
            score = (0 if text[link] == "G" else 1, text.count("G") + text.count("g"))
            if green is None or score < green[0]:
                green = (score, index)
        elif yellow is None and "y" in text:
            yellow = index
    return (green[1] if green else None), yellow


def preempt_traffic_lights(live_ids, flags: dict[str, bool], now: float,
                           active: dict[str, dict]) -> None:
    """접근 중인 긴급차량에게 신호 우선권을 준다.

    speedMode 7은 "신호를 무시"할 뿐이라 교차 방향이 그대로 진행해 교차로 안에서
    막히는 일이 생긴다. 여기서는 긴급차량 진입로를 실제로 녹색으로 만들고
    통과 후 `setProgram`으로 원래 프로그램에 되돌린다.
    """
    if not EMERGENCY_TLS_PREEMPT:
        return

    # 1) 요청 수집: 신호별로 가장 가까운 긴급차량 하나만 섬긴다.
    requests: dict[str, tuple[str, int, float]] = {}
    for vehicle_id in live_ids:
        if not is_emergency_vehicle(vehicle_id, flags):
            continue
        try:
            upcoming = traci.vehicle.getNextTLS(vehicle_id)
        except traci.TraCIException:
            continue
        if not upcoming:
            continue
        tls_id, link, distance = upcoming[0][0], upcoming[0][1], upcoming[0][2]
        if distance > EMERGENCY_TLS_PREEMPT_DIST_M:
            continue
        current = requests.get(tls_id)
        if current is None or distance < current[2]:
            requests[tls_id] = (vehicle_id, int(link), float(distance))

    # 2) 신규 선점
    for tls_id, (vehicle_id, link, distance) in requests.items():
        if tls_id in active:
            continue  # 이미 선점 중(같은 차량이든 다른 긴급차량이든 그대로 유지)
        green, yellow = _tls_phase_candidates(tls_id, link)
        if green is None:
            continue
        try:
            program = traci.trafficlight.getProgram(tls_id)
            state_text = traci.trafficlight.getRedYellowGreenState(tls_id)
            already_green = link < len(state_text) and state_text[link] in "Gg"
            if already_green or yellow is None or EMERGENCY_TLS_YELLOW_S <= 0:
                traci.trafficlight.setPhase(tls_id, green)
                traci.trafficlight.setPhaseDuration(tls_id, EMERGENCY_TLS_HOLD_S)
                stage = "green"
            else:
                # 다른 방향이 녹색이었다 → 황색을 거친 뒤 녹색으로 넘긴다.
                traci.trafficlight.setPhase(tls_id, yellow)
                traci.trafficlight.setPhaseDuration(tls_id, EMERGENCY_TLS_YELLOW_S)
                stage = "yellow"
        except traci.TraCIException as error:
            print(f"[EVACS] 신호 선점 실패({tls_id}): {error}", flush=True)
            continue
        active[tls_id] = {
            "vehicle": vehicle_id, "link": link, "program": program,
            "green": green, "stage": stage,
            "switch_at": now + EMERGENCY_TLS_YELLOW_S,
            "expires": now + EMERGENCY_TLS_RELEASE_S,
        }
        print(
            f"[EVACS] 신호 우선권 선점: {tls_id} ← {vehicle_id} "
            f"({distance:.0f}m, link {link}, {stage})",
            flush=True,
        )

    # 3) 유지 / 해제
    for tls_id, entry in list(active.items()):
        serving = requests.get(tls_id)
        if serving is not None:
            entry["vehicle"] = serving[0]
            entry["expires"] = now + EMERGENCY_TLS_RELEASE_S
        try:
            if entry["stage"] == "yellow" and now >= entry["switch_at"]:
                traci.trafficlight.setPhase(tls_id, entry["green"])
                entry["stage"] = "green"
            if entry["stage"] == "green":
                # setPhase는 phase 기본 지속시간으로 되돌아가므로 매 스텝 늘려준다.
                traci.trafficlight.setPhaseDuration(tls_id, EMERGENCY_TLS_HOLD_S)
            if now >= entry["expires"]:
                traci.trafficlight.setProgram(tls_id, entry["program"])
                active.pop(tls_id, None)
                print(f"[EVACS] 신호 우선권 해제: {tls_id} → 프로그램 {entry['program']}",
                      flush=True)
        except traci.TraCIException as error:
            print(f"[EVACS] 신호 선점 유지 실패({tls_id}): {error}", flush=True)
            active.pop(tls_id, None)


def worker() -> None:
    global road_geojson, road_ready, focus_geojson, focus_center, focus_ready, depots, depots_ready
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
        # 긴급차량 vType은 XML로 선언해 --additional-files로 넘긴다(lc*/jm* 파라미터는
        # TraCI로 바꿀 수 없다). 설정값이 바뀌면 파일도 매 기동마다 새로 쓴다.
        vtype_file = write_emergency_vtype_file()
        # SUMO Adapter(EVACS-SUMO-Adapter)를 두 번째 TraCI 클라이언트로 붙이려면
        # EVACS_NUM_CLIENTS=2 로 실행한다. 이 경우 SUMO는 모든 클라이언트가
        # simulationStep()을 호출해야 한 스텝 진행하며, app.py가 1번(스텝 주도)이다.
        sumo_cmd = [
            "sumo", "-n", str(NET_FILE),
            "--additional-files", str(vtype_file),
            "--step-length", str(STEP_SECONDS),
            "--seed", os.environ.get("EVACS_SUMO_SEED", "42"),
            "--no-step-log", "true",
            # 긴급차량이 신호를 무시하면 교차로에서 실제 충돌이 날 수 있다.
            # 기본 동작(teleport)은 차를 순간이동시켜 실험을 조용히 망치므로
            # 경고만 남기고 시뮬레이션을 계속한다.
            "--collision.action", "warn",
        ]
        if LATERAL_ENABLED:
            # 전역 옵션이다. 모든 차량이 서브레인 동역학으로 움직이게 되므로
            # LC2013 기준 측정치와 직접 비교하지 말 것.
            sumo_cmd += ["--lateral-resolution", str(EMERGENCY_LATERAL_RESOLUTION)]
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

        # 긴급차량용 vType은 위에서 --additional-files로 이미 로드했다. SUMO Adapter는
        # typeID가 "emergency"로 시작하는지로 일반/긴급을 구분하므로 이름을 바꾸려면
        # state_collector.py도 같이 고쳐야 한다.
        # 주의: SUMO 내장 bluelight device는 일부러 켜지 않는다. 그걸 켜면 SUMO가
        # 알아서 주변 차량을 비키게 해버려서 EVACS 양보 로직이 동작했는지 알 수 없다.
        if EMERGENCY_TYPE not in traci.vehicletype.getIDList():
            raise RuntimeError(
                f"긴급차량 vType({EMERGENCY_TYPE})이 로드되지 않았습니다: {vtype_file}"
            )
        tau = max(EMERGENCY_TAU, STEP_SECONDS)
        print(
            f"[EVACS] 긴급차량 vType 로드: {vtype_file} (목표 {EMERGENCY_TARGET}대) "
            f"speedFactor={EMERGENCY_SPEED_FACTOR} accel={EMERGENCY_ACCEL} tau={tau} "
            f"minGap={EMERGENCY_MIN_GAP} sigma={EMERGENCY_SIGMA} "
            f"speedMode={EMERGENCY_SPEED_MODE}"
            f"{' (신호·우선권 무시)' if EMERGENCY_SPEED_MODE != 31 else ' (준법 주행 = 대조군)'}",
            flush=True,
        )
        print(
            f"[EVACS] 긴급차량 추가 특성: 신호선점="
            f"{f'on({EMERGENCY_TLS_PREEMPT_DIST_M:.0f}m, 황색 {EMERGENCY_TLS_YELLOW_S:.0f}s)' if EMERGENCY_TLS_PREEMPT else 'off'}"
            f" 교차로무시={EMERGENCY_JM_IGNORE_FOE_PROB}(≤{EMERGENCY_JM_IGNORE_FOE_SPEED:.0f}m/s)"
            f" 차선변경 strategic={EMERGENCY_LC_STRATEGIC}/assertive={EMERGENCY_LC_ASSERTIVE}"
            f" 서브레인="
            f"{f'on({EMERGENCY_LATERAL_RESOLUTION}m, SL2015 전역)' if LATERAL_ENABLED else 'off'}"
            f" 빈차로활용={'on' if EMERGENCY_USE_EMPTY_LANE else 'off'}",
            flush=True,
        )

        roads = get_roads()
        lanes, center = get_focus_lanes()
        resolved_depots = resolve_depots(center)
        with mutex:
            road_geojson = roads
            road_ready = True
            focus_geojson = lanes
            focus_center = center
            focus_ready = center is not None
            depots = resolved_depots
            depots_ready = True
            state.update(status="running", routes=len(registered))
        usable = [d["name"] for d in resolved_depots if d["available"]]
        print(
            f"[EVACS] 긴급차량 출발 차고지 {len(usable)}/{len(resolved_depots)}개 사용 가능: "
            f"{', '.join(usable) if usable else '없음'}",
            flush=True,
        )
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
        stopped_since: dict[str, float] = {}
        emergency_flags: dict[str, bool] = {}
        # 신호 선점 상태: tls_id -> {vehicle, program, green, stage, ...}
        preempted_tls: dict[str, dict] = {}
        vehicle_seq = 0
        emergency_seq = 0
        call_seq = 0
        jam_seq = 0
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
                if is_emergency_vehicle(vehicle_id, emergency_flags):
                    apply_emergency_driving(vehicle_id)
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
            # 대시보드에서 수동 투입한 차량(EMERGENCY_CALL_PREFIX)은 이 집계에서 뺀다 —
            # 수동 1대가 자동 1대를 밀어내면 "투입했는데 대수가 안 늘어난다"가 된다.
            def auto_emergency(vid: str) -> bool:
                return vid.startswith(EMERGENCY_PREFIX) and not vid.startswith(EMERGENCY_CALL_PREFIX)

            live_emergency = [vid for vid in live_ids if auto_emergency(vid)]
            if len(live_emergency) + sum(
                1 for vid in pending if auto_emergency(vid)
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

            # 대시보드에서 들어온 수동 투입 요청. 자동 보충과 달리 목표 대수와 무관하게
            # 요청한 만큼 넣는다.
            if spawn_queue:
                call_seq, manual_added = process_spawn_queue(pending, now, call_seq)
                spawned += manual_added
            if congestion_queue:
                jam_seq = process_congestion_queue(jam_seq)
                live_ids = traci.vehicle.getIDList()

            vehicles = []
            # 접근 중인 긴급차량에게 신호 우선권을 준다(통과하면 원래 프로그램 복귀).
            preempt_traffic_lights(live_ids, emergency_flags, now, preempted_tls)
            # 멈춘 긴급차량은 비어 있는 옆 차로로 비켜 나간다(회전 차로 고집 해제).
            if EMERGENCY_USE_EMPTY_LANE:
                for vehicle_id in live_ids:
                    if is_emergency_vehicle(vehicle_id, emergency_flags):
                        nudge_emergency_to_empty_lane(vehicle_id, stopped_since, now)
                for vehicle_id in [v for v in stopped_since if v not in live_ids]:
                    stopped_since.pop(vehicle_id, None)
            for vehicle_id in [v for v in emergency_flags if v not in live_ids]:
                emergency_flags.pop(vehicle_id, None)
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
                    # 지금 긴급차량에게 녹색을 주고 있는 신호(대시보드 표시용).
                    preempted_tls=[
                        {"tls": tls_id, "vehicle": entry["vehicle"], "stage": entry["stage"]}
                        for tls_id, entry in preempted_tls.items()
                    ],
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


@app.get("/api/ops/snapshot")
def operations_snapshot():
    """Local observer endpoint; the reader never mutates worker state."""
    return jsonify(app.config["OPS_SNAPSHOT_READER"].snapshot())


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


@app.get("/api/depots")
def get_depots():
    """긴급차량 출발 차고지(소방서) 목록. available=false면 reason에 이유가 있다."""
    with mutex:
        return jsonify({"ready": depots_ready, "depots": [dict(d) for d in depots]})


@app.post("/api/emergency")
def spawn_emergency():
    """지정한 출발지 → 지정 좌표 최단경로로 추적 가능한 긴급차량 1대를 투입한다.

    body: {destinationLat, destinationLng, depotId?, originLat?, originLng?, vehicleId?}
    출발지는 차고지 프리셋(`depotId`) 또는 좌표(`originLat`/`originLng`) 중 하나다.
    좌표를 주면 depotId는 무시한다 — 좌표 스냅은 TraCI를 타므로 worker에서 처리한다.
    TraCI는 worker 스레드만 만지므로 요청을 큐에 넣고 결과를 기다린다.
    """
    body = request.get_json(silent=True) or {}
    try:
        destination_lat = float(body["destinationLat"])
        destination_lng = float(body["destinationLng"])
    except (KeyError, TypeError, ValueError):
        return jsonify(error="destinationLat, destinationLng(숫자)가 필요합니다."), 400
    if not (-90 <= destination_lat <= 90 and -180 <= destination_lng <= 180):
        return jsonify(error="목적지 좌표 범위가 올바르지 않습니다."), 400

    has_origin = body.get("originLat") is not None and body.get("originLng") is not None
    origin_lat = origin_lng = None
    if has_origin:
        try:
            origin_lat = float(body["originLat"])
            origin_lng = float(body["originLng"])
        except (TypeError, ValueError):
            return jsonify(error="originLat, originLng는 숫자여야 합니다."), 400
        if not (-90 <= origin_lat <= 90 and -180 <= origin_lng <= 180):
            return jsonify(error="출발지 좌표 범위가 올바르지 않습니다."), 400

    vehicle_id = str(body.get("vehicleId") or "").strip()
    if vehicle_id and (len(vehicle_id) > 64 or any(c.isspace() for c in vehicle_id)):
        return jsonify(error="vehicleId는 공백 없이 64자 이내여야 합니다."), 400

    with mutex:
        if state["status"] != "running":
            return jsonify(error="시뮬레이션이 실행 중이 아닙니다."), 409
        if not depots_ready and not has_origin:
            return jsonify(error="차고지 정보를 아직 준비하지 못했습니다."), 409
        if not play.is_set():
            return jsonify(error="일시정지 상태에서는 차량을 투입할 수 없습니다."), 409
        live_ids = {vehicle["id"] for vehicle in state["vehicles"]}
        available = {d["id"]: d for d in depots if d["available"]}

    if vehicle_id and vehicle_id in live_ids:
        return jsonify(error=f"이미 주행 중인 차량 ID입니다: {vehicle_id}"), 409

    depot = None
    origin_edge = None
    if not has_origin:
        depot_id = str(body.get("depotId") or "")
        depot = available.get(depot_id)
        if not depot:
            return jsonify(error=f"사용할 수 없는 차고지입니다: {depot_id or '(없음)'}"), 400
        origin_edge = depot["edge"]

    req = {
        "id": uuid.uuid4().hex,
        "vehicleId": vehicle_id,
        "originEdge": origin_edge,
        "originLat": origin_lat,
        "originLng": origin_lng,
        "destinationLat": destination_lat,
        "destinationLng": destination_lng,
        "done": threading.Event(),
        "result": None,
    }
    with mutex:
        spawn_queue.append(req)

    # worker는 스텝당 한 번 큐를 비운다. 1배속이면 1초 안에 결과가 온다.
    if not req["done"].wait(SPAWN_WAIT_SECONDS):
        return jsonify(ok=True, queued=True,
                       message="요청을 접수했습니다. 결과는 지도에서 확인하세요."), 202
    result = req["result"] or {}
    if not result.get("ok"):
        return jsonify(error=result.get("error") or "투입에 실패했습니다."), 400
    origin_label = depot["name"] if depot else f"지정 좌표 {origin_lat:.5f},{origin_lng:.5f}"
    return jsonify({**result, "queued": False, "origin": origin_label,
                    "depot": depot["name"] if depot else None})


@app.post("/api/congestion")
def inject_congestion():
    """지정 엣지 목록에 저속 정체 차량을 배치한다 (성능 비교 실험용)."""
    body = request.get_json(silent=True) or {}
    edges = body.get("edges")
    if not isinstance(edges, list) or not edges or not all(isinstance(e, str) and e.strip() for e in edges):
        return jsonify(error="edges(문자열 배열)가 필요합니다."), 400
    try:
        per_lane = max(1, min(15, int(body.get("vehiclesPerLane", 5))))
        max_speed = max(0.1, min(10.0, float(body.get("maxSpeedMps", 1.0))))
        spacing_m = max(6.5, min(30.0, float(body.get("spacingM", 8.5))))
        stop_duration = max(0.0, min(300.0, float(body.get("stopDurationS", 60.0))))
    except (TypeError, ValueError):
        return jsonify(error="vehiclesPerLane/maxSpeedMps/spacingM/stopDurationS 값이 올바르지 않습니다."), 400

    with mutex:
        if state["status"] != "running":
            return jsonify(error="시뮬레이션이 실행 중이 아닙니다."), 409
        if not play.is_set():
            return jsonify(error="일시정지 상태에서는 정체를 주입할 수 없습니다."), 409

    req = {
        "action": "inject",
        "edges": [e.strip() for e in edges],
        "vehiclesPerLane": per_lane,
        "maxSpeedMps": max_speed,
        "spacingM": spacing_m,
        "stopDurationS": stop_duration,
        "done": threading.Event(),
        "result": None,
    }
    with mutex:
        congestion_queue.append(req)
    if not req["done"].wait(timeout=SPAWN_WAIT_SECONDS):
        return jsonify(error="정체 주입 처리 시간이 초과되었습니다."), 504
    result = req["result"] or {}
    if not result.get("ok"):
        return jsonify(error=result.get("error") or "정체 주입에 실패했습니다."), 400
    return jsonify(result)


@app.delete("/api/congestion")
def clear_congestion():
    """주입된 정체 차량을 모두 제거한다."""
    with mutex:
        if state["status"] != "running":
            return jsonify(error="시뮬레이션이 실행 중이 아닙니다."), 409
    req = {"action": "clear", "done": threading.Event(), "result": None}
    with mutex:
        congestion_queue.append(req)
    if not req["done"].wait(timeout=SPAWN_WAIT_SECONDS):
        return jsonify(error="정체 해제 처리 시간이 초과되었습니다."), 504
    return jsonify(req["result"] or {"ok": True, "removed": 0})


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
