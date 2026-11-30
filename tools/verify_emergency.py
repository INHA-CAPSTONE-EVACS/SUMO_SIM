"""긴급차량 주행 특성 A/B 검증.

app.py의 **실제 함수**(`preempt_traffic_lights`, `nudge_emergency_to_empty_lane`,
`apply_emergency_driving`, `write_emergency_vtype_file`)를 그대로 import 해서
헤드리스로 돌린다 — 사본을 두면 app.py만 고쳐도 테스트가 통과하는 사고가 난다.
Flask/지도 UI는 띄우지 않고, 전용 TraCI 포트로 SUMO를 직접 기동한다.

    cd EVACS-Test/EVACS-SUMO-Continuous
    ./.venv/bin/python tools/verify_emergency.py --scenario ../scenario-inhadae \
        --presets control,stage1,full-nolat,full --repeats 1

프리셋은 환경변수만 바꾼다(= 운영과 같은 설정 경로). 각 프리셋은 **자기 자신을
자식 프로세스로 재실행**해서 app.py를 그 환경에서 새로 import한다 — app.py의 설정은
import 시점에 한 번 읽히므로 한 프로세스에서 여러 조합을 돌릴 수 없다.

판정 지표 (긴급차량 1대를 차고지 → 목적지로 투입):
  travelS   투입 → 도착 소요(미도착이면 None)
  waitS     속도 0.1m/s 미만 누적(초) = 신호·정체 대기
  preempts  신호 우선권 선점 횟수
  collisions / teleports  둘 다 0이어야 유효한 런이다
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, cast

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SCENARIO = ROOT.parent / "scenario-inhadae"
DEFAULT_ORIGIN = "37.454087,126.648956"   # 용현소방파출소 (app.py DEFAULT_DEPOTS)
DEFAULT_DEST = "37.447700,126.653200"     # 인하대 정문

# 프리셋 = 환경변수 묶음. 값이 None이면 "이 키는 건드리지 않는다"(= app.py 기본값).
PRESETS: dict[str, dict[str, str]] = {
    # 일반 차량과 완전히 같은 준법 주행. 모든 특성의 기준선.
    "control": {
        "EVACS_EMG_SPEED_MODE": "31",
        "EVACS_EMG_TLS_PREEMPT": "0",
        "EVACS_EMG_LATERAL_RESOLUTION": "0",
        "EVACS_EMG_USE_EMPTY_LANE": "0",
        "EVACS_EMG_SPEED_FACTOR": "1.0",
        "EVACS_EMG_ACCEL": "2.6",
        "EVACS_EMG_DECEL": "4.5",
        "EVACS_EMG_EMERGENCY_DECEL": "9.0",
        "EVACS_EMG_SIGMA": "0.5",
        "EVACS_EMG_MIN_GAP": "2.5",
        "EVACS_EMG_IMPATIENCE": "0",
        "EVACS_EMG_JM_IGNORE_FOE_PROB": "0",
        "EVACS_EMG_JM_IGNORE_JUNCTION_FOE_PROB": "0",
        "EVACS_EMG_JM_TIMEGAP_MINOR": "1.0",
        "EVACS_EMG_LC_STRATEGIC": "1.0",
        "EVACS_EMG_LC_ASSERTIVE": "1.0",
        "EVACS_EMG_LC_SPEED_GAIN": "1.0",
        "EVACS_EMG_LC_IMPATIENCE": "0",
        "EVACS_EMG_LC_COOPERATIVE": "1.0",
    },
    # 2026-11 1단계 상태: speedMode 7 + 빈 차로 활용만.
    "stage1": {
        "EVACS_EMG_SPEED_MODE": "7",
        "EVACS_EMG_TLS_PREEMPT": "0",
        "EVACS_EMG_LATERAL_RESOLUTION": "0",
        "EVACS_EMG_USE_EMPTY_LANE": "1",
        "EVACS_EMG_SIGMA": "0.5",
        "EVACS_EMG_MIN_GAP": "2.5",
        "EVACS_EMG_IMPATIENCE": "0",
        "EVACS_EMG_JM_IGNORE_FOE_PROB": "0",
        "EVACS_EMG_JM_IGNORE_JUNCTION_FOE_PROB": "0",
        "EVACS_EMG_JM_TIMEGAP_MINOR": "1.0",
        "EVACS_EMG_LC_STRATEGIC": "1.0",
        "EVACS_EMG_LC_ASSERTIVE": "1.0",
        "EVACS_EMG_LC_SPEED_GAIN": "1.0",
        "EVACS_EMG_LC_IMPATIENCE": "0",
        "EVACS_EMG_LC_COOPERATIVE": "1.0",
    },
    # 전부 on, 서브레인(전역 옵션)만 제외.
    "full-nolat": {
        "EVACS_EMG_LATERAL_RESOLUTION": "0",
    },
    # 전부 on (app.py 기본값 그대로).
    "full": {},
}

METRIC_KEYS = (
    "travelS", "waitS", "emgKmh", "bgKmh", "bgStopPct", "onRoadAvg",
    "preempts", "nudges", "squeezes", "collisions", "teleports", "stepsPerSec",
)


# ---------------------------------------------------------------------------
# 자식 프로세스: 한 조합을 끝까지 돌리고 결과 JSON 한 줄을 stdout에 쓴다.
# ---------------------------------------------------------------------------
def run_one(args) -> dict[str, Any]:
    import traci

    sys.path.insert(0, str(ROOT))
    import app  # 이 시점의 환경변수로 설정이 확정된다

    scenario = Path(os.environ["EVACS_SCENARIO_DIR"]).resolve()
    app.find_proj_data()
    vtype_file = app.write_emergency_vtype_file()
    sumo_cmd = [
        "sumo", "-n", str(scenario / "roads.net.xml"),
        "--additional-files", str(vtype_file),
        "--step-length", str(app.STEP_SECONDS),
        "--no-step-log", "true",
        "--collision.action", "warn",
        "--seed", str(args.seed),
    ]
    if app.LATERAL_ENABLED:
        sumo_cmd += ["--lateral-resolution", str(app.EMERGENCY_LATERAL_RESOLUTION)]

    origin = tuple(float(v) for v in args.origin.split(","))
    dest = tuple(float(v) for v in args.dest.split(","))
    result: dict[str, Any] = {"preset": args.preset, "seed": args.seed}
    wall_start = time.monotonic()
    traci.start(sumo_cmd, port=args.port)
    try:
        import random

        registered: list[str] = []
        for index, edges in enumerate(app.route_templates(scenario / "cars.rou.xml")):
            try:
                traci.route.add(f"evacs_route_{index}", list(edges))
                registered.append(f"evacs_route_{index}")
            except traci.TraCIException:
                continue
        if not registered:
            raise RuntimeError("등록 가능한 경로가 없다 (net과 rou가 같은 지역인지 확인)")
        if app.EMERGENCY_TYPE not in traci.vehicletype.getIDList():
            raise RuntimeError(f"vType 로드 실패: {vtype_file}")

        rng = random.Random(args.seed)
        emergency_id = "EVACS_EMG_CALL_VERIFY"
        # 측방(서브레인) 이동 횟수는 app.py 함수를 감싸서 센다 — changeLane/changeSublane은
        # 요청이라 같은 스텝에 차로 인덱스가 바뀌지 않으므로 결과로는 구분할 수 없다.
        squeeze_count = {"n": 0}
        real_squeeze = app.squeeze_emergency_between_lanes

        def counting_squeeze(vehicle_id: str) -> bool:
            moved = real_squeeze(vehicle_id)
            if moved:
                squeeze_count["n"] += 1
            return moved

        app.squeeze_emergency_between_lanes = counting_squeeze
        pending: dict[str, float] = {}
        flags: dict[str, bool] = {}
        stopped_since: dict[str, float] = {}
        preempted: dict[str, dict] = {}
        preempt_seen: set[tuple[str, str]] = set()
        nudges = 0
        collisions = teleports = 0
        vehicle_seq = 0
        next_spawn = 0.0
        injected = False
        inject_time = 0.0
        arrived = False
        wait_s = 0.0
        emg_speed_sum = 0.0
        emg_samples = 0
        bg_speed_sum = 0.0
        bg_stopped = bg_samples = 0
        on_road_sum = 0
        measure_steps = 0
        steps = 0
        max_time = args.warmup + args.limit

        while True:
            traci.simulationStep()
            steps += 1
            now = cast(float, traci.simulation.getTime())
            if now > max_time:
                break
            collisions += cast(int, traci.simulation.getCollidingVehiclesNumber())
            teleports += cast(int, traci.simulation.getStartingTeleportNumber())

            for vid in traci.simulation.getDepartedIDList():
                pending.pop(vid, None)
                if app.is_emergency_vehicle(vid, flags):
                    app.apply_emergency_driving(vid)
            if injected and emergency_id in traci.simulation.getArrivedIDList():
                arrived = True
                result["travelS"] = round(now - inject_time, 1)
                break

            live_ids = cast(tuple[str, ...], traci.vehicle.getIDList())

            # 배경 차량 투입 — app.py worker 루프와 같은 조건식.
            limit = 0 if args.target <= 0 else max(10, min(50, args.target // 3))
            if (now >= next_spawn and len(live_ids) + len(pending) < args.target
                    and len(pending) < limit):
                vid = f"EVACS_CAR_{vehicle_seq:06d}"
                vehicle_seq += 1
                try:
                    traci.vehicle.add(vehID=vid, routeID=rng.choice(registered),
                                      depart="now", departLane="best", departSpeed="max")
                    pending[vid] = now
                except traci.TraCIException:
                    pass
                next_spawn = now + args.interval

            # 긴급차량 1대 수동 투입(대시보드 POST /api/emergency와 같은 경로 계산).
            if not injected and now >= args.warmup:
                origin_edge, _ = app.snap_to_drivable_edge(*origin)
                dest_edge, _ = app.snap_to_drivable_edge(*dest)
                route = cast(Any, traci.simulation.findRoute(
                    origin_edge, dest_edge, vType=app.EMERGENCY_TYPE, routingMode=0))
                if not route.edges:
                    raise RuntimeError(f"경로 없음: {origin_edge} → {dest_edge}")
                traci.route.add("evacs_emg_verify", list(route.edges))
                traci.vehicle.add(vehID=emergency_id, routeID="evacs_emg_verify",
                                  typeID=app.EMERGENCY_TYPE, depart="now",
                                  departLane="best", departSpeed="max")
                injected = True
                inject_time = now
                result["planEdges"] = len(route.edges)
                result["planDistanceM"] = round(getattr(route, "length", 0.0) or 0.0)
                result["planFreeFlowS"] = round(getattr(route, "travelTime", 0.0) or 0.0, 1)
                continue
            if not injected:
                continue

            # 운영과 같은 함수로 신호 선점 / 빈 차로 활용을 돌린다.
            app.preempt_traffic_lights(live_ids, flags, now, preempted)
            for tls_id, entry in preempted.items():
                key = (tls_id, entry["vehicle"])
                if key not in preempt_seen:
                    preempt_seen.add(key)
            if app.EMERGENCY_USE_EMPTY_LANE and emergency_id in live_ids:
                if app.nudge_emergency_to_empty_lane(emergency_id, stopped_since, now):
                    nudges += 1

            measure_steps += 1
            on_road_sum += len(live_ids)
            for vid in live_ids:
                try:
                    speed = cast(float, traci.vehicle.getSpeed(vid))
                except traci.TraCIException:
                    continue
                if vid == emergency_id:
                    emg_speed_sum += speed
                    emg_samples += 1
                    if speed < 0.1:
                        wait_s += app.STEP_SECONDS
                    continue
                bg_speed_sum += speed
                bg_samples += 1
                if speed < 0.1:
                    bg_stopped += 1

        elapsed = time.monotonic() - wall_start
        result.setdefault("travelS", None)
        result.update({
            "arrived": arrived,
            "waitS": round(wait_s, 1),
            "emgKmh": round((emg_speed_sum / emg_samples) * 3.6, 1) if emg_samples else 0.0,
            "bgKmh": round((bg_speed_sum / bg_samples) * 3.6, 1) if bg_samples else 0.0,
            "bgStopPct": round(100 * bg_stopped / bg_samples, 1) if bg_samples else 0.0,
            "onRoadAvg": round(on_road_sum / measure_steps, 1) if measure_steps else 0.0,
            "preempts": len(preempt_seen),
            "nudges": nudges,
            "squeezes": squeeze_count["n"],
            "collisions": collisions,
            "teleports": teleports,
            "stepsPerSec": round(steps / elapsed, 1) if elapsed else 0.0,
            "lateral": bool(app.LATERAL_ENABLED),
            "speedMode": app.EMERGENCY_SPEED_MODE,
            "tlsPreempt": bool(app.EMERGENCY_TLS_PREEMPT),
        })
        return result
    finally:
        try:
            traci.close()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# 부모 프로세스
# ---------------------------------------------------------------------------
def spawn(args, preset: str, seed: int) -> dict[str, Any]:
    env = dict(os.environ)
    env["EVACS_SCENARIO_DIR"] = args.scenario
    # 시나리오 evacs.json / 쉘에 남아 있는 값이 프리셋을 오염시키지 않도록
    # 모든 프리셋 키를 한 번 비우고 그 프리셋 값만 다시 넣는다.
    for key in {k for values in PRESETS.values() for k in values}:
        env.pop(key, None)
    env.update(PRESETS[preset])
    # 긴급차량은 이 스크립트가 1대만 수동 투입한다(자동 보충 off).
    env["EVACS_EMERGENCY_TARGET"] = "0"
    command = [
        sys.executable, str(Path(__file__).resolve()),
        "--child", "--preset", preset, "--seed", str(seed),
        "--scenario", args.scenario, "--target", str(args.target),
        "--interval", str(args.interval), "--warmup", str(args.warmup),
        "--limit", str(args.limit), "--port", str(args.port),
        "--origin", args.origin, "--dest", args.dest,
    ]
    done = subprocess.run(command, env=env, capture_output=True, text=True)
    for line in done.stdout.splitlines():
        if line.startswith("{"):
            return json.loads(line)
    tail = "\n".join((done.stdout + done.stderr).strip().splitlines()[-12:])
    return {"preset": preset, "seed": seed, "error": f"자식 실패(exit {done.returncode})\n{tail}"}


def mean(values: list[float]) -> float | None:
    return round(sum(values) / len(values), 1) if values else None


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scenario", default=str(DEFAULT_SCENARIO))
    parser.add_argument("--presets", default="control,stage1,full-nolat,full")
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--target", type=int, default=60, help="배경 차량 목표 대수")
    parser.add_argument("--interval", type=float, default=1.5, help="배경 차량 투입 간격(초)")
    parser.add_argument("--warmup", type=float, default=240.0)
    parser.add_argument("--limit", type=float, default=900.0)
    parser.add_argument("--port", type=int, default=8896, help="전용 TraCI 포트")
    parser.add_argument("--origin", default=DEFAULT_ORIGIN, metavar="LAT,LON")
    parser.add_argument("--dest", default=DEFAULT_DEST, metavar="LAT,LON")
    parser.add_argument("--out", default="verify-emergency.json")
    parser.add_argument("--child", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--preset", default="", help=argparse.SUPPRESS)
    args = parser.parse_args()

    args.scenario = str(Path(args.scenario).resolve())
    if args.child:
        print(json.dumps(run_one(args), ensure_ascii=False))
        return 0

    for name in ("roads.net.xml", "cars.rou.xml"):
        if not (Path(args.scenario) / name).is_file():
            print(f"FAIL 파일 없음: {Path(args.scenario) / name}")
            return 1
    presets = [p.strip() for p in args.presets.split(",") if p.strip()]
    unknown = [p for p in presets if p not in PRESETS]
    if unknown:
        print(f"FAIL 모르는 프리셋 {unknown} (가능: {', '.join(PRESETS)})")
        return 1

    rows: list[dict[str, Any]] = []
    out_path = Path(args.out).resolve()
    total = len(presets) * args.repeats
    done = 0
    for preset in presets:
        for repeat in range(args.repeats):
            seed = args.seed + repeat
            done += 1
            print(f"\n[{done}/{total}] {preset} seed={seed} — SUMO 기동(net 로딩에 수십 초)",
                  flush=True)
            row = spawn(args, preset, seed)
            rows.append(row)
            if "error" in row:
                print(f"  ERROR {row['error']}", flush=True)
            else:
                print(
                    "  소요 {travel}s 대기 {wait}s 긴급 {emg}km/h | 배경 {bg}km/h 정지 {stop}% "
                    "{road}대 | 선점 {pre} 차로 {nud} 측방 {sq} | 충돌 {col} TP {tp} "
                    "{sps}step/s".format(
                        travel=row.get("travelS") or "미도착", wait=row["waitS"],
                        emg=row["emgKmh"], bg=row["bgKmh"], stop=row["bgStopPct"],
                        road=row["onRoadAvg"], pre=row["preempts"], nud=row["nudges"],
                        sq=row["squeezes"], col=row["collisions"], tp=row["teleports"],
                        sps=row["stepsPerSec"]),
                    flush=True)
            out_path.write_text(json.dumps(
                {"scenario": Path(args.scenario).name, "args": vars(args), "runs": rows},
                ensure_ascii=False, indent=2))

    print(f"\n결과 파일: {out_path}")
    ok_rows = [r for r in rows if "error" not in r]
    if not ok_rows:
        return 1

    print("\n=== 요약 (프리셋별 평균) ===")
    print(f"{'preset':>11} {'런':>3} {'도착':>4} {'소요s':>7} {'대기s':>7} {'긴급km/h':>8} "
          f"{'배경km/h':>8} {'정지%':>6} {'선점':>4} {'차로':>4} {'측방':>4} "
          f"{'충돌':>4} {'TP':>4} {'step/s':>7}")
    summary: dict[str, dict[str, Any]] = {}
    for preset in presets:
        items = [r for r in ok_rows if r["preset"] == preset]
        if not items:
            continue
        travel = [r["travelS"] for r in items if r.get("travelS")]
        info = {
            "runs": len(items),
            "arrived": sum(1 for r in items if r.get("arrived")),
            "travelS": mean(travel),
            "waitS": mean([r["waitS"] for r in items]),
            "emgKmh": mean([r["emgKmh"] for r in items]),
            "bgKmh": mean([r["bgKmh"] for r in items]),
            "bgStopPct": mean([r["bgStopPct"] for r in items]),
            "preempts": mean([float(r["preempts"]) for r in items]),
            "nudges": mean([float(r["nudges"]) for r in items]),
            "squeezes": mean([float(r["squeezes"]) for r in items]),
            "collisions": sum(r["collisions"] for r in items),
            "teleports": sum(r["teleports"] for r in items),
            "stepsPerSec": mean([r["stepsPerSec"] for r in items]),
        }
        summary[preset] = info
        print(f"{preset:>11} {info['runs']:>3} {info['arrived']:>4} "
              f"{str(info['travelS']):>7} {str(info['waitS']):>7} {str(info['emgKmh']):>8} "
              f"{str(info['bgKmh']):>8} {str(info['bgStopPct']):>6} "
              f"{str(info['preempts']):>4} {str(info['nudges']):>4} "
              f"{str(info['squeezes']):>4} {info['collisions']:>4} {info['teleports']:>4} "
              f"{str(info['stepsPerSec']):>7}")

    print("\n=== 판정 ===")
    base = summary.get("control")
    for preset, info in summary.items():
        notes: list[str] = []
        if info["arrived"] < info["runs"]:
            notes.append("미도착 런 있음(--limit 확인)")
        if info["collisions"] or info["teleports"]:
            notes.append(f"충돌 {info['collisions']}건 / teleport {info['teleports']}건 "
                         "— 이 런은 유효하지 않다")
        if preset not in ("control", "stage1") and not info["preempts"]:
            notes.append("신호 선점 0건 — 경로에 신호 교차로가 없거나 선점이 꺼져 있다")
        if base and base["waitS"] is not None and info["waitS"] is not None and preset != "control":
            delta = base["waitS"] - info["waitS"]
            notes.append(f"control 대비 대기 {abs(delta):.1f}s "
                         f"{'감소' if delta > 0 else '증가'}")
        if base and base["travelS"] and info["travelS"] and preset != "control":
            gain = 100 * (base["travelS"] - info["travelS"]) / base["travelS"]
            notes.append(f"소요 {abs(gain):.0f}% {'단축' if gain > 0 else '증가'}")
        print(f"  {preset}: " + (" / ".join(notes) if notes else "OK"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
