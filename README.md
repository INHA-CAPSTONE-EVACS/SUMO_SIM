# EVACS · SUMO 상시 운행 테스트 (B안)

`SUMO (GUI 없음) → TraCI → Python(Flask) → 웹 지도(Leaflet)`의 연속 시뮬레이션 예제입니다.

`cars.rou.xml`은 **주행 가능한 경로 템플릿**으로만 읽습니다. 이 파일을 SUMO 실행 명령에 `-r`로 넘기지 않으므로 기존 차량이 자동으로 한 번만 주행하는 게 아니라, Python이 `traci.vehicle.add`로 차량을 반복 생성합니다.

실험 파일(도로망·경로)은 코드와 분리해 `../scenario/`에 둡니다. 복사할 필요 없습니다.

## 1. 실행하기

```bash
cd ~/EVACS-Test/EVACS-SUMO-Continuous

python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python app.py
```

다른 지역/교통량으로 실험하려면 시나리오 폴더만 바꿔치기하거나 환경변수로 지정합니다.

```bash
EVACS_SCENARIO_DIR=~/EVACS-Test/scenario-gangnam python app.py
```

브라우저에서 **http://127.0.0.1:8000**을 엽니다.

Mac에 설치된 `sumo` 실행 파일이 `PATH`에서 호출 가능해야 합니다(`sumo --version`).

**중요:** 기존에 `python app.py`로 실행 중인 Flask 웹 서버가 있다면 `Ctrl+C`로 종료하세요. 이 예제도 동일한 8000번 포트를 사용합니다.

## 2. 동작 방식

- 생성된 SUMO 도로망과 기본 경로를 불러옵니다.
- 기본 설정은 목표 차량 **60대**, 생성 간격 **1.5 시뮬레이션 초**, 속도 **1배**입니다.
- `simulationStep()`을 중단 없이 반복합니다. 차량이 전부 빠져나가도 끝나지 않습니다.
- 차량이 목적지에 도착하면 새로운 차량을 등록해 목표 수를 보충합니다.
- **출발 대기 차량**도 목표에 포함하고 대기 수 상한을 적용해 도로가 막힐 때 무한으로 차량이 쌓이는 일을 줄입니다.
- 웹에서 차량 수, 생성 간격, 속도를 변경하거나 일시정지할 수 있습니다.
- 0대로 설정하면 새 차량 생성만 멈추며 기존 차량은 목적지까지 주행합니다.
- 실제 주행 차량 수는 도로 용량, 경로 길이, 출발 대기 상황에 따라 목표보다 적을 수 있습니다.

이 예제는 별도의 종료 시간을 두지 않습니다. 종료하려면 Python 서버 터미널에서 `Ctrl+C`를 누르세요.

## 3. macOS `.pkg`의 `proj.db`

`app.py`는 중첩된 EclipseSUMO 프레임워크의 `proj.db`를 자동 탐색해 `PROJ_DATA`를 설정합니다. 실행 중에 `proj.db` 관련 오류가 뜨면 다음처럼 수동 지정하세요.

```bash
find /Library/Frameworks/EclipseSUMO.framework -name proj.db
export PROJ_DATA="<proj.db가 있는 폴더 경로>"
export PROJ_LIB="$PROJ_DATA"
python app.py
```

Conda와 충돌하면 `conda deactivate` 후 가상환경에서 실행하세요.

## 4. 파일 및 API

```text
EVACS-Test/
├── scenario/               # 실험 파일 (코드와 분리)
│   ├── roads.net.xml       # netconvert 산출 도로망
│   ├── cars.rou.xml        # duarouter 산출 경로 100개
│   ├── trips.trips.xml     # 중간 산출물 (실행에는 안 쓰임)
│   └── map.osm             # OSM 원본 (재생성용)
└── EVACS-SUMO-Continuous/
    ├── app.py              # SUMO TraCI 제어, 차량 자동 생성, Flask API
    ├── gps_push.py         # GPS WebSocket 브로드캐스터
    ├── templates/
    │   └── index.html      # 자체 웹 관제 지도
    └── requirements.txt
```

- `GET /api/roads`: SUMO 도로망 GeoJSON
- `GET /api/state`: 시간, 차량 위치, 주행 중/출발 대기 차량 수 및 설정
- `POST /api/control`: `{"action":"pause"}` 또는 `{"action":"resume"}`
- `POST /api/settings`: `{"target":80,"interval":1.5,"speed":1}`

**검증 범위:** 차량 생성·주행·실시간 표시까지입니다. 실제 모바일 앱, 구급차 출동, EVACS의 양보 판단 알고리즘은 이번 코드에 포함하지 않았습니다.

OpenStreetMap 배경 지도와 Leaflet 라이브러리 사용을 위해 웹 브라우저에 인터넷 연결이 필요합니다.
