# Car Trim Assembly & Insert (ROS2) — `final_project`

두산 협동로봇 **M0609** + **OnRobot RG2 그리퍼**를 이용해 자동차 트림(푸시 리벳/트림 클립) **조립 & 삽입**을 수행하고,  
**Firebase Realtime Database** 기반 대시보드로 *시나리오 실행/정지/재개/리셋* 및 *성공/실패 로그*를 관리하는 ROS2 패키지입니다.

> OS: **Ubuntu 22.04.5** / ROS2: **Humble**

---

## 1) System Architecture
![System architecture](docs/system_architecture1.png)
![System architecture](docs/system_architecture2.png)

- **Firebase**: UI(웹)에서 제어 명령을 기록 → 로봇 노드가 `/robot_control`을 구독(리스닝)하여 동작
- **Scenario**
  - **TRIM1**: Pick&Place + 1차 조립(Periodic) → DB 저장 → 회수(Retrieve) → 2차 체결(-30mm) → DB 저장
  - **TRIM2**: Pick&Place + 1차 조립(MoveL) → DB 저장 → 회수(Retrieve) → 2차 체결(-20mm) → DB 저장
  - **TRIM3**: Pick Only → Direct Insert → DB 저장
- **Control Command**
  - `start_p1`, `start_p2`, `start_p3`, `stop`, `resume`, `restart`
- **Data analysis**
  - `/assembly_history`(성공/실패/깊이 로그) 기반으로 추후 ML 분석 가능(폴더 `final_project/analysis/`)

---

## 2) 실행 환경

- **Ubuntu 22.04.5 LTS**
- **ROS2 Humble (Python 3.10)**
- Doosan ROS2 드라이버/라이브러리 (예: `dsr_bringup2`, `DSR_ROBOT2`, `DR_init` 사용)
- 인터넷 연결(Firebase)

---

## 3) 사용 장비

- Robot: **Doosan M0609**
- Gripper: **OnRobot RG2**
- (선택) 현장 환경에 따라 지그/피더/트레이 등

---

## 4) 폴더 구조

```
src/
└─ final_project/
   ├─ final_project/
   │  ├─ robot_motion_node.py      # 메인 제어 노드(Doosan + Firebase)
   │  ├─ index.html                # 웹 대시보드(UI)
   │  └─ analysis/                 # (선택) 데이터 분석/최적화 노트북
   ├─ launch/
   │  └─ robot_run.launch.py       # ROS2 launch
   ├─ config/
   │  └─ *.json                    # Firebase service account key (필수)
   ├─ package.xml
   └─ setup.py
```

---

## 5) 의존성 (requirements.txt)

이 패키지는 ROS2 의존성 외에 **Firebase Admin SDK**가 필요합니다.

`requirements.txt` 예시:
```txt
firebase-admin
```

설치:
```bash
python3 -m pip install --upgrade pip
python3 -m pip install -r requirements.txt
```

---

## 6) Firebase 설정 (필수)

### (1) Service Account Key (JSON)
1. Firebase Console → Project Settings → Service accounts → **Generate new private key**
2. 발급된 JSON 키 파일을 아래 경로에 넣습니다.
   - `src/final_project/config/<your-key>.json`

> ⚠️ 주의: 이 키 파일은 **절대 공개 저장소에 업로드하지 마세요.**

### (2) 코드의 경로/DB URL 수정
`final_project/robot_motion_node.py` 상단의 아래 값을 본인 프로젝트에 맞게 수정합니다.

- `SERVICE_ACCOUNT_KEY_PATH`
- `DATABASE_URL`

권장(절대경로 대신 패키지 share 경로 사용):
```python
from ament_index_python.packages import get_package_share_directory
import os

pkg_share = get_package_share_directory('final_project')
SERVICE_ACCOUNT_KEY_PATH = os.path.join(pkg_share, 'config', '<your-key>.json')
```

### (3) 웹 UI 설정
`final_project/index.html`의 `firebaseConfig`도 본인 Firebase 프로젝트 값으로 수정합니다.
(특히 `databaseURL`, `projectId` 등)

---

## 7) 사용 방법 (Launch 순서)

### 0) 워크스페이스 준비
예시(워크스페이스: `~/cobot_ws`):
```bash
mkdir -p ~/cobot_ws/src
# 이 zip의 src/ 아래 패키지를 ~/cobot_ws/src 로 복사
```

빌드:
```bash
cd ~/cobot_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 1) 터미널 1 — Doosan 로봇 bringup (실로봇)
> 아래 명령은 예시이며, 현장 IP/포트/모델에 맞게 수정하세요.

```bash
source /opt/ros/humble/setup.bash
# (필요 시) Doosan 패키지 워크스페이스 source
ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:=real host:=192.168.1.100 port:=12345 model:=m0609
```

### 2) 터미널 2 — 프로젝트 노드 실행
```bash
cd ~/cobot_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch final_project robot_run.launch.py
```

### 3) 웹 대시보드 실행
브라우저에서 `src/final_project/final_project/index.html`을 엽니다(더블클릭 또는 브라우저 열기).

- **START TRIM1/2/3**: 시나리오 시작(Reset)
- **STOP**: 일시정지(로봇 정지 + 대기)
- **RESUME**: 재개
- **RESET/RESTART**: 홈/초기화 동작(코드 로직에 따라)

### 4) 수동 성공/실패 입력(터미널)
노드가 실행 중인 터미널에 다음을 입력하면 Firebase에 로그가 쌓입니다.
- `success` + Enter
- `fail` + Enter

---

## 8) 튜닝 포인트 (현장 맞춤)

`final_project/robot_motion_node.py`에서 아래 항목을 환경에 맞게 조정합니다.

- **툴/TCP 이름**
  - `ROBOT_TOOL = "Tool Weight"`
  - `ROBOT_TCP  = "GripperDA_v1"`
- **그리퍼 I/O**
  - `DO_GRIP=1`, `DO_RELEASE=2`  (RG2 결선/설정에 따라 변경)
- **좌표**
  - `P1_PICK`, `P1_PLACE`, `P1_FINAL` 등 (티칭/캘리브레이션 필요)
- **속도/가속/강성/힘 제어 파라미터**
  - `set_velx`, `set_accx`, `task_compliance_ctrl`, `set_desired_force` 등

---

## 9) Troubleshooting

- **빌드 에러: "config/*.json 이 없다"**
  - `src/final_project/config/` 아래에 JSON 키 파일이 실제로 있는지 확인
  - 파일 확장자가 `.json`인지 확인

- **런타임 에러: `ModuleNotFoundError: firebase_admin`**
  - `pip install firebase-admin` 실행

- **런타임 에러: `DR_init` / `DSR_ROBOT2` import 실패**
  - Doosan ROS2 패키지 설치/워크스페이스 source 확인
  - bringup이 정상 실행 중인지 확인

---

## 10) Safety

- 실로봇 실행 전, 작업영역/충돌/지그 간섭/속도 제한을 반드시 검증하세요.
- E-Stop, 속도 제한, TCP/Tool 설정, 페일세이프를 현장 규정에 맞게 적용하세요.
