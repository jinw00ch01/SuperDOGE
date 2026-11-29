# SuperDOGE

**화성 자원 채취 로버의 자율 임무 스택** — ROS 2 Jazzy · Isaac Sim 5.1 · PhysX · YOLO · PPO

<p align="center">
  <img src="isaac_supervisor/web/static/img/rover_portrait.png" width="380" alt="시뮬레이터에서 렌더한 6륜 로버와 넓은 평행 집게">
</p>

절차 생성된 화성 지형에서 6륜 로버 여러 대가 **지도 없이 출발해** 광물을 찾고, 접근하고, 로봇 팔로 집어 싣고, 기지로 돌아오는 임무를 처음부터 끝까지 자동으로 수행합니다.

이 저장소는 팀 프로젝트 [`sungyu-sung/a-2_isaac`](https://github.com/sungyu-sung/a-2_isaac) 을 Ubuntu 24.04 · ROS 2 Jazzy · Isaac Sim 5.1 로 옮긴 뒤 혼자 이어 가는 개선판입니다. 원본은 발표 시연에 맞춰 여러 임시방편(정답 장애물 지도, 광물 순간이동 부착, 지구 중력 등)에 기대고 있었고, 이 저장소의 작업은 **그 임시방편을 하나씩 측정으로 확인하고 걷어내는 과정**입니다.

---

## 목차

- [주요 결과](#주요-결과)
- [시스템 구성](#시스템-구성)
- [엔지니어링 프로세스](#엔지니어링-프로세스)
- [검증 체계](#검증-체계)
- [사례](#사례)
- [빠른 시작](#빠른-시작)
- [문서](#문서)
- [알려진 한계와 다음 단계](#알려진-한계와-다음-단계)

---

## 주요 결과

원본과 같은 조건에서 다시 잰 값입니다. 측정 방법과 표본은 각 문서에 있습니다.

| 영역 | 원본 | SuperDOGE | 문서 |
|---|---|---|---|
| 광물 위치 추정 (수평 오차 중앙값) | 18.7 cm | **3.7 cm** | [perception](docs/engineering/perception.md) |
| 광물 파지 | 2.5 m 안의 광물을 손끝으로 순간이동해 부착 | **집게로 조여 마찰만으로 듦** (부착용 joint 없음) | [grasping](docs/engineering/grasping.md) |
| 장애물 지도 | 지형과 함께 만든 정답 지도 | **주행 중 센서로 작성**, 막히면 다시 계획 | [mapping](docs/engineering/mapping-and-navigation.md) |
| 구동 접지력 | 설정 마찰의 60\~65 % (모델 결함) | **설정값 그대로**, 등판 한계 20° → 23\~25° | [physics](docs/engineering/physics-and-traction.md) |
| 광물 접근 (같은 조건 10 분) | 접근 20 번 중 9 번을 도중에 놓침 | 놓침 **0**, 집기 자리 도착 **11/11** | [approach](docs/engineering/mineral-approach.md) |
| 전복 (평가 환경, 로버 16 대 × 15 분) | 8 회 | **2\~3 회**. 넘어지면 팔로 일어섬 (선택 기능, 평가 성공률 98 %) | [tilt guard](docs/engineering/tilt-guard.md) · [RL](docs/engineering/reinforcement-learning.md) |
| 동시 운용 | 2 대 | **3 대** — 표준 시험에서 광물 18 개 수집, 중복 0 | [multi-rover](docs/engineering/multi-rover.md) |
| 실행 속도 (로버 3 대) | 실시간의 0.24 배 (고화질 구성은 0.17 배) | **0.63 배** (고화질 구성 **0.72 배**) — 화질·물리는 그대로 | [performance](docs/engineering/performance.md) |
| 관제 | 로컬 화면, 버튼은 자리만 있음 | 원격 접속·접근 제어, 운영자 명령 9 종 동작·기록 | [web HUD](docs/engineering/web-hud.md) |

항목별 전체 비교는 [원본 대비 변경 사항](docs/engineering/changes-from-original.md)에 있습니다.

---

## 시스템 구성

로버마다 같은 노드 묶음이 namespace(`/rover_N`) 안에서 돌고, 로버끼리는 위치·광물·목표만 공유합니다.

```mermaid
flowchart LR
  subgraph SIM["Isaac Sim 5.1 · isaac_sim"]
    PHY["PhysX<br/>화성 중력·마찰<br/>로버 · 팔 · 집게"]
    SEN["센서<br/>RGB-D · 손목 카메라<br/>지형 스캐너 · odom"]
  end
  subgraph ROVER["로버별 스택 · /rover_N"]
    PER["isaac_perception<br/>YOLO + 깊이 → 광물 좌표"]
    MAP["isaac_drive<br/>위험 지도 · 높이 지도"]
    COV["isaac_drive<br/>탐색 경로 (BCD + A*)"]
    MM["isaac_supervisor<br/>임무 관리 (상태 기계)"]
    ARM["isaac_manipulation<br/>IK · 마찰 파지"]
  end
  HUD["Web HUD<br/>관제 · 운영자 명령"]
  PEER["다른 로버"]
  SEN --> PER --> MM
  SEN --> MAP --> COV --> MM
  MAP --> MM
  MM -->|"주행 명령"| PHY
  MM -->|"집기 요청 (action)"| ARM
  ARM --> PHY
  MM <--> HUD
  MM <-.->|"위치 · 광물 · 목표 조정"| PEER
```

| 패키지 | 책임 |
|---|---|
| `isaac_sim` | 시뮬레이터 실행, 물리 모델(중력·마찰·바퀴 형상), 센서, 강화학습 환경 |
| `isaac_perception` | 광물 검출과 world 좌표 추정 |
| `isaac_drive` | 주행 중 위험 지도·높이 지도 작성, 탐색 경로, A* 계획, 학습 정책 실행 노드 |
| `isaac_supervisor` | 임무 상태 기계, 로버 간 협조, 안전 동작(E-STOP·기울기 반사), Web HUD |
| `isaac_manipulation` | 팔 기구학(DH + DLS-IK), 손목 카메라 보정, 집기 동작 |
| `isaac_bringup` · `isaac_interfaces` | launch 구성, msg/action 정의 |

**임무 상태 기계**

```mermaid
stateDiagram-v2
  [*] --> EXPLORE
  EXPLORE --> APPROACH: 광물 발견 (기억·공유)
  APPROACH --> PICK_READY: 집기 자리 도착
  APPROACH --> EXPLORE: 길 없음 · 진척 없음
  PICK_READY --> EXPLORE: 집기 완료 또는 실패
  PICK_READY --> RETURN_TO_BASE: 목표 수량 달성
  EXPLORE --> RETURN_TO_BASE: 배터리 · 운영자 명령
  RETURN_TO_BASE --> MISSION_COMPLETE: 기지 도착
  MISSION_COMPLETE --> [*]
```

어느 단계에서든 `E-STOP`(운영자), `MANUAL`(수동 주행), `RECOVERY`(넘어짐 복구)가 끼어들 수 있고, 끝나면 하던 단계로 돌아갑니다. 파일 단위 구조는 [저장소 구조](docs/engineering/repository-layout.md)에 있습니다.

---

## 엔지니어링 프로세스

모든 변경은 같은 순서를 거쳤습니다.

```mermaid
flowchart LR
  A["관찰<br/>증상을 수치로 정의"] --> B["계측<br/>기록기 · 프로파일러"]
  B --> C["원인 확정<br/>재현으로 검증"]
  C --> D["수정<br/>끌 수 있는 스위치와 함께"]
  D --> E["검증<br/>회귀 · 결함 주입 · 재생"]
  E --> F["기록<br/>문서 · 단계별 커밋"]
  E -.->|"효과 없음"| G["되돌리고<br/>음성 결과로 기록"]
```

**1. 증상을 수치로 바꾼다.** "오르막에서 힘이 달린다", "느리다" 같은 관찰은 측정 가능한 정의로 바꾼 뒤에 다룹니다. 접지력은 바퀴를 일정 속도로 헛돌리며 잰 차체 가속도로, 실행 속도는 600 step 구간의 실시간 배율로 정의했습니다.

**2. 고치기 전에 잰다.** 원인으로 보이는 것을 바로 고치지 않고 먼저 기록합니다. 주행 명령·odom·단계 전환을 함께 남기는 기록기, 물리 접촉 기록, 시뮬레이터 내장 프로파일러, 스레드별 CPU 표본기를 만들거나 붙였습니다. 여러 번 처음 가설이 틀렸습니다 — 느린 원인은 GPU 가 아니라 CPU 전력 제한이었고, 기지 복귀 실패의 원인은 다른 로버가 아니라 목표 선택 방식이었습니다.

**3. 원인을 재현으로 확정한다.** 수정 전의 코드가 같은 입력에서 실패하는 것을 다시 보인 뒤에 고칩니다. 실기 재현이 어려운 결함은 주행 중 지도를 기록해 계획기를 오프라인으로 다시 돌리거나, 가짜 장애물·가짜 로버를 주입해 만들었습니다.

**4. 수정에는 스위치를 단다.** 동작을 바꾸는 변경은 실행 옵션이나 launch 인자로 끌 수 있게 하고 기본값을 명시했습니다 (`--physics`, `--grasp`, `--wheel-collider`, `map_source`, `tilt_guard`, `--physics-usd-sync` …). 원본 동작과 언제든 비교할 수 있고, 회귀가 생기면 범위를 좁힐 수 있습니다. 로버 모델 파일(USD)은 고치지 않고 실행 시점에 덮어씁니다.

**5. 한 번에 한 가지를 바꾸고 같은 시험으로 다시 잰다.** 성능 작업에서는 수정을 하나씩 켜면서 같은 구간 지표를 비교했고, 발열로 조건이 흔들리는 환경에서는 켬/끔을 90 초씩 번갈아 재서 시간에 따른 변화를 상쇄했습니다.

**6. 효과가 없으면 되돌리고 그 사실을 남긴다.** 채택하지 않은 것도 기록했습니다: 비탈 균형 정책(전복 0 이지만 거의 움직이지 않아서 얻은 값), GPU 전력 상한 올리기(차이 없음), 스캐너 자기 몸 검사 줄이기(1.09 → 1.08 초). 각 문서의 "남은 문제"·"한계" 절에는 고치지 못한 것을 적었습니다.

**7. 단계가 끝나면 문서와 함께 커밋한다.** 원인·수정·측정값을 문서에 적고 단계 단위로 커밋했습니다. 문서의 숫자는 커밋 전에 기록과 다시 대조했습니다.

---

## 검증 체계

단위 시험보다 **시나리오 단위의 시스템 시험**에 무게를 두었습니다. 결함 대부분이 노드 하나가 아니라 시뮬레이터·센서·계획·제어가 맞물리는 지점에서 나왔기 때문입니다.

| 방법 | 내용 | 쓴 곳 |
|---|---|---|
| 표준 회귀 시험 | 같은 지형·로버 3 대·로버당 광물 6 개. 수집 수, 중복, 집기 실패, 예외, 로버 간 최소 거리를 자동 집계 | 다중 로버 도입 이후 모든 단계의 마지막 확인 |
| 결함 주입 | 실행 중인 스택에 가짜 위험 칸 고리, 가짜 로버, 가짜 목표 선점, 강제 전복(`--flip-at`)을 넣어 드문 상황을 만듦 | [둘러싸인 로버](docs/engineering/postmortem-enclosed-rover.md), [기지 복귀](docs/engineering/postmortem-return-to-base.md), [넘어짐 복구](docs/engineering/reinforcement-learning.md) |
| 기록 재생 | 주행 중 지도·위치를 5 초마다 남기고, 계획기를 수정 전·후 방식으로 오프라인 재실행 | 기지 복귀: 지도 692 장에서 실패 24 → 0 |
| 병렬 평가 환경 | 로버 16 대를 한 장면에 놓고 지표(도달 수, 전복, 헛돎)를 집계 | [전복 분석](docs/engineering/tilt-guard.md), [정책 비교](docs/engineering/reinforcement-learning.md) |
| 물리 실측 | 설정한 중력·마찰이 실제로 나오는지 시뮬레이터 안에서 측정 | [접지력 교정](docs/engineering/physics-and-traction.md) |
| 프로파일링 | step 단위 호출 트리, 스레드별 CPU, 전력·클럭·온도 표본 | [성능](docs/engineering/performance.md) |
| 교대 A/B | 조건이 시간에 따라 변할 때 켬/끔을 번갈아 측정 | 성능 작업의 GPU 전력 설정 비교 |

---

## 사례

### 접지력 — "모터가 약하다" 가 아니라 바퀴가 떠 있었다

오르막 20° 근처에서 로버가 서 버렸습니다. 마찰 계수로 계산한 한계는 27.5° 였습니다. 접촉 기록을 보니 헛도는 동안 **물리 step 의 82 % 에서 바퀴가 땅에 닿아 있지 않았습니다.** 바퀴 충돌 형상이 mesh 의 convex hull, 즉 다각형이어서 꼭짓점이 땅을 치며 떠오른 것입니다. 축에 중심을 맞춘 캡슐로 바꾸자 구동 접지력이 설정값의 60\~65 % 에서 설정값 그대로가 됐습니다. 제어기를 학습시켜 넘으려던 한계가 모델 결함이었습니다.
→ [물리 모델과 접지력](docs/engineering/physics-and-traction.md)

### 성능 — 한계는 GPU 가 아니라 CPU 전력 20 W 였다

로버 3 대의 실행 속도가 실시간의 0.24 배였습니다. 먼저 하지 않아도 되는 일(구독자 없는 카메라 렌더, 같은 영상 재추론, 지도 통째 전송)을 없애 0.63 배로 올렸습니다. 그 뒤 화질을 로버 1 대 때 수준으로 올린 구성에서 프로파일러로 주 스레드를 열어 보니 물리만 도는 step 의 80 % 가 아무도 그리지 않는 장면에 위치를 쓰는 일이었고, 실행 1\~2 분 뒤부터는 표면 온도 센서 때문에 CPU 전력 상한이 65 W 에서 20 W 로 내려가 있었습니다. 쓰기를 그리는 step 으로 미루고, 대기만 하던 작업 스레드를 줄이고, 주 스레드를 성능 코어에 고정해 같은 전력에서 0.48 → 0.72 배가 됐습니다. 화질과 물리 계산은 바꾸지 않았습니다.
→ [시뮬레이션 성능](docs/engineering/performance.md)

### 기지 복귀 — 실기에서 한 번 본 결함을 기록 재생으로 24 번 재현

로버 한 대가 광물을 다 모으고도 기지 16 m 앞에서 "길 없음" 으로 임무를 끝냈습니다. 다시 일어나기를 기다리는 대신 주행 중 지도를 5 초마다 기록해, 수정 전 계획 방식을 지도 692 장에 다시 돌렸습니다. 24 장에서 같은 실패가 나왔고 원인이 드러났습니다 — 복귀 목표가 한 점이라 막히면 "가장 가까운 빈 칸" 으로 옮기는데, 그 칸이 사방이 막힌 틈이었습니다. 목표를 "도착 원 안의 닿을 수 있는 칸 어디든" 으로 바꾸자 같은 지도에서 실패가 0 이 됐고, 가짜 장애물 주입 시험에서 첫 구현의 결함(장애물 건너편에서 계획을 시작)을 하나 더 잡았습니다.
→ [사후 분석 — 기지 복귀 실패](docs/engineering/postmortem-return-to-base.md)

---

## 빠른 시작

요구 사항: Ubuntu 24.04, ROS 2 Jazzy, Isaac Sim 5.1 (PyPI), NVIDIA RTX GPU. 설치와 빌드는 [시작하기](docs/engineering/getting-started.md)에 있습니다.

```bash
# 터미널 1 — 시뮬레이터
cd ~/dev_ws/rover_ws/src/a2_isaac
tools/isaac-pypi isaac_sim/scripts/run_vehicle_v3.py --terrain terrain_00026 --rovers rover_1 rover_2

# 터미널 2 — 임무 스택 + Web HUD
source /opt/ros/jazzy/setup.bash && source ~/dev_ws/rover_ws/install/setup.bash
ros2 launch isaac_bringup mvp_multi.launch.py

# 터미널 3 — 관제 화면
xdg-open http://localhost:8088
```

기본 구성은 로버 2 대가 광물을 2 개씩 모아 기지로 돌아오는 임무입니다. 로버 3 대 구성과 옵션은 [시작하기](docs/engineering/getting-started.md)를 보세요.

---

## 문서

상세 내용은 [`docs/engineering/`](docs/engineering/README.md) 에 주제별로 나누어 두었습니다.

| 분류 | 문서 |
|---|---|
| 시작 | [시작하기](docs/engineering/getting-started.md) · [저장소 구조](docs/engineering/repository-layout.md) · [원본 대비 변경 사항](docs/engineering/changes-from-original.md) |
| 시뮬레이션 충실도 | [물리 모델과 접지력](docs/engineering/physics-and-traction.md) · [광물 파지](docs/engineering/grasping.md) |
| 자율 기능 | [광물 위치 추정](docs/engineering/perception.md) · [지도 작성과 주행](docs/engineering/mapping-and-navigation.md) · [광물 접근](docs/engineering/mineral-approach.md) · [기울기 반사](docs/engineering/tilt-guard.md) · [로버 3 대 운용](docs/engineering/multi-rover.md) · [강화학습 실험](docs/engineering/reinforcement-learning.md) |
| 운영 | [Web HUD](docs/engineering/web-hud.md) · [시뮬레이션 성능](docs/engineering/performance.md) |
| 사후 분석 | [둘러싸인 로버](docs/engineering/postmortem-enclosed-rover.md) · [기지 복귀 실패](docs/engineering/postmortem-return-to-base.md) |

원본 프로젝트 시절의 설계 문서와 발표 자료는 [`docs/`](docs/) 에 기록용으로 남아 있습니다.

---

## 알려진 한계와 다음 단계

- **위치 추정은 시뮬레이터의 정답 odom 을 씁니다.** 원본의 EKF·지형 대조 노드는 저장소에 있지만 임무 스택에 연결하지 않았습니다. 남은 임시방편 가운데 가장 큰 것입니다.
- **시뮬레이션에서만, 노트북 한 대에서 검증했습니다.** 여러 평가가 조건당 1 회 실행이라, 문서에는 우연 범위 안의 차이를 결론으로 쓰지 않았습니다.
- **자동화된 단위 시험과 CI 가 없습니다.** 검증은 위의 시나리오 시험에 의존합니다. 개발 중에 쓴 측정·주입 스크립트는 워크스페이스에만 있고 이 저장소에는 아직 들어 있지 않습니다.
- **위에서 보이지 않는 턱**은 깊이 카메라로 알 수 없어, 구조물 둘레의 파인 자리에서 전복이 남아 있습니다 (넘어지면 팔로 일어섭니다).
- **지도를 거의 모르는 상태의 기지 복귀**는 막힌 쪽을 가 본 뒤에야 돌아가므로 오래 걸릴 수 있습니다.
- **강화학습 구동 조절기**는 평가 환경에서 고정 제한보다 목표에 더 많이 도달했지만 전복은 줄이지 못했고, 임무 스택 검증이 끝나지 않아 기본값은 꺼짐입니다.
