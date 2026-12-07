# SuperDOGE: 화성 자원 채취 로버의 자율 임무 스택

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)
![Isaac Sim 5.1](https://img.shields.io/badge/Isaac%20Sim-5.1-76B900?logo=nvidia&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.11%20%7C%203.12-3776AB?logo=python&logoColor=white)
![PyTorch PPO](https://img.shields.io/badge/PyTorch-PPO-EE4C2C?logo=pytorch&logoColor=white)
![YOLO](https://img.shields.io/badge/Detection-YOLO-00FFFF)
![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)

> 절차 생성된 화성 지형에서 6륜 로버 세 대가 지도 없이 출발해 광물을 찾고, 팔로 집어 싣고, 기지로 돌아온다.
> 넘어지면 강화학습으로 배운 동작으로 팔을 짚고 일어나 하던 임무를 이어 간다.

개인 프로젝트 · 팀 프로젝트 [`a-2_isaac`](https://github.com/sungyu-sung/a-2_isaac) 의 개선판 · 2026-11-23 ~ 2026-12-07 · Isaac Sim 5.1 시뮬레이션

**바로 가기** · [원본 대비 변경 사항](docs/engineering/changes-from-original.md) · [강화학습 실험](docs/engineering/reinforcement-learning.md) · [개발 방식과 검증 체계](docs/engineering/process-and-verification.md) · [시작하기](docs/engineering/getting-started.md) · [문서 목록](docs/engineering/README.md)

<p align="center">
  <a href="docs/assets/hud_mission.mp4"><img src="docs/assets/hud_mission_poster.jpg" alt="관제 화면을 녹화한 시험 영상의 한 장면. 위에 카메라 세 칸, 아래에 탐색 지도와 상태 수치, 이벤트 기록이 있다" width="960"></a><br>
  <sub>시험 영상 (40 초, 5 배속). 그림을 누르면 재생된다. 로버 3 대가 지도 없이 출발해 광물을 3 개씩 모으고 기지로 돌아올 때까지, 실행 중인 관제 화면(Web HUD)을 처음부터 끝까지 녹화한 것이다. 화면은 rover_1 을 고른 상태이고, 각 칸의 뜻은 <a href="#관제-화면-web-hud">3장의 관제 화면</a>에 있다.</sub>
</p>

---

## 목차

1. [프로젝트 개요](#1-프로젝트-개요)
2. [원본에서 달라진 것](#2-원본에서-달라진-것)
3. [시스템 구성](#3-시스템-구성)
4. [임무 흐름](#4-임무-흐름)
5. [핵심 기술](#5-핵심-기술)
6. [강화학습](#6-강화학습)
7. [주요 설계 결정](#7-주요-설계-결정)
8. [문제 해결 사례](#8-문제-해결-사례)
9. [검증 결과](#9-검증-결과)
10. [빠른 시작](#10-빠른-시작)
11. [리포지토리 구조](#11-리포지토리-구조)
12. [문서 지도](#12-문서-지도)
13. [한계와 다음 단계](#13-한계와-다음-단계)

---

## 1. 프로젝트 개요

| 항목 | 내용 |
|---|---|
| 한 줄 설명 | 로버 여러 대가 지도 없이 광물을 찾아 수집하고 기지로 복귀하는 ROS 2 자율 임무 스택 |
| 임무 | 탐색 → 광물 접근 → 집기 → 목표 수량까지 반복 → 기지 복귀 |
| 로버 | 6륜 차체 + 6축 팔(M0609 모델) + 넓은 평행 집게. 최대 3 대를 동시에 운용 |
| 센서 | RGB-D 카메라 · 손목 카메라 · 지형 스캐너(360° 거리 센서) · odom(시뮬레이터 정답값) |
| 소프트웨어 | ROS 2 Jazzy · Isaac Sim 5.1(PhysX) · Python · YOLO · PyTorch(PPO 학습) |
| 실행 환경 | Ubuntu 24.04, RTX 5060 Laptop(8 GB) 노트북 한 대 |
| 규모 | 패키지 7개 · Python 약 19,000줄 · 개선 작업 커밋 45건(원본 이력 194건 위에 쌓음) |

팀 프로젝트 원본을 Ubuntu 24.04 · ROS 2 Jazzy · Isaac Sim 5.1 로 옮긴 뒤 혼자 이어 간 저장소다. 원본은 발표 시연에 맞추느라 정답 장애물 지도, 광물 순간이동 부착, 지구 중력 같은 임시방편을 쓰고 있었다. 여기서 한 일은 그 임시방편을 하나씩 측정으로 확인하고 걷어내는 것이었다. 고친 것마다 실행 옵션을 달아 두어서 원본 동작을 지금도 같은 조건으로 다시 돌려 볼 수 있다.

## 2. 원본에서 달라진 것

<p align="center">
  <img src="docs/assets/before_after.png" alt="원본과 SuperDOGE 를 비교한 막대 그래프 여섯 개: 광물 위치 추정 오차 18.7 cm 에서 3.7 cm, 접근 중 놓침 20 번 중 9 번에서 0 번, 전복 8 회에서 2~3 회, 구동 접지력 60~65 % 에서 100 %, 실행 속도 0.24 배에서 0.63 배, 동시 운용 로버 2 대에서 3 대" width="900"><br>
  <sub>원본과 같은 조건에서 다시 잰 수치 여섯 개. 측정 방법과 표본은 아래 표의 문서에 있다.</sub>
</p>

| 영역 | 원본 | SuperDOGE | 문서 |
|---|---|---|---|
| 광물 위치 추정 (수평 오차 중앙값) | 18.7 cm | **3.7 cm** | [perception](docs/engineering/perception.md) |
| 광물 파지 | 2.5 m 안의 광물이 손끝으로 순간이동해 붙음 | **집게로 조여 마찰만으로 듦** (부착용 joint 없음) | [grasping](docs/engineering/grasping.md) |
| 장애물 지도 | 지형과 함께 만들어 둔 정답 지도 | **주행 중 센서로 작성**, 막히면 다시 계획 | [mapping](docs/engineering/mapping-and-navigation.md) |
| 구동 접지력 | 설정 마찰의 60\~65 % (모델 결함) | **설정값 그대로**, 등판 한계 20° → 23\~25° | [physics](docs/engineering/physics-and-traction.md) |
| 광물 접근 (같은 조건 10 분) | 접근 20 번 중 9 번을 도중에 놓침 | 놓침 **0**, 집기 자리 도착 **11/11** | [approach](docs/engineering/mineral-approach.md) |
| 전복 (평가 환경, 로버 16 대 × 15 분) | 8 회 | **2\~3 회** | [tilt guard](docs/engineering/tilt-guard.md) |
| 넘어진 뒤 | 임무 종료 | **팔로 땅을 밀어 일어섬** (강화학습 정책, 평가 성공률 98 %) | [RL](docs/engineering/reinforcement-learning.md) |
| 동시 운용 | 2 대 | **3 대**. 표준 시험에서 광물 18 개 수집, 중복 0 | [multi-rover](docs/engineering/multi-rover.md) |
| 실행 속도 (로버 3 대) | 실시간의 0.24 배 | **0.63 배**. 화질과 물리 계산은 그대로 | [performance](docs/engineering/performance.md) |
| 관제 | 로컬 화면, 버튼은 자리만 있음 | 원격 접속과 접근 제어, 운영자 명령 9 종 | [web HUD](docs/engineering/web-hud.md) |

항목별 전체 비교는 [원본 대비 변경 사항](docs/engineering/changes-from-original.md)에 있다.

**광물 파지.** 같은 지형에서 같은 광물을 두 방식으로 집게 했다. 원본의 집게는 10 cm 까지만 벌어져 약 20 cm 크기의 광물을 쥘 수 없다. 그래서 원본은 광물을 손가락에 붙이는 joint 를 만들어 들어 올렸다. 개선판은 집게를 넓은 평행 집게로 바꾸고 조이는 힘과 마찰로만 든다.

<table>
  <tr>
    <td width="50%" align="center"><img src="docs/assets/grasp_before.gif" alt="원본 방식. 좁은 집게가 광물 옆에 닿자 광물이 손가락에 붙어 올라간다"><br><sub>원본 방식. 집게가 광물을 쥐지 못한 채 광물이 손가락으로 옮겨 붙는다.</sub></td>
    <td width="50%" align="center"><img src="docs/assets/grasp_after.gif" alt="개선판. 넓은 평행 집게가 광물을 양쪽에서 조여 들어 적재함에 놓는다"><br><sub>개선판. 양쪽에서 조여 들어 적재함에 놓는다. 부착용 joint 는 없다.</sub></td>
  </tr>
</table>

<p align="center">
  <sub>둘 다 terrain_00015 의 같은 광물이고 1.6 배속이다. 왼쪽은 <code>--grasp magic --gripper rg2</code> 로 원본 동작을 켠 실행, 오른쪽은 기본값이다. 조건과 소요 시간은 <a href="docs/engineering/grasping.md">광물 파지</a>에 있다.</sub>
</p>

**넘어진 뒤.** 원본은 로버가 넘어지면 임무가 거기서 끝났다. 개선판은 팔 관절 6개로 땅을 밀어 일어선 뒤 하던 단계로 돌아간다.

<p align="center">
  <img src="docs/assets/self_right_in_mission.gif" alt="구조물 옆 턱에서 옆으로 넘어진 로버가 팔로 땅을 밀어 다시 일어서는 장면" width="480"><br>
  <sub>표준 시험 도중 실제로 넘어진 장면이다(강제로 뒤집은 것이 아니다). 구조물 둘레의 턱에서 넘어졌고 5.0 초 만에 일어나 탐색을 계속했다. 1.5 배속.</sub>
</p>

## 3. 시스템 구성

로버마다 같은 노드 묶음이 namespace(`/rover_N`) 안에서 돌고, 로버끼리는 위치 · 광물 · 목표만 주고받는다.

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
| `isaac_sim` | 시뮬레이터 실행, 물리 모델(중력 · 마찰 · 바퀴 형상), 센서, 강화학습 환경 |
| `isaac_perception` | 광물 검출과 world 좌표 추정 |
| `isaac_drive` | 주행 중 위험 지도 · 높이 지도 작성, 탐색 경로, A* 계획, 학습 정책 실행 노드 |
| `isaac_supervisor` | 임무 상태 기계, 로버 간 협조, 안전 동작(E-STOP · 기울기 반사), Web HUD |
| `isaac_manipulation` | 팔 기구학(DH + DLS-IK), 손목 카메라 보정, 집기 동작 |
| `isaac_bringup` · `isaac_interfaces` | launch 구성, msg · action 정의 |

파일 단위 구조는 [저장소 구조](docs/engineering/repository-layout.md)에 있다.

### 관제 화면 (Web HUD)

<p align="center">
  <img src="docs/assets/hud.jpg" alt="관제 화면. 위쪽에 추적 카메라, 차체 카메라의 검출 화면, 손목 카메라가 있고 아래쪽에 탐색 지도, 임무 단계와 배터리, 이벤트 기록, 운영자 명령 버튼이 있다" width="900"><br>
  <sub>rover_1 을 고른 관제 화면. 위 줄이 카메라 세 칸, 아래 줄이 왼쪽부터 탐색 지도 · 상태 수치 · 이벤트 기록 · 초상화와 자세계 · 운영자 명령이다. 접속 주소 표시는 그림에서 지웠다.</sub>
</p>

브라우저에서 `http://localhost:8088` 로 연다. 위쪽 탭에서 로버를 고르면 카메라 세 칸, 상태 수치, 이벤트 기록, 명령 버튼이 그 로버 것으로 바뀐다. 탐색 지도는 어느 로버를 골라도 같다.

| 칸 | 보여 주는 것 | 쓰임 |
|---|---|---|
| **ROVER – CHASE** | 로버 뒤 6 m · 위 3 m 에서 따라가는 추적 카메라 (1280×720). 차체가 기울어도 카메라는 수평을 유지한다 | 주행, 집기, 넘어지고 일어서는 모습을 밖에서 본다. 관제용이고 임무 판단에는 쓰지 않는다 |
| **BODY – YOLO** | 차체 앞 RGB-D 카메라 영상에 검출 상자를 그린 것 | 로버가 지금 무엇을 광물로 보고 있는지 확인한다. 이 카메라의 검출과 깊이로 광물 좌표를 구하고, 깊이로 위험 지도를 만든다 |
| **ARM CAM** | 팔 끝에 달려 집게 쪽을 보는 손목 카메라 | 집기 직전에 광물의 수평 위치를 다시 재서 손끝을 맞춘다. 집게가 광물 위에 제대로 왔는지 보인다 |
| **COVERAGE MAP** | 세 로버가 만든 지도를 합친 것. 노랑은 탐색을 마친 칸, 빨강은 장애물로 표시한 칸, 검정은 아직 못 본 칸이다. 그 위에 로버 위치와 경로, 공유한 광물, 탐색 목표가 그려진다 | 탐색이 얼마나 진행됐는지, 누가 어느 광물로 가는지 본다. 광물 아이콘의 고리 색이 그 광물로 가는 로버의 색이다 |
| **상태 수치** | 임무 단계(PHASE), 배터리, 수집 수, 위치와 방향, 속도, 기울기, 주행 명령, 하는 일(TASK), 오류. TERRAIN 은 로버 둘레 12 m 의 높낮이 그림이다 | 로버가 멈췄을 때 어느 단계에서 무엇을 하다 멈췄는지 확인한다 |
| **EVENT LOG** | 단계 전환, 목표 선택과 포기, 다른 로버에게 양보, 운영자가 누른 명령과 로버의 응답. 최신이 위다 | 로버가 왜 그렇게 움직였는지를 시간순으로 따라간다. COPY 로 전체(최대 400 줄)를 복사해 기록으로 남긴다 |
| **초상화 · 자세계** | 고른 로버의 이름과 상태, roll · pitch · 기울기. 기울기는 25° 부터 노랑, 40° 부터 빨강이다 | 전복 위험을 본다. 테두리 색이 수동 · 복구 · E-STOP 상태를 알린다 |
| **ACTIONS** | 자율/수동 전환, E-STOP, 기지 복귀, 초기화, 다시 계획, 목표 건너뛰기, 지도 비우기 등 9 종 | 운영자가 임무에 끼어든다. E-STOP 만 모든 로버에게 가고 나머지는 고른 로버에게 간다 |

버튼별 동작, 다른 기기나 인터넷에서 여는 방법, 접근 키, 화면 녹화는 [Web HUD](docs/engineering/web-hud.md)에 있다.

## 4. 임무 흐름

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

어느 단계에서든 `E-STOP`(운영자), `MANUAL`(수동 주행), `RECOVERY`(넘어짐 복구)가 끼어들 수 있고, 끝나면 하던 단계로 돌아간다. 채취 도중에 넘어졌다면 탐색부터 다시 한다.

## 5. 핵심 기술

| 영역 | 구현 요점 | 문서 |
|---|---|---|
| **물리 모델** | 화성 중력 3.72 m/s², 레골리스와 바위의 접촉 마찰, 중력에 맞춘 속도 · 가속 제한. 바퀴 충돌 형상을 축 중심의 캡슐로 교정 | [physics](docs/engineering/physics-and-traction.md) |
| **광물 위치 추정** | YOLO 검출과 깊이 영상에서 world 좌표를 구한다. 영상이 찍힌 시각의 자세로 변환하고 회전 중 검출은 버린다 | [perception](docs/engineering/perception.md) |
| **지도 작성과 주행** | 깊이 카메라와 지형 스캐너로 주행 중에 위험 지도와 높이 지도를 만든다. 탐색 경로는 BCD, 이동은 A*, 새 장애물이 경로를 막으면 다시 계획한다 | [mapping](docs/engineering/mapping-and-navigation.md) |
| **광물 접근** | 한 번 본 광물을 기억해 장애물을 돌아가는 동안에도 목표를 유지한다. 제동 곡선으로 집기 자리에 멈추고 오검출을 거른다 | [approach](docs/engineering/mineral-approach.md) |
| **파지** | DH + DLS-IK 로 팔을 움직이고, 집기 직전에 손목 카메라로 수평 위치를 보정한다(손끝 오차 평균 4.0 → 1.4 cm). 조여서 마찰로 든다 | [grasping](docs/engineering/grasping.md) |
| **기울기 반사** | 앞이 30° 넘게 들리거나 옆으로 32° 넘게 기울면 밀기를 멈추고 0.5 m 물러난 뒤 그 앞을 위험으로 표시한다 | [tilt guard](docs/engineering/tilt-guard.md) |
| **넘어짐 복구** | 60° 넘게 기운 채 2 초 멈춰 있으면 PPO 정책이 팔을 움직여 일으킨다. 그동안 임무 단계는 `RECOVERY` 다 | [RL](docs/engineering/reinforcement-learning.md) |
| **로버 3 대 운용** | 서로 가장 먼 자리에서 출발하고, 경로에서 서로를 피하고, 본 광물과 고른 목표를 공유해 같은 광물을 두 대가 집지 않는다 | [multi-rover](docs/engineering/multi-rover.md) |
| **관제** | 포트 하나로 다른 기기와 인터넷에서 열리는 Web HUD. 접근 키, 운영자 명령 9 종의 실행과 기록, 화면 녹화 | [web HUD](docs/engineering/web-hud.md) |
| **성능** | 구독자 없는 카메라 렌더와 같은 영상의 재추론 같은 낭비를 없애고, 주 스레드 병목을 프로파일러로 찾아 줄였다 | [performance](docs/engineering/performance.md) |

<p align="center">
  <img src="docs/assets/three_rovers.gif" alt="로버 세 대의 추적 카메라 영상을 나란히 놓은 화면. 왼쪽 로버는 광물 앞에 서 있고 나머지 둘은 주행 중이다" width="960"><br>
  <sub>로버 3 대 운용. 표준 시험(terrain_00015)의 같은 12 초를 로버별 추적 카메라로 본 장면이고 2 배속이다. 왼쪽 로버는 광물을 집고 있고 나머지 두 대는 탐색 중이다.</sub>
</p>

## 6. 강화학습

제어 정책 세 개를 PPO 로 학습해 평가했다. 넘어짐 복구는 표준 시험에서 쓰고, 구동 조절기는 선택 기능으로 남겼고, 비탈 균형은 채택하지 않았다. PPO 구현과 학습 환경, ROS 노드로 내보내는 경로는 외부 RL 라이브러리 없이 직접 만들었다.

<p align="center">
  <img src="docs/assets/righting_untrained_vs_trained.gif" alt="뒤집힌 채 떨어뜨린 로버 9 대를 위에서 본 화면 두 개. 왼쪽은 학습 전이라 대부분 누운 채 팔만 움직이고, 오른쪽은 학습 후라 9 대가 모두 일어선다" width="960"><br>
  <sub>뒤집힌 자세로 떨어뜨린 로버 9 대. 양쪽의 출발 자세는 같다. 왼쪽은 가중치를 막 초기화한 신경망이고, 떨어질 때부터 서 있던 2 대만 서 있다. 오른쪽은 200만 샘플을 학습한 정책이고 1.6\~4.5 초 사이에 9 대가 모두 일어섰다. 실제 속도다.</sub>
</p>

<p align="center">
  <img src="docs/assets/rl_results.png" alt="왼쪽 그래프: 넘어짐 복구 정책의 성공률이 학습 200만 샘플 동안 10 % 대에서 99 % 로 오르는 곡선. 무작위 동작의 23 % 가 점선으로 표시되어 있다. 오른쪽 그래프: 분당 도달한 목표 수. 명령 그대로 0.89, 고정 제한 1.58, 손으로 조정한 제한 1.99, 학습한 조절기 2.20" width="900"><br>
  <sub>왼쪽은 넘어짐 복구의 학습 기록, 오른쪽은 구동 제어기 네 가지를 같은 출발점과 같은 목표 목록으로 비교한 결과다.</sub>
</p>

| | 구동 조절기 | 넘어짐 복구 | 비탈 균형 |
|---|---|---|---|
| 과제 | 지형을 모르는 상위 명령을 차체 상태에 맞게 깎아, 넘어지지 않고 빨리 가기 | 뒤집힌 로버가 팔 6 축으로 땅을 밀어 일어서기 | 가파른 비탈에서 후진과 팔 균형추로 버티기 |
| 학습량 | 150만 샘플, 55 분 | 200만 샘플, 약 100 분 | 150만 샘플 |
| 평가 | 목표 도달 2.20 개/분, 전복 0 (기본 고정 제한 1.58, 손으로 조정한 제한 1.99) | 넘어진 채 출발한 191 회 중 98 % 가 일어섬, 중앙값 3.7 초 (무작위 동작은 23 %) | 전복 0, 목표 도달 0.20 개/분 (조절기 0.73) |
| 처음 보는 조건 | 다른 지형 2.16, 마찰 ×0.6 에서 1.09 | 바퀴 충돌 형상을 바꾼 뒤 재학습 없이 96 % | 재지 않음 |
| 채택 | 선택 기능, 기본 꺼짐 | 표준 시험에서 사용 | 채택 안 함 |

채택 여부는 임무 스택에 넣어 본 결과까지 보고 정했다. 구동 조절기는 평가에서 가장 빨랐지만, 기준선을 손으로 가장 빠르게 맞춘 고정 제한으로 잡으면 이득이 10 % 였다. 임무 스택에 넣자 빨라진 만큼 지도 오류의 결과도 커져서 한 지형에서 건물을 들이받았다. 그래서 기본값은 고정 제한이다. 비탈 균형 정책의 전복 0 은 거의 움직이지 않아서 나온 값이었다. 어떤 정책도 25° 비탈을 못 오르던 것은 바퀴 충돌 형상 탓이었고, 학습을 더 하는 대신 모델을 고쳐서 풀었다([8장](#8-문제-해결-사례)의 첫 행).

넘어짐 복구의 팔 구동력 상한(150/150/100/40/40/40 N·m)은 가정값이고 실제 팔 사양은 확인하지 못했다. 학습은 평지와 완만한 곳에서 넘어진 경우만 했다.

PPO 설정, 관측과 행동, 보상, 지형별 평가 표, 재학습 명령은 [강화학습 실험](docs/engineering/reinforcement-learning.md)에 있다.

## 7. 주요 설계 결정

| 결정 | 버린 대안 | 근거와 대가 |
|---|---|---|
| 광물은 **마찰로** 든다 | 부착 joint (원본) | 집게가 실제로 쥘 수 있는지를 물리가 판정한다. 집는 시간은 한 번 잰 값으로 약 15 초에서 22 초로 늘었다 |
| 지도는 **주행 중에** 만든다 | 지형과 함께 만든 정답 지도 | 센서로 본 것만으로 임무를 한다. 깊이 카메라에 보이지 않는 턱에서는 전복이 남았다 |
| 수정마다 **끌 수 있는 스위치**를 단다 | 원본 코드를 그대로 교체 | 원본 동작을 같은 조건에서 다시 돌릴 수 있다(2장의 파지 비교가 그렇게 찍은 것이다). 회귀가 생기면 범위를 좁힐 수 있다 |
| 로버 모델 파일은 고치지 않고 **실행 시점에 덮어쓴다** | USD 파일 직접 수정 | 바퀴 형상과 속도 상한 같은 수정을 옵션으로 켜고 끌 수 있다 |
| 구동 제한의 기본값은 **고정 제한** | 학습한 조절기 | 조절기는 평가에서 더 빨랐지만 임무 스택 검증이 끝나지 않았다 |
| 정책 추론은 **numpy** 로 한다 | ROS 노드에서 PyTorch 사용 | 가중치를 `.npz` 로 내보내 행렬 곱 세 번으로 추론한다. 실행할 때 PyTorch 가 필요 없다 |
| 검증은 **시나리오 단위 시스템 시험**에 둔다 | 단위 시험 중심 | 결함 대부분이 시뮬레이터 · 센서 · 계획 · 제어가 맞물리는 지점에서 나왔다. 자동화된 단위 시험과 CI 는 없다 |

## 8. 문제 해결 사례

모든 수정은 증상을 수치로 정의하고, 고치기 전에 재고, 원인을 재현으로 확정한 뒤에 했다. 효과가 없던 시도는 되돌리고 그 사실을 문서에 남겼다. 이 순서와 시험 방법은 [개발 방식과 검증 체계](docs/engineering/process-and-verification.md)에 있다.

| 증상 | 근본 원인 | 조치와 결과 | 문서 |
|---|---|---|---|
| 오르막 **20° 근처에서 정지** (마찰로 계산한 한계는 27.5°) | 바퀴 충돌 형상이 다각형이라 꼭짓점이 땅을 치며 떠올랐다. 헛도는 동안 물리 step 의 82 % 에서 바퀴가 땅에 닿아 있지 않았다 | 축에 중심을 맞춘 캡슐로 교체. 접지력이 설정값의 60\~65 % 에서 설정값 그대로가 됐다 | [physics](docs/engineering/physics-and-traction.md) |
| 로버 3 대의 실행 속도가 **실시간의 0.24 배** | 구독자 없는 카메라 렌더, 같은 영상 재추론, 지도 통째 전송. 그 뒤에는 20 W 로 내려간 CPU 전력 상한과 주 스레드에 몰린 일 | 낭비를 없애 0.63 배. 고화질 구성은 같은 전력에서 0.48 → 0.72 배 | [performance](docs/engineering/performance.md) |
| 광물을 다 모으고 기지 16 m 앞에서 **"길 없음"으로 종료** | 복귀 목표가 한 점이라, 막히면 옮겨 간 가장 가까운 빈 칸이 사방이 막힌 틈이었다 | 목표를 도착 원 안의 닿을 수 있는 칸으로 변경. 기록한 지도 692 장을 다시 돌려 실패 24 → 0 | [postmortem](docs/engineering/postmortem-return-to-base.md) |
| 일어난 로버가 제자리에서 **같은 광물을 0.1 초마다 다시 고름** | 위험 칸에 둘러싸여 경로가 없는데, 광물 기억이 다음 tick 에 같은 목표를 골랐다 | 경로 없는 광물을 15\~120 초 동안 제외. 100 초 재현에서 목표 선택 1000 번 → 3 번 | [postmortem](docs/engineering/postmortem-enclosed-rover.md) |
| 접근 20 번 중 **9 번을 도중에 놓침** | 광물이 8 초 안 보이면 목표를 버려서, 장애물을 돌아가는 동안 접근이 끊겼다 | 본 광물을 기억하도록 변경. 놓침 0, 집기 자리 도착 11/11 | [approach](docs/engineering/mineral-approach.md) |
| 광물 위치가 **수평 18.7 cm, 높이 +46 cm** 어긋남 | 좌표 변환이 카메라 장착 위치, roll/pitch, 영상이 찍힌 시각의 자세를 제대로 반영하지 않았다 | 변환을 고쳐 수평 3.7 cm, 높이 −3.6 cm | [perception](docs/engineering/perception.md) |
| 스택 시작 직후 연 **HUD 의 카메라가 검게 남음** | 영상 중계가 첫 장이 오기 전에 빈 응답을 보내서 브라우저가 다시 연결하지 않았다 | 첫 장을 받은 뒤에 응답을 시작하고, 없으면 503 을 준다 | [web HUD](docs/engineering/web-hud.md) |

처음 세운 가설이 틀린 경우가 여러 번 있었다. 속도 문제는 GPU 를 먼저 의심했는데 프로파일러와 전력 기록이 가리킨 것은 CPU 였다. 기지 복귀 실패는 다른 로버가 길을 막은 것으로 보였지만 기록을 다시 돌려 보니 목표 선택 방식에서 나왔다.

## 9. 검증 결과

| 항목 | 결과 | 근거 |
|---|---|---|
| 표준 회귀 시험 (terrain_00015, 로버 3 대, 로버당 광물 6 개) | 광물 **18 개** 수집, 중복 0 | [multi-rover](docs/engineering/multi-rover.md) |
| 광물 위치 추정 (2.5 m 이내) | 수평 오차 중앙값 **3.7 cm**, 90 % 가 4.7 cm 안 | [perception](docs/engineering/perception.md) |
| 광물 접근 (같은 조건 10 분) | 놓침 0, 집기 자리 도착 11/11 | [approach](docs/engineering/mineral-approach.md) |
| 넘어짐 복구 평가 (200 회) | 넘어진 채 출발한 191 회 중 **98 %**, 중앙값 3.7 초 | [RL](docs/engineering/reinforcement-learning.md) |
| 임무 중 넘어짐 복구 | 강제 전복 4 회와 실제 전복 2 회는 모두 일어나 임무를 이어 갔다. 2026-12-01 에 다시 한 강제 전복 4 회는 2 회만 3.5 초 · 4.5 초에 일어났고, 나머지 2 회(33° 비탈)는 한 번은 팔을 접은 뒤에야 섰고 한 번은 세 번 일어섰다가 다시 넘어져 포기했다 | [RL](docs/engineering/reinforcement-learning.md) |
| 전복 (평가 환경, 로버 16 대 × 15 분) | 8 회 → 2\~3 회 | [tilt guard](docs/engineering/tilt-guard.md) |
| 기지 복귀 (기록 재생, 지도 692 장) | 실패 24 → 0 | [postmortem](docs/engineering/postmortem-return-to-base.md) |
| 실행 속도 (로버 3 대) | 0.24 → 0.63 배, 고화질 구성 0.48 → 0.72 배 | [performance](docs/engineering/performance.md) |
| 자동화된 단위 시험 · CI | 없음 | [13장](#13-한계와-다음-단계) |

여러 평가가 조건당 1 회 실행이다. 문서에는 우연 범위 안의 차이를 결론으로 쓰지 않았다.

## 10. 빠른 시작

요구 사항은 Ubuntu 24.04, ROS 2 Jazzy, Isaac Sim 5.1(PyPI), NVIDIA RTX GPU 다. 설치와 빌드는 [시작하기](docs/engineering/getting-started.md)에 있다.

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

기본 구성은 로버 2 대가 광물을 2 개씩 모아 기지로 돌아오는 임무다. 로버 3 대 구성(표준 시험)과 옵션은 [시작하기](docs/engineering/getting-started.md)에 있다. 이 README 의 영상을 다시 찍는 도구는 [tools/README.md](tools/README.md)에 있다.

## 11. 리포지토리 구조

```
a2_isaac/
├── isaac_sim/            시뮬레이터 실행, 물리 모델, 센서, 강화학습 환경(rl/)
├── isaac_perception/     광물 검출과 world 좌표 추정
├── isaac_drive/          위험 지도 · 높이 지도, 탐색 경로, A*, 학습 정책 실행 노드
├── isaac_supervisor/     임무 상태 기계, 로버 간 협조, 안전 동작, Web HUD
├── isaac_manipulation/   팔 기구학, 손목 카메라 보정, 집기 동작
├── isaac_bringup/        launch 구성
├── isaac_interfaces/     msg · action 정의
├── tools/                Isaac Sim 실행 wrapper, 녹화 도구
└── docs/
    ├── engineering/      주제별 기술 문서
    └── assets/           이 README 의 영상과 그래프
```

원본 프로젝트의 코드와 문서 가운데 이 프로젝트에 쓰이지 않는 것은 저장소에서 지웠다([목록](docs/engineering/repository-layout.md#원본에서-가져오지-않은-것)).

## 12. 문서 지도

상세 내용은 [`docs/engineering/`](docs/engineering/README.md) 에 주제별로 나누어 두었다.

| 분류 | 문서 |
|---|---|
| 시작 | [시작하기](docs/engineering/getting-started.md) · [저장소 구조](docs/engineering/repository-layout.md) · [원본 대비 변경 사항](docs/engineering/changes-from-original.md) · [개발 방식과 검증 체계](docs/engineering/process-and-verification.md) |
| 시뮬레이션 충실도 | [물리 모델과 접지력](docs/engineering/physics-and-traction.md) · [광물 파지](docs/engineering/grasping.md) |
| 자율 기능 | [광물 위치 추정](docs/engineering/perception.md) · [지도 작성과 주행](docs/engineering/mapping-and-navigation.md) · [광물 접근](docs/engineering/mineral-approach.md) · [기울기 반사](docs/engineering/tilt-guard.md) · [로버 3 대 운용](docs/engineering/multi-rover.md) · [강화학습 실험](docs/engineering/reinforcement-learning.md) |
| 운영 | [Web HUD](docs/engineering/web-hud.md) · [시뮬레이션 성능](docs/engineering/performance.md) · [도구](tools/README.md) |
| 사후 분석 | [둘러싸인 로버](docs/engineering/postmortem-enclosed-rover.md) · [기지 복귀 실패](docs/engineering/postmortem-return-to-base.md) |

## 13. 한계와 다음 단계

| 구분 | 내용 |
|---|---|
| 위치 추정 | 시뮬레이터의 정답 odom 을 쓴다. 원본의 EKF · 지형 대조 위치 추정 패키지는 임무 스택에 연결하지 않았고 저장소에서 뺐다. 남은 임시방편 가운데 가장 크다 |
| 검증 범위 | 시뮬레이션에서만, 노트북 한 대에서 검증했다. 여러 평가가 조건당 1 회 실행이다 |
| 시험 자동화 | 자동화된 단위 시험과 CI 가 없다. 개발 중에 쓴 측정 · 주입 스크립트는 워크스페이스에만 있고 저장소에는 아직 없다 |
| 보이지 않는 턱 | 위에서 다가가면 깊이 카메라에 턱 아래가 보이지 않는다. 구조물 둘레의 파인 자리에서 전복이 남아 있다(넘어지면 팔로 일어선다) |
| 넘어짐 복구 | 평지와 완만한 곳에서 넘어진 경우만 학습했다. 33° 비탈에서는 느리거나 실패한 실행이 있었고 원인은 아직 가르지 못했다 |
| 기지 복귀 | 지도를 거의 모르는 상태에서는 막힌 쪽을 가 본 뒤에야 돌아가므로 오래 걸릴 수 있다 |
| 구동 조절기 | 가파른 지형의 전복을 줄이지 못했고 임무 스택 검증이 끝나지 않아 기본값은 꺼짐이다. 가파른 지형까지 겪은 정책은 아직 없다 |
