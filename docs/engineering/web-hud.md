# Web HUD — 원격 관제

[← 프로젝트 README](../../README.md) · [엔지니어링 문서 목록](README.md)

> 브라우저 관제 화면의 구성, 운영자 명령(E-STOP·수동 주행·기지 복귀 등), 원격 접속과 접근 제어, 기록 방식입니다.

## Web HUD — 주소로 열기 · 버튼 · 기록 (2026-11-24, `mission_web_node.py`, `isaac_supervisor/web/`, `mission_manager_node.py`)

`mvp_multi.launch.py` 로 띄웠을 때의 HUD 입니다. `mvp.launch.py`(단일 로버, namespace 없음)도 같은 HUD 노드를 쓰지만, 버튼·접속 키용 launch 인자와 토픽 연결은 `mvp_multi.launch.py` 에만 넣었고 시험도 그쪽으로만 했습니다.

**화면 구성**

| 줄 | 왼쪽 → 오른쪽 |
|---|---|
| 1 행 (화면 높이의 44 %) | ROVER CHASE · BODY — YOLO · ARM CAM |
| 2 행 | COVERAGE MAP · 상태 수치 (PHASE, BATTERY, COLLECTED, POS, YAW, SPEED, TILT, CMD, TASK, ERR) · EVENT LOG · 초상화 + 자세계 · ACTIONS |

- **EVENT LOG** 는 최신이 위입니다. 줄이 칸보다 많아지면 세로, 문장이 칸보다 길면 가로 스크롤 막대가 생깁니다 (문장은 자르지 않습니다). 예전 줄을 보려고 내려가 있는 동안에는 새 줄이 와도 보던 자리가 밀리지 않습니다. 제목 줄 오른쪽 **COPY** 를 누르면 지금까지의 기록(최대 400 줄)이 시간순 텍스트로 복사됩니다.
- **초상화** 는 `isaac_sim/scripts/render_portrait.py` 가 시뮬레이터에서 찍은 지금 로버입니다 (아래). 그 위에 선택한 로버 이름과 상태가 겹쳐 나오고, 테두리 색이 상태를 따릅니다 (수동 = 노랑, 복구 = 빨강, E-STOP = 빨강 깜빡임). 아래 **자세계** 는 odom 의 자세에서 구한 roll·pitch·기울기이고, 기울기는 25° 부터 노랑, 40° 부터 빨강입니다 (60° 를 넘으면 넘어진 것).

**다른 기기에서 열기 (localhost 가 아닌 주소)**

HUD 는 포트 하나(기본 8088)만 씁니다. 카메라 영상도 HUD 서버가 중계하므로 (`/stream?topic=…`) 그 포트만 닿으면 전부 보입니다. 영상을 만드는 `hud_video_node` 는 이 PC 안(127.0.0.1:8090)에서만 듣습니다 ([아래](#카메라-영상--멈춤-고침과-720p-추적-카메라-2026-12-01-video_hubpy)).

```bash
ros2 launch isaac_bringup mvp_multi.launch.py rovers:=rover_1 ... \
     hud_public:=true        # 인터넷 주소를 만든다 — Tailscale 고정 주소 또는 Cloudflare 임시 주소 (기본: false)
     hud_key:=<접속 키>      # 주면 키 없이는 아무것도 안 열림 (기본: 없음. hud_public 이면 자동으로 만듦)
     hud_actions:=false      # 주면 버튼이 꺼진 보기 전용 (기본: true)
     web_port:=8088
```

주소는 HUD 시작 로그(`HUD 주소 — …`)와 화면 왼쪽 위 알약 두 개에 나옵니다. 알약을 누르면 접속 키가 붙은 주소가 복사되니 그대로 다른 기기에 넘기면 됩니다.

| 어디서 | 주소 | 필요한 것 |
|---|---|---|
| 이 PC | `http://localhost:8088` | 없음 (접속 키가 걸려 있어도 이 PC 에서는 키 없이 열림) |
| 같은 공유기 안의 기기 | `http://<이 PC 의 IP>:8088` | 방화벽(ufw)이 켜져 있으면 그 포트를 열어야 함 — 기본값이 "들어오는 연결 차단" 이라 안 열면 접속이 그냥 멈춥니다. `sudo ufw allow from 192.168.0.0/24 to any port 8088 proto tcp` (대역은 자기 공유기에 맞게) |
| 인터넷 어디서나 (고정 주소) | `https://<PC 이름>.<tailnet 이름>.ts.net` | `hud_public:=true` + Tailscale 로그인 (아래) |
| 인터넷 어디서나 (임시 주소) | `https://<임시 이름>.trycloudflare.com` | `hud_public:=true` + `cloudflared` 실행 파일 (아래). Tailscale 을 쓸 수 없을 때 |

- **고정 주소 (Tailscale Funnel, 2026-11-28)**: 임시 주소는 Cloudflare 가 이름을 무작위로 정해서 재부팅하거나 터널을 닫으면 바뀝니다. Tailscale 에 로그인돼 있으면 HUD 는 그쪽을 먼저 씁니다 — 주소가 `https://<PC 이름>.<tailnet 이름>.ts.net` 으로 정해져 있어 재부팅해도 같습니다 (`tailscale funnel --bg 8088`. 설정은 tailscaled 가 기억). 이때 떠 있던 임시 터널은 닫습니다 (공개 주소는 하나만).
  준비 (한 번): ① `tailscale` 설치 (공식 apt 저장소) → ② `tailscale up` 이 알려 주는 주소에서 로그인 → ③ `tailscale funnel 8088` 이 알려 주는 주소에서 Funnel 허용. ②③ 은 계정 주인이 브라우저에서 직접 합니다.
  접속 키는 임시 주소와 똑같이 걸립니다: 키 없이 열면 403, `…/?key=<키>` 로 한 번 열면 그 브라우저는 7 일간 통과 (키는 `~/.ros/hud_key`). 인터넷 경로로 확인: 키 없음 403 · 틀린 키 403 · 맞는 키 → 화면.
  주의: 주소의 이름(`<PC 이름>.<tailnet 이름>.ts.net`)은 인증서 발급 기록에 공개됩니다. 영상·상태는 Tailscale 의 서버를 거쳐 나갑니다. 지금 주소와 닫기는 `tools/hud_tunnel.sh` / `tools/hud_tunnel.sh stop`.
- **인터넷 주소** 는 HUD 노드가 `cloudflared` 터널을 직접 열어서 만듭니다 (`mission_web_node.PublicTunnel`). 밖에서 들어오는 연결을 여는 것이 아니라 이 PC 가 Cloudflare 로 나가는 연결을 만드는 방식이라 공유기·방화벽 설정이 필요 없습니다. **영상과 상태가 Cloudflare 의 서버를 거쳐 나간다**는 점은 알고 쓰십시오.
  계정 없이 쓰는 임시 주소는 `cloudflared` 프로세스가 새로 뜰 때마다 바뀝니다. 스택을 다시 띄울 때마다 주소가 바뀌면 이미 넘겨준 주소가 죽으므로 (`Error 1033 Cloudflare Tunnel error`), **터널 프로세스는 스택과 따로 살려 둡니다**: 스택을 내려도 터널은 남고 (그동안 주소는 502), 다시 띄우면 HUD 가 떠 있던 터널을 그대로 씁니다. 접속 키도 `~/.ros/hud_key` 에 두고 계속 씁니다. 그래서 **주소와 키가 바뀌는 때는 PC 를 재부팅했거나 `tools/hud_tunnel.sh stop` 으로 닫았을 때뿐**입니다. 지금 주소는 `tools/hud_tunnel.sh` 로 봅니다.
  `cloudflared` 설치: [공식 릴리스](https://github.com/cloudflare/cloudflared/releases)의 `cloudflared-linux-amd64` (약 40 MB) 를 `~/.local/bin/cloudflared` 로 두고 `chmod +x` (root 불필요). 없으면 HUD 는 그대로 뜨고 로그에 안내만 남깁니다.
- **접속 키**: 키가 걸려 있으면 `…/?key=<키>` 로 한 번 들어온 브라우저만 쿠키로 통과하고, 나머지는 화면·영상·상태·버튼 전부 403 입니다. 인터넷 주소는 누구나 접속을 시도할 수 있으므로 키 없이는 내보내지 않습니다 — `hud_public:=true` 인데 `hud_key` 를 안 줬으면 HUD 가 키를 만들어 (`~/.ros/hud_key`, 지우면 새로 만듦) 로그와 알약 주소에 붙입니다. 키 없이 띄운 HUD(`hud_public`·`hud_key` 둘 다 없음)는 터널로 들어온 요청을 전부 거절하므로, 터널이 남아 있는 채로 평소처럼 띄워도 밖에서는 열리지 않습니다. 터널을 거쳐 온 요청은 127.0.0.1 에서 오지만 전달 헤더(`X-Forwarded-For`, `Cf-*`)와 Host 로 구분해서 키를 요구합니다. 버튼이 로버를 움직이므로, 보기만 시킬 거면 `hud_actions:=false` 를 같이 주십시오.
- 화면의 Socket.IO 스크립트는 CDN(`cdn.socket.io`)에서 받습니다. HUD 를 여는 기기가 인터넷에 닿지 않으면 화면은 뜨지만 상태가 갱신되지 않습니다.

확인한 것 (2026-11-24, terrain_00026 로버 1 대, `hud_public:=true`):

| | 결과 |
|---|---|
| 인터넷 주소로 브라우저에서 열기 | 0.5 초에 화면, 카메라 셋 모두 재생 (chase 0.8 MB/s · body 0.1 MB/s · arm 0.2 MB/s), 상태·지도·EVENT LOG 갱신, 40 초 동안 끊김 없음 |
| 인터넷 주소에서 버튼 | REPLAN, E-STOP → PHASE·TASK 가 `E-STOP` → RESUME 후 임무 계속 |
| 키 없이 / 틀린 키로 (인터넷 주소, 같은 네트워크 주소) | 403 |
| 터널을 거쳐 `Host: localhost` 로 속여서 | 403 |
| 이 PC 에서 `localhost` 로 | 키 없이 열림 |
| 스택을 내렸다가 다시 띄움 | 같은 주소·같은 키로 다시 열림 (내려가 있는 동안은 502) |

같은 공유기 안의 다른 기기에서 실제로 여는 것은 방화벽 규칙을 넣은 것까지만 했고, 다른 기기로 접속해 보지는 않았습니다. 참고로 ssh 만으로 되는 `localhost.run` 익명 터널도 시험했는데 속도가 20 → 2 kB/s 로 묶이고 (화면이 뜨는 데 8 초, 영상은 사실상 정지) 주소가 40 초 만에 바뀌어 쓰지 않습니다.

**ACTIONS** — 위쪽 탭에서 고른 로버에게 보냅니다 (E-STOP 만 전부에게).

| 버튼 | 하는 일 | 로버에게 가는 것 |
|---|---|---|
| AUTO ⇄ MANUAL | 자율 ↔ 수동. 수동이면 W/A/S/D 또는 방향키로 주행 (10 Hz, 키를 떼면 정지) | `<ns>/mission/mode`, 주행은 `<ns>/teleop/cmd_vel` |
| E-STOP ⇄ RESUME | **모든 로버 정지.** 주행 명령 0, 하던 팔 동작은 그 자리에서 멈춤. PHASE 가 `E-STOP`, TASK 가 `E-STOP`(팔을 세웠으면 `E-STOP · 팔 정지`)으로 바뀌고 해제할 때까지 그대로. RESUME: 팔을 HOME 으로 되돌린 뒤 (그동안 차체는 정지) 기지 복귀 중이었으면 복귀를, 아니면 탐색부터 다시 | `<ns>/mission/command` `ESTOP` / `RESUME` |
| RTB | 지금 기지로 복귀. 복귀 중에 누르면 취소 (목표 달성·배터리 때문에 하는 복귀는 취소 안 됨) | `RTB` / `RTB_CANCEL` |
| RESET (두 번 눌러야 실행) | 채집 수를 0 으로. 임무가 끝났으면 다시 시작 | `RESET` |
| REPLAN | 지금 경로를 버리고 다시 계획 | `REPLAN` |
| YOLO ON/OFF | 카메라 영상을 인식 표시가 있는 것 ↔ 원본으로 (이 브라우저만) | — |
| SKIP | 접근 중인 목표를 한동안 건너뜀 | `SKIP` |
| MAP CLR (두 번 눌러야 실행) | 주행 중 만든 위험 지도를 비움 | `<ns>/hazard_map/reset` |
| SPD | 수동 주행 속도 0.3 → 0.6 → 0.9 m/s | — |

로버가 거절한 명령은 이유가 EVENT LOG 에 나옵니다 (예: 채취 동작 중의 RTB, E-STOP 중의 RTB).

**기록** — 버튼을 누르면 세 군데에 남습니다 (브라우저에서만 바뀌는 YOLO·SPD 도 포함).

| 어디 | 형식 |
|---|---|
| HUD 의 EVENT LOG | `20:03:25 rover_1 ESTOP → ESTOP` (노란 줄 = 누른 것, 그 아래 로버의 응답) |
| ROS 로그 (`mission_web_node`) | `[HUD] action=estop rover=rover_1 → ESTOP (from 172.30.1.20)` |
| `~/.ros/log/hud_actions.jsonl` (`ROS_LOG_DIR` 가 있으면 그 아래. `action_log_path` 로 변경) | `{"time": "2026-11-24T19:47:57", "rover": "rover_1", "action": "estop", "sent": "ESTOP", "from": "127.0.0.1"}` |

로버 쪽에서는 `mission_manager` 가 받은 명령과 결과를 자기 로그(`operator command ESTOP: …`)에 남기고 `<ns>/mission/event` (std_msgs/String) 로 알립니다. phase 전환도 같은 토픽으로 나가서 EVENT LOG 에 같이 보입니다.

확인한 것 (terrain_00026, 로버 1 대): 채취 동작 중 E-STOP → 팔이 그 자리에서 멈춤 → RESUME → 5 초에 HOME 복귀 → 다음 광물로 접근해 임무 계속. 수동 주행 명령(0.6 m/s, 0.7 rad/s)이 바퀴까지 전달. 접속 키가 있을 때 키 없는 요청은 화면·정적 파일·영상·상태·Socket.IO 모두 거절.

## 녹화 (2026-12-01, `tools/record_hud.py`, `tools/record_rovers.py`, HUD 의 REC 버튼)

| 무엇을 | 어떻게 | 확인한 것 |
|---|---|---|
| HUD 화면 (로버 하나 선택) | `tools/record_hud.py` — 이 PC 에서 화면 없는 Chrome 으로 HUD 를 열어 녹화 | `logs/hudrec2`: rover_1, 1920×1080, 6 분 32 초 (244 MB), 시작부터 `MISSION_COMPLETE` 까지 |
| 로버마다 추적 카메라 | `tools/record_rovers.py` — 로버 하나에 mp4 하나 | `logs/rec1`: 421 · 281 · 273 초 |
| 다른 컴퓨터의 브라우저에서 HUD 화면 | 왼쪽 위 **● REC** → "이 탭 공유". 녹화를 시작할 때 고른 로버가 `MISSION_COMPLETE` 가 되고 3 초 뒤 멈추고 `<로버>_HUD_<시각>.mp4` 로 내려받습니다. 주소에 `?rover=rover_2` 를 붙이면 그 로버를 고른 채 열립니다 | 녹화·저장 경로만 확인 (대체 영상 소스로 10 초, h264 mp4). 실제 탭 공유로 끝까지 녹화해 보지는 않았습니다 |

두 도구는 시뮬레이션 시각을 시간축으로 써서, 시뮬레이터가 실시간보다 느려도 영상은 실제 속도로 재생됩니다. 녹화하는 동안은 보는 카메라를 그리므로 시뮬레이터가 녹화하지 않을 때보다 느립니다.

## 카메라 영상 — 멈춤 고침과 720p 추적 카메라 (2026-12-01, `video_hub.py`)

**증상** — HUD 의 카메라 세 칸이 모두 비었습니다. 로버 카메라 토픽은 9\~11 Hz 로 정상 발행 중이었습니다.

**원인** — 영상을 JPEG 로 만들던 `web_video_server`(3.1.0)가 시작 8 초 뒤 스레드 하나가 CPU 100 % 로 도는 채 멈춰, 그 뒤로 어떤 요청에도 응답하지 않았습니다 (연결 170 개가 쌓임). 따로 띄운 같은 프로그램에 같은 카메라 하나로 짧은 연결을 빠르게 열고 닫자 다시 멈췄습니다 (CPU 92 %, 응답 없음) — HUD 를 열거나 로버를 바꿀 때 생기는 요청 모양입니다. 같은 날 ROS 패키지 504 개가 업데이트되었지만 `web_video_server` 자체는 그대로여서, 업데이트가 계기인지는 확인하지 못했습니다.

**고친 것**

| 무엇 | 어떻게 |
|---|---|
| 영상 서버를 직접 만듦 (`isaac_supervisor/video_hub.py`, 실행 파일 `hud_video_node`) | 영상마다 구독 하나 · 장마다 JPEG 인코딩 한 번 (보는 브라우저 수와 무관). 보는 브라우저가 있을 때만 구독하고, 마지막 브라우저가 떠나고 2 초 뒤 구독을 풉니다 — 시뮬레이터의 camera gate 는 구독이 없는 카메라를 그리지 않으므로 이것이 "그려라" 신호입니다. 새 장이 없으면 1 초마다 마지막 장을 다시 보내 떠난 브라우저를 알아챕니다 |
| 따로 프로세스로 | 처음에는 HUD 서버 안에 넣었는데, 영상 수신과 상태 전송이 파이썬 GIL 을 두고 다퉈 시뮬레이터가 13 Hz 로 내는 추적 카메라가 브라우저에 3.8\~5.4 장/초만 닿았습니다. 따로 띄우고 HUD 서버가 중계합니다 (예전 구조와 같음) |
| JPEG 품질 70 → 80 | `WEB_JPEG_QUALITY` 로 바꿀 수 있습니다 |
| 추적 카메라 960×540 → **1280×720** | `run_vehicle_v3.py --chase-res`. HUD 에서만 보는 카메라라 임무(YOLO·팔)에는 영향이 없습니다. 몸체·손목 카메라(640×480)는 인식에 쓰므로 그대로 둡니다 |

**측정** — 표준 3 대 시험, 시청자 흉내(`tools_dev/hud_viewer.py`, rover_1 의 카메라 셋 + 상태)를 붙이고 240 초. 두 실행 모두 다른 브라우저 접속은 없었습니다.

| 추적 카메라 | 브라우저에 닿은 장수 (추적 · 몸체 YOLO · 손목) | 시뮬레이터 발행 | 추적 카메라 전송량 | RTF | GPU | 영상 서버 CPU |
|---|---|---|---|---|---|---|
| 960×540 (`logs/res960`) | 15.7 · 9.1 · 9.0 장/초 | 18.7 Hz | 1.06 MB/s | 0.66 | 96 % | 코어 0.17 개 |
| **1280×720** (`logs/res720`) | **14.9** · 9.0 · 9.2 장/초 | 20.4 Hz | 1.60 MB/s | 0.66 | 94 % | 코어 0.23 개 |

- 해상도를 올려도 장수와 시뮬레이션 속도는 그대로였습니다. 인코딩은 장당 2.2 → 3.8 ms 로 늘었습니다.
- 바꾸기 전(`web_video_server`)에는 추적 카메라가 8.2 Hz 로 측정되었습니다 (`logs/run1201`, 파이썬 구독기로 잰 값이라 같은 잣대는 아닙니다). 몸체·손목 칸이 9 장/초인 것은 YOLO 가 표시를 그려 내는 속도입니다.
- 영상 서버와 HUD 서버를 합친 CPU 는 코어 0.31 개로, 예전(`web_video_server` 0.28 + HUD 0.12, `logs/hudA`)보다 적습니다. 인터넷 주소(Tailscale) 자체는 코어 0.02 개였습니다 — 로컬 전용으로 바꿔도 CPU 이득은 거의 없습니다.
- 멈춤 재현 요청(같은 카메라에 짧은 연결 30 번, 없는 토픽 섞어 90 번)을 새 서버에 보낸 뒤에도 13.5 장/초로 계속 나왔습니다.

- 바꾼 뒤 표준 3 대 시험(`logs/vid3`, 추적 카메라 1280×720): 광물 18 개 (서로 다른 18, 중복 0), Traceback 0. 집기 실패 1 건은 운반 중 떨어뜨림으로 영상과 무관합니다.

**시도했다가 버린 것** — 추적 카메라를 렌더 두 번에 한 번만 그리게(렌더 대상을 렌더마다 껐다 켬) 했더니, 다시 켤 때 장이 바로 나오지 않아 0.5 장/초로 떨어졌습니다. HUD 가 끊겨 보여 되돌렸습니다.

**한계** — 각 구성 1 회 측정입니다. 인터넷 주소로 볼 때는 시청자 한 명에 영상 약 2 MB/s + 상태 약 0.2 MB/s 가 나갑니다 (상태 전송량은 줄이지 않았습니다).

## HUD 초상화 다시 찍기 (`isaac_sim/scripts/render_portrait.py`)

```bash
tools/isaac-pypi isaac_sim/scripts/render_portrait.py     # → isaac_supervisor/web/static/img/rover_portrait.png
```

시뮬레이터가 쓰는 것과 같은 조립을 거친 로버를 찍습니다: `vehicle_v3.usd` + 넓은 집게 + 캡슐 바퀴를 화성 중력에서 지면에 내려앉히고, 팔을 `--pose` 자세로 든 모습. 손으로 그리거나 합성한 그림이 아니므로 로버 모델이나 집게가 바뀌면 다시 돌리면 됩니다. 자리는 평평하고 바위·구조물에서 5 m 넘게 떨어진 곳을 고릅니다 (`--at X,Y` 로 지정 가능). 카메라 위치·보는 점·초점거리·크기는 옵션으로 바꿉니다 (파일 머리말).
