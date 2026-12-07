# 엔지니어링 문서

[← 프로젝트 README](../../README.md)

SuperDOGE 의 설계 근거, 측정 방법, 시험 결과를 주제별로 모은 문서입니다. 각 문서는 "증상 → 측정 → 원인 → 수정 → 검증" 순서로 쓰여 있고, 채택하지 않은 시도와 남은 한계도 함께 적었습니다.

## 시작

| 문서 | 내용 |
|---|---|
| [시작하기](getting-started.md) | 요구 사항, 빌드, 실행 명령, 옵션을 찾을 곳 |
| [저장소 구조](repository-layout.md) | 패키지·스크립트 단위의 전체 트리 |
| [원본 대비 변경 사항](changes-from-original.md) | 원본 프로젝트와의 항목별 비교표 |
| [개발 방식과 검증 체계](process-and-verification.md) | 변경이 거친 순서, 시험 방법 일곱 가지, 사례 세 건 |

## 시뮬레이션 충실도

| 문서 | 내용 |
|---|---|
| [물리 모델과 접지력](physics-and-traction.md) | 화성 중력·마찰, 바퀴 충돌 형상 교정, link 속도 상한 해제 |
| [광물 파지](grasping.md) | 순간이동 부착 → 접촉 조건부 부착 → 마찰 파지 |

## 자율 기능

| 문서 | 내용 |
|---|---|
| [광물 위치 추정](perception.md) | 검출 → world 좌표 변환의 오차 원인과 수정 |
| [지도 작성과 주행](mapping-and-navigation.md) | 주행 중 위험 지도 작성, 지형 스캐너와 높이 지도, 주행 결함 수정 |
| [광물 접근](mineral-approach.md) | 목표 기억, 제동 곡선, 오검출 필터 |
| [기울기 반사](tilt-guard.md) | 전복 유형 분석과 반사 동작 |
| [로버 3 대 운용](multi-rover.md) | 출발 자리 분산, 상호 회피, 광물 공유·목표 조정 |
| [강화학습 실험](reinforcement-learning.md) | 구동 조절기, 넘어짐 복구, 비탈 균형 (채택 안 함) |

## 운영

| 문서 | 내용 |
|---|---|
| [Web HUD](web-hud.md) | 관제 화면, 운영자 명령, 원격 접속과 접근 제어 |
| [시뮬레이션 성능](performance.md) | 로버 3 대 실행 속도: 낭비 제거(0.24 → 0.63 배속), 주 스레드 병목(고화질 구성 0.48 → 0.72 배속) |

## 사후 분석

| 문서 | 결함 |
|---|---|
| [둘러싸인 로버](postmortem-enclosed-rover.md) | 경로가 없을 때 목표 선택이 무한 반복, 탐색 영구 종료 |
| [기지 복귀 실패](postmortem-return-to-base.md) | 길이 있는데 기지 앞에서 임무 종료 |

## 문서에 나오는 경로에 대해

- `logs/…` 는 시험 실행의 기록 디렉터리이고, `tools_dev/…` 는 개발 중에 쓴 측정·주입 스크립트입니다. 둘 다 워크스페이스(`~/dev_ws/rover_ws/`)에 있으며 이 저장소에는 포함되어 있지 않습니다.
- 저장소 안의 측정 도구는 `isaac_sim/rl/probe_traction.py`, `probe_slope.py`, `eval_drive.py`, `isaac_sim/scripts/check_planet_physics.py` 와 시뮬레이터 옵션 `--profile-trace`, `--flip-at` 입니다.
- 원본 프로젝트의 코드와 문서 가운데 이 프로젝트에 쓰이지 않는 것은 지웠습니다. 목록은 [저장소 구조](repository-layout.md#원본에서-가져오지-않은-것)에 있습니다.
