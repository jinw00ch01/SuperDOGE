# 광물 위치 추정

[← 프로젝트 README](../../README.md) · [엔지니어링 문서 목록](README.md)

> YOLO 검출 + 깊이 영상으로 광물의 world 좌표를 구하는 단계의 오차 원인(좌표 변환)과 수정 결과입니다.

## 광물 위치 추정 (`isaac_perception/yolo_perception_node.py`)

오차의 원인은 bbox 가 아니라 좌표 변환이었습니다. 고친 것:
카메라 위치(`/ground_truth/odom` 의 기준점은 팔 받침대 `m0609/base_link` — 거기서 카메라는 (0.147, 0, −0.312)),
roll/pitch 반영, 영상이 찍힌 시각의 자세로 변환(odom 보간), bbox 가운데 영역의 깊이 중앙값,
표면→중심 보정, 회전 중 검출 제외, bbox 가 화면 밖으로 잘린 근접 구간에서는 잘리기 전에 본 위치 사용.
