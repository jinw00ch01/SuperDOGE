# 기술 설명 그림의 원본

`docs/assets/tech/` 의 그림 가운데 직접 그린 것을 다시 만드는 파일이다.

| 그림 | 원본 | 만드는 방법 |
|---|---|---|
| `usd-pipeline.png`, `perception-pipeline.png` | `*.mmd` (mermaid) | `npm i mermaid @fontsource/noto-sans-kr playwright` 뒤, `.mmd` 를 `src/` 폴더에 두고 `node render.js usd-pipeline perception-pipeline` |
| `action-graph.png` | `action_graph.py` | `python3 action_graph.py` 로 HTML 을 만들고 `node render_html.js action-graph-ko` |
| `terrain-map.png` | `terrain_map.py` | `python3 terrain_map.py isaac_sim/assets/generated_terrains/terrain_00015 terrain-map.png` |
| `rover-original-vs-superdoge.png` | `rover_pair.py` | `python3 rover_pair.py <원본 로버 그림> isaac_supervisor/web/static/img/rover_portrait.png <출력>` |

나머지 그림(`minerals.png`, `yolo-*.png`, `yolo-*.jpg`, 로버 비교 그림의 왼쪽)은 원본 팀 프로젝트의 발표 자료에서 가져왔다.
