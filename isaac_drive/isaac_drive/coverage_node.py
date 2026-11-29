"""coverage_node — T3 coverage 알고리즘을 ROS2 인터페이스로 감싸는 노드.

navigation/ 의 coverage 알고리즘(SectorPlanner·Navigator·Mission·FogMap)은
그대로 두고(무수정), 입·출력만 팀 인터페이스에 연결한다:

  입력:
    · 장애물 지도 — map_source 파라미터로 고른다
        online (기본): hazard_map_node 가 깊이 카메라로 주행 중에 만드는
                       /hazard_map (nav_msgs/OccupancyGrid). 빈 지도로 시작해서
                       새 장애물이 경로를 막으면 다시 계획한다.
        prebuilt     : I1 terrain 자산의 obstacle_grid.npy (원본 방식, 정답 지도)
      어느 쪽이든 meta.json 에서 운용 구역 크기는 읽는다.
    · I5  /rover/estimated_pose (geometry_msgs/PoseWithCovarianceStamped) — pose
  출력:
    · /cmd_vel               (geometry_msgs/Twist)                  — 실제 바퀴 구동
    · /selected_drive_action (isaac_interfaces/SelectedDriveAction)  — 구동 결정 가시화
    · /mission_state         (isaac_interfaces/MissionState)         — coverage 상태

매 tick: pose 읽기 → fog reveal → mission.update() → 명령/상태 발행.
알고리즘에는 PoseProvider 를 rover 로 주입하므로 navigation/ 코드는 손대지 않는다.
"""
from __future__ import annotations

import os
import sys

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from isaac_interfaces.msg import MissionState, SelectedDriveAction
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)

from isaac_drive.minimap_publisher import MinimapPublisher
from isaac_drive.navigation.coverage_planner import SectorPlanner
from isaac_drive.navigation.mission_fsm import Mission
from isaac_drive.navigation.navigator import Navigator
from isaac_drive.navigation.online_map import (OnlineObstacleLayer,
                                               basecamp_keepout, blank_terrain)
from isaac_drive.navigation.pose_provider import PoseProvider, quat_to_yaw
from isaac_drive.navigation.terrain_loader import load_terrain

def _find_default_terrain() -> str:
    """terrain_00004 자산 폴더를 후보 위치에서 탐색.

    terrain_00004 는 v2 생성기 산출물로 obstacle_grid 가 USD 씬과 정합한다.
    terrain_00001 은 옛 v1 잔재라 obstacle_grid 가 씬과 ~180° 어긋나므로 쓰지 않는다.
    coverage_node 는 소스 트리(헤드리스 스크립트)·colcon 빌드(ros2 run) 양쪽에서
    실행될 수 있고, terrain 자산은 소스 트리에만 있다(install share 에 없음).
    실행 위치별 후보를 순서대로 시도하고, 없으면 "" → 파라미터로 받아야 한다.
    """
    here = os.path.dirname(os.path.abspath(__file__))
    ws_from_build = os.path.dirname(os.path.dirname(os.path.dirname(here)))
    candidates = [
        os.path.dirname(os.path.dirname(here)),                # 소스 실행 → a2_isaac
        os.path.join(ws_from_build, "src", "a2_isaac"),        # build/install 실행
        os.path.expanduser("~/dev_ws/rover_ws/src/a2_isaac"),  # README 표준 위치
    ]
    for root in candidates:
        path = os.path.join(root, "isaac_sim", "assets",
                            "generated_terrains", "terrain_00004")
        if os.path.isdir(path):
            return path
    return ""


_DEFAULT_TERRAIN = _find_default_terrain()


def _find_scripts_dir() -> str:
    """state_writer.py · viewer.py 가 있는 scripts/ 디렉터리 경로.

    coverage_node 는 소스 트리·colcon 설치(ros2 run) 양쪽에서 import 되고,
    scripts/ 는 소스 트리에만 있다(install 에 없음). ros2 run 시 __file__ 은
    build 트리를 가리키므로 realpath 로 심링크를 풀어 소스 경로를 얻은 뒤,
    후보 위치를 순서대로 시도한다. 못 찾으면 "" 반환(미니맵 비활성).
    """
    here = os.path.dirname(os.path.realpath(__file__))   # .../isaac_drive/isaac_drive
    candidates = [
        os.path.join(os.path.dirname(here), "scripts"),
        os.path.expanduser("~/dev_ws/rover_ws/src/a2_isaac/isaac_drive/scripts"),
    ]
    for path in candidates:
        if os.path.isfile(os.path.join(path, "state_writer.py")):
            return path
    return ""


class CoverageNode(Node):
    """coverage 알고리즘을 ROS2 토픽 입·출력으로 구동하는 노드."""

    def __init__(self) -> None:
        super().__init__("coverage_node")

        # ── 파라미터 ──
        self.declare_parameter("terrain_dir", _DEFAULT_TERRAIN)
        self.declare_parameter("map_source", "online")        # online | prebuilt
        self.declare_parameter("hazard_map_topic", "/hazard_map")
        # 목표 방향이 이 각도보다 벗어나 있으면 제자리에서 먼저 돈다. online 에서는
        # 카메라 시야(좌우 30°) 안으로 목표 방향을 넣은 뒤에 전진해야 안 본
        # 곳으로 들어가지 않는다. 0 이하 = map_source 에 맞춘 기본값
        # (online 25°, prebuilt 45°).
        self.declare_parameter("point_turn_deg", 0.0)
        self.declare_parameter("pose_topic", "/rover/estimated_pose")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("tick_hz", 30.0)
        self.declare_parameter("cell_size", 0.1)
        # 팀 표준 0.8 — rover footprint half ~0.62m + safety margin ~0.18m.
        # 1.0 시도 후 0.8 로 원복 — rock 부딪힘은 terrain v4 의 spacing 확보로
        # 해결 (generator v4: min_spacing 3.5m + mineral/basecamp keepout).
        self.declare_parameter("robot_radius", 0.8)
        # 5.0 m — 시연 가시성 위해 default 키움 (2026-05-27). 시연 중 launch
        # 인자 reveal_radius:=N 로 override 가능 (mvp / mvp_multi 둘 다 노출).
        self.declare_parameter("reveal_radius", 5.0)
        self.declare_parameter("grid_n", 3)
        self.declare_parameter("max_lin", 3.0)
        self.declare_parameter("max_ang", 1.5)
        self.declare_parameter("sector_done_ratio", 0.95)
        # 분홍 별(anchor) 도달 인정 거리. navigator.py default(0.3m)는 평지
        # 가정 — 경사 위 anchor 는 0.3m 안 진입 어려워 rover 가 주변 배회.
        # 0.8m 으로 늘려 경사 anchor 도 통과 처리. waypoint_tol(중간점)은
        # default 0.4m 유지 — path 정확도 손상 최소화.
        self.declare_parameter("anchor_final_tol", 0.8)
        self.declare_parameter("waypoint_tol", 0.4)
        self.declare_parameter("enable_minimap", True)
        self.declare_parameter("viewer_write_every", 3)
        self.declare_parameter("enable_minimap_topics", True)
        self.declare_parameter("minimap_publish_every", 10)
        self.declare_parameter("minimap_frame_id", "map")
        # multi-rover 시 각 rover 의 viewer 가 unique npz / log path 쓰도록
        # rover_id (예: "rover_1") 를 StateWriter 에 전달. 빈 문자열이면 단일
        # rover (기존 동작 — /tmp/starcraft_map_state.npz).
        self.declare_parameter("minimap_rover_id", "")
        # 다른 로버 피하기: 다른 로버의 지금 위치를 계획용 격자에 원으로 넣는다 (지도 표시에는
        # 안 남는다). 원 반경 + 로버 반경(robot_radius) 만큼 떨어져 지나가는 길이 나온다.
        self.declare_parameter("rover_positions_topic", "")     # "" = 끔 (단일 로버)
        self.declare_parameter("rover_avoid_disc_m", 0.6)
        self.declare_parameter("rover_position_ttl_sec", 2.0)

        terrain_dir = str(self.get_parameter("terrain_dir").value)
        pose_topic = str(self.get_parameter("pose_topic").value)
        cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)
        tick_hz = float(self.get_parameter("tick_hz").value)
        self._tick_hz = max(tick_hz, 1.0)
        reveal_radius = float(self.get_parameter("reveal_radius").value)

        # ── I1: terrain 자산 로드 (파일, numpy) ──
        if not os.path.isdir(terrain_dir):
            raise FileNotFoundError(
                f"terrain_dir 가 없습니다: {terrain_dir} "
                f"— 파라미터 terrain_dir 로 지정하세요.")
        self.map_source = str(self.get_parameter("map_source").value).strip().lower()
        if self.map_source not in ("online", "prebuilt"):
            raise ValueError(f"map_source 는 online 또는 prebuilt: {self.map_source!r}")
        loader = blank_terrain if self.map_source == "online" else load_terrain
        self.meta, ogrid, self.fog = loader(
            terrain_dir,
            cell_size=float(self.get_parameter("cell_size").value),
            robot_radius=float(self.get_parameter("robot_radius").value),
            reveal_radius=reveal_radius,
            grid_n=int(self.get_parameter("grid_n").value),
        )
        self.ogrid = ogrid
        self.layer = None
        self.replans_blocked = 0
        if self.map_source == "online":
            self.layer = OnlineObstacleLayer(ogrid, basecamp_keepout(self.meta))
            self.fog.set_obstacle_mask(self.layer.raw.astype("uint8"))
        point_turn = float(self.get_parameter("point_turn_deg").value)
        if point_turn <= 0.0:
            point_turn = 25.0 if self.map_source == "online" else 45.0

        # ── coverage 알고리즘 (navigation/ — 무수정) ──
        # PoseProvider 를 rover 로 주입: Mission/Navigator 는 .get_pose_2d() 만 호출.
        self.pose = PoseProvider()
        planner = SectorPlanner(self.fog, ogrid, reveal_radius=reveal_radius)
        navigator = Navigator(
            self.pose,
            max_lin=float(self.get_parameter("max_lin").value),
            max_ang=float(self.get_parameter("max_ang").value),
            waypoint_tol=float(self.get_parameter("waypoint_tol").value),
            final_tol=float(self.get_parameter("anchor_final_tol").value),
            point_turn_deg=point_turn,
        )
        self.mission = Mission(
            self.fog, ogrid, planner, navigator, self.pose,
            sector_done_ratio=float(self.get_parameter("sector_done_ratio").value),
        )

        # ── I5 입력: pose 구독 ──
        self.create_subscription(
            PoseWithCovarianceStamped, pose_topic, self._on_pose, 10)

        if self.layer is not None:
            self.create_subscription(
                OccupancyGrid, str(self.get_parameter("hazard_map_topic").value),
                self._on_hazard_map,
                QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           history=HistoryPolicy.KEEP_LAST, depth=1))

        self._others: dict = {}                 # rover_id → (x, y, 받은 시각 ns)
        self._my_rover_id = str(self.get_parameter("minimap_rover_id").value).strip()
        pos_topic = str(self.get_parameter("rover_positions_topic").value).strip()
        if pos_topic and self.layer is not None:
            from geometry_msgs.msg import PointStamped as _PointStamped
            self.create_subscription(_PointStamped, pos_topic, self._on_rover_position, 20)
            self.create_timer(0.5, self._refresh_other_rovers)
            self.get_logger().info(
                f"다른 로버 피하기 켬 — {pos_topic}, 원 반경 "
                f"{float(self.get_parameter('rover_avoid_disc_m').value):.1f} m")

        # External replan trigger — supervisor 가 EXPLORE 재진입 시 publish.
        # 받으면 현재 DRIVE path 무시하고 즉시 PLAN_PATH 로 강제 전환해
        # 로버의 새 위치 기준으로 다음 anchor 까지 path 재계산.
        from std_msgs.msg import Empty as _Empty
        self.create_subscription(
            _Empty, "/coverage/replan_request", self._on_replan_request, 10)

        # ── 출력 publisher ──
        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        # 탐색이 막혔을 때(모든 anchor 가 도달 불가) 몸으로 찍은 위험 표시를 지워 달라고 한다.
        self.declare_parameter("clear_marks_topic", "/hazard_map/clear_marks")
        self.clear_marks_pub = self.create_publisher(
            _Empty, str(self.get_parameter("clear_marks_topic").value), 10)
        self._hold_until_tick = 0
        self._empty_type = _Empty
        self.action_pub = self.create_publisher(
            SelectedDriveAction, "/selected_drive_action", 10)
        self.state_pub = self.create_publisher(MissionState, "/mission_state", 10)

        # ── 미니맵 viewer (T3 의 StateWriter + viewer.py 재배선) ──
        # coverage 알고리즘이 fog·mission 을 들고 있는 유일한 프로세스라
        # 진척 미니맵도 여기서 띄운다. viewer 는 StateWriter 가 clean env +
        # 시스템 python3 로 띄우므로 ROS2/Isaac 환경과 무관하게 동작한다.
        self.writer = None
        if bool(self.get_parameter("enable_minimap").value):
            self._start_minimap(int(self.get_parameter("viewer_write_every").value))

        # ── 미니맵 ROS2 토픽 발행 (RViz/Foxglove/T4 mission UI 용) ──
        # viewer.py(matplotlib) 와 별개로, 같은 상태를 표준 메시지로 토픽에 싣는다.
        # 소비자는 구독만으로 미니맵을 그릴 수 있다 — 렌더링 코드 불필요.
        self.minimap = None
        if bool(self.get_parameter("enable_minimap_topics").value):
            self.minimap = MinimapPublisher(
                self, self.fog,
                frame_id=str(self.get_parameter("minimap_frame_id").value),
                publish_every=int(
                    self.get_parameter("minimap_publish_every").value),
            )
            self.get_logger().info(
                "미니맵 토픽 발행 — /mission/minimap /mission/path /mission/markers")

        # ── tick 타이머 ──
        self._tick_index = 0
        self._prev_state = ""
        self._done_announced = False
        self.create_timer(1.0 / max(tick_hz, 1.0), self._tick)

        self.get_logger().info(
            f"coverage_node ready — terrain={os.path.basename(terrain_dir)}, "
            f"map {self.fog.map_w:.0f}x{self.fog.map_h:.0f}m, "
            f"pose_topic={pose_topic}, tick={tick_hz:.0f}Hz, "
            f"장애물 지도={'주행 중 작성 (깊이 카메라)' if self.layer else 'obstacle_grid.npy'}")

    # ── 미니맵 viewer 시작 (scripts/ 의 StateWriter import) ──
    def _start_minimap(self, write_every: int) -> None:
        scripts_dir = _find_scripts_dir()
        if not scripts_dir:
            self.get_logger().warning(
                "미니맵 비활성화 — scripts/ 디렉터리를 못 찾음")
            return
        if scripts_dir not in sys.path:
            sys.path.insert(0, scripts_dir)
        try:
            from state_writer import StateWriter
        except ImportError as exc:
            self.get_logger().warning(
                f"미니맵 비활성화 — state_writer import 실패: {exc}")
            return
        viewer = os.path.join(scripts_dir, "viewer.py")
        rover_id = str(self.get_parameter("minimap_rover_id").value).strip()
        self.writer = StateWriter(
            self.fog, viewer_script_path=viewer, write_every=write_every,
            rover_id=rover_id)
        if rover_id:
            self.get_logger().info(
                f"미니맵 viewer 시작 (rover_id={rover_id}) — {viewer}")
        else:
            self.get_logger().info(f"미니맵 viewer 시작 — {viewer}")

    # ── I5 구독 콜백: PoseWithCovarianceStamped → PoseProvider ──
    def _on_pose(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
        self.pose.update(p.x, p.y, yaw, tuple(msg.pose.covariance))

    def _on_hazard_map(self, msg: OccupancyGrid) -> None:
        """새 위험 지도 → 계획용 격자 갱신. 가던 경로가 막혔으면 다시 계획."""
        raw = self.layer.update_from_msg(msg)
        self.fog.set_obstacle_mask(raw.astype("uint8"))
        if (self.mission.state != "DRIVE" or not self.pose.has_pose
                or self.mission.nav.is_done()):
            return
        x, y, _ = self.pose.get_pose_2d()
        nav = self.mission.nav
        if self.layer.path_blocked([(x, y)] + list(nav.path[nav.idx:])):
            if self.mission.replan_keep_target():
                self.replans_blocked += 1
                self.get_logger().info(
                    f"새로 본 장애물이 경로를 막음 → 다시 계획 "
                    f"(누적 {self.replans_blocked}회)",
                    throttle_duration_sec=2.0)

    def _on_rover_position(self, msg) -> None:
        rid = (msg.header.frame_id or "").strip()
        if rid and rid != self._my_rover_id:
            self._others[rid] = (float(msg.point.x), float(msg.point.y),
                                 self.get_clock().now().nanoseconds)

    def _refresh_other_rovers(self) -> None:
        """다른 로버의 위치를 계획용 격자에 반영하고, 가던 길이 막혔으면 다시 계획."""
        now = self.get_clock().now().nanoseconds
        ttl = int(float(self.get_parameter("rover_position_ttl_sec").value) * 1e9)
        r = float(self.get_parameter("rover_avoid_disc_m").value)
        discs = [(x, y, r) for _rid, (x, y, ts) in sorted(self._others.items())
                 if now - ts <= ttl]
        if not self.layer.set_dynamic(discs):
            return
        if (self.mission.state != "DRIVE" or not self.pose.has_pose
                or self.mission.nav.is_done()):
            return
        x, y, _ = self.pose.get_pose_2d()
        nav = self.mission.nav
        if self.layer.path_blocked([(x, y)] + list(nav.path[nav.idx:])):
            if self.mission.replan_keep_target():
                self.replans_rover = getattr(self, "replans_rover", 0) + 1
                self.get_logger().info(
                    f"다른 로버가 경로를 막음 → 다시 계획 (누적 {self.replans_rover}회)",
                    throttle_duration_sec=2.0)

    def _on_replan_request(self, _msg) -> None:
        # Force a path replan from the rover's current pose. Used after
        # APPROACH/PICK exits so the stale DRIVE path (still pointing at the
        # pre-detour anchor) is discarded.
        self.mission.state = "PLAN_PATH"
        self.get_logger().info("coverage replan requested (force PLAN_PATH)")

    # ── tick: coverage 한 스텝 ──
    def _tick(self) -> None:
        if not self.pose.has_pose:
            # 아직 pose 미수신 — 정지 명령만 발행하고 대기.
            self.cmd_pub.publish(Twist())
            return

        x, y, yaw = self.pose.get_pose_2d()
        self.fog.reveal_around(x, y)

        if self.mission.escape_requested:
            # 둘러싸여 갈 곳이 없었다 → 막힘·기울기 표시를 지우고 지도가 갱신될 때까지 잠깐 선다.
            self.mission.escape_requested = False
            self.clear_marks_pub.publish(self._empty_type())
            hold = max(2.0, float(getattr(self.mission, "hold_sec", 2.0)))
            self._hold_until_tick = self._tick_index + int(round(hold * self._tick_hz))
            self.get_logger().warn(
                "탐색이 막힘 (남은 anchor 전부 도달 불가) — 몸으로 찍은 위험 표시를 지우고 "
                f"{hold:.0f} 초 뒤 처음부터 다시 계획 (연달아 {self.mission.restarts}번째)")
        if self._tick_index < self._hold_until_tick:
            lin, ang = 0.0, 0.0
        elif self.mission.is_done():
            lin, ang = 0.0, 0.0
            if not self._done_announced:
                self.get_logger().info(
                    f"coverage 완료 — reveal {self.fog.overall_ratio()*100:.1f}%")
                self._done_announced = True
        else:
            lin, ang = self.mission.update(self._tick_index)

        self._tick_index += 1
        self._publish_cmd(lin, ang)
        self._publish_action(lin, ang)
        self._publish_state()

        # 미니맵 viewer 로 fog·mission 상태 기록 (write_every tick 마다).
        if self.writer is not None:
            self.writer.maybe_write(self._tick_index, (x, y, yaw), self.mission)

        # 미니맵 상태를 표준 ROS2 토픽으로도 발행 (publish_every tick 마다).
        if self.minimap is not None:
            self.minimap.maybe_publish(self._tick_index, self.mission)

    def _publish_cmd(self, lin: float, ang: float) -> None:
        twist = Twist()
        twist.linear.x = float(lin)
        twist.angular.z = float(ang)
        self.cmd_pub.publish(twist)

    def _publish_action(self, lin: float, ang: float) -> None:
        msg = SelectedDriveAction()
        msg.action = self.mission.state
        msg.linear_velocity = float(lin)
        msg.angular_velocity = float(ang)
        target = self.mission.nav.current_target
        if target is not None:
            msg.target_x = float(target[0])
            msg.target_y = float(target[1])
        msg.confidence = 1.0
        msg.reason = f"coverage sweep (sector {self.mission.current_sector + 1})"
        self.action_pub.publish(msg)

    def _publish_state(self) -> None:
        msg = MissionState()
        msg.state = self.mission.state
        msg.previous_state = self._prev_state
        # MissionState 에 coverage 진척률(reveal %) 전용 필드가 없어 active_task 에
        # 병기한다 — 인터페이스 갭, T4 와 협의 필요.
        msg.active_task = f"coverage:{self.fog.overall_ratio()*100:.1f}%"
        self.state_pub.publish(msg)
        self._prev_state = self.mission.state

    # ── 종료 정리: 미니맵 viewer 프로세스까지 함께 종료 ──
    def destroy_node(self) -> None:
        if self.writer is not None:
            self.writer.close()
            self.writer = None
        super().destroy_node()


def _spin(node) -> None:
    """노드를 돌린다 — 되면 EventsExecutor(rclpy.experimental)로.

    기본 실행기는 콜백 하나를 처리할 때마다 구독·타이머 전체로 대기 목록을 다시 만든다.
    콜백 자체보다 그 비용이 크다 (mission_manager: 콜백 3 %, 그 밖 9 %). EventsExecutor 는
    준비된 것만 처리한다. ROVER_EXECUTOR=classic 이면 예전 실행기를 쓴다."""
    import os
    if os.environ.get("ROVER_EXECUTOR", "events") != "classic":
        try:
            from rclpy.experimental import EventsExecutor
        except ImportError:
            EventsExecutor = None
        if EventsExecutor is not None:
            executor = EventsExecutor()
            executor.add_node(node)
            node.get_logger().info("실행기: EventsExecutor")
            executor.spin()
            return
    rclpy.spin(node)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = CoverageNode()
    try:
        _spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
