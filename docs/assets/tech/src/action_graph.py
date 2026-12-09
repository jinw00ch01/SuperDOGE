# ActionGraph 표 그림을 HTML 로 만든다. node render_html.js 가 PNG 로 찍는다.
import html, sys
T = {
 'ko': dict(
  title='vehicle_v3.usd 안에 들어 있는 ActionGraph (OmniGraph)',
  heads=['방향', 'ROS 2 토픽', 'ActionGraph 노드', 'SuperDOGE 가 실행할 때 바꾸는 것'],
  dir_in='ROS 2 → 시뮬레이터', dir_out='시뮬레이터 → ROS 2',
  rows=[
   ('in', 'cmd_vel<br><i>Twist</i>', ['ROS2SubscribeTwist', 'ScriptNode<br><i>6륜 Ackermann 변환</i>', 'ArticulationController<br><i>조향, 구동</i>'], 'drive_limits 가 변환 스크립트를 바꿔 중력에 맞춘 속도, 가속 제한을 넣는다'),
   ('in', 'arm/joint_command<br><i>JointState</i>', ['ROS2SubscribeJointState', 'ArticulationController<br><i>팔 관절</i>'], 'wide_gripper 가 손가락 관절을 실행 중에 붙인다'),
   ('in', 'grasp/command<br><i>Twist</i>', ['ROS2SubscribeTwist', 'ScriptNode<br><i>가까운 광물을 FixedJoint 로 부착</i>'], '마찰 파지에서는 부착하지 않고 rclpy 브리지가 집게를 여닫는다'),
   ('out', 'imu/data<br>joint_states_raw', ['IsaacReadIMU', 'ROS2PublishImu<br>ROS2PublishJointState'], ''),
   ('out', 'camera/rover, camera/wrist<br><i>image_raw, depth, camera_info</i>', ['IsaacCreateRenderProduct', 'ROS2CameraHelper<br>ROS2CameraInfoHelper'], 'camera_gate 가 구독자 없는 카메라의 렌더를 끈다'),
   ('out', 'ground_truth/odom', ['ScriptNode<br><i>로버의 world 자세 읽기</i>', 'ROS2PublishOdometry'], ''),
  ]),
 'en': dict(
  title='ActionGraph (OmniGraph) stored inside vehicle_v3.usd',
  heads=['Direction', 'ROS 2 topic', 'ActionGraph nodes', 'What SuperDOGE changes at launch'],
  dir_in='ROS 2 → simulator', dir_out='Simulator → ROS 2',
  rows=[
   ('in', 'cmd_vel<br><i>Twist</i>', ['ROS2SubscribeTwist', 'ScriptNode<br><i>six-wheel Ackermann</i>', 'ArticulationController<br><i>steering, drive</i>'], 'drive_limits swaps the conversion script and adds gravity-scaled speed and acceleration limits'),
   ('in', 'arm/joint_command<br><i>JointState</i>', ['ROS2SubscribeJointState', 'ArticulationController<br><i>arm joints</i>'], 'wide_gripper adds the finger joints at launch'),
   ('in', 'grasp/command<br><i>Twist</i>', ['ROS2SubscribeTwist', 'ScriptNode<br><i>attaches the nearest mineral with a FixedJoint</i>'], 'With the friction grasp nothing is attached; an rclpy bridge opens and closes the gripper'),
   ('out', 'imu/data<br>joint_states_raw', ['IsaacReadIMU', 'ROS2PublishImu<br>ROS2PublishJointState'], ''),
   ('out', 'camera/rover, camera/wrist<br><i>image_raw, depth, camera_info</i>', ['IsaacCreateRenderProduct', 'ROS2CameraHelper<br>ROS2CameraInfoHelper'], 'camera_gate stops rendering cameras that have no subscriber'),
   ('out', 'ground_truth/odom', ['ScriptNode<br><i>reads the rover world pose</i>', 'ROS2PublishOdometry'], ''),
  ]),
}
CSS = '''
body{margin:0;background:#fff;font-family:"Noto Sans KR",sans-serif;color:#1f2430}
#out{display:inline-block;padding:28px 32px;background:#fff}
h1{font-size:24px;font-weight:700;margin:0 0 18px}
table{border-collapse:separate;border-spacing:0 10px}
th{font-size:17px;font-weight:700;text-align:left;padding:0 16px 2px;color:#4b5563}
td{padding:12px 16px;font-size:18px;vertical-align:middle;background:#f6f7fb;border-top:1px solid #d9dce6;border-bottom:1px solid #d9dce6}
td:first-child{border-left:1px solid #d9dce6;border-radius:10px 0 0 10px;font-weight:700;white-space:nowrap}
td:last-child{border-right:1px solid #d9dce6;border-radius:0 10px 10px 0;max-width:380px}
tr.in td:first-child{color:#1d4ed8} tr.out td:first-child{color:#047857}
.topic{font-family:"DejaVu Sans Mono",monospace;font-size:16px;line-height:1.5;white-space:nowrap}
.topic i,.node i{font-family:"Noto Sans KR",sans-serif;font-style:normal;color:#6b7280;font-size:15px}
.chain{display:flex;align-items:center;gap:8px;white-space:nowrap}
.node{background:#ececff;border:1.5px solid #9370db;border-radius:6px;padding:7px 12px;font-size:16px;line-height:1.4;text-align:center}
.arr{color:#6b7280;font-size:20px}
.sd{font-size:16px;line-height:1.45;color:#92400e}
.sd.none{color:#9ca3af}
'''
def build(lang):
    t = T[lang]
    rows = []
    for d, topic, nodes, sd in t['rows']:
        chain = '<span class="arr">→</span>'.join(f'<div class="node">{n}</div>' for n in nodes)
        dlabel = t['dir_in'] if d == 'in' else t['dir_out']
        sdcell = f'<div class="sd">{sd}</div>' if sd else '<div class="sd none">·</div>'
        rows.append(f'<tr class="{d}"><td>{dlabel}</td><td><div class="topic">{topic}</div></td><td><div class="chain">{chain}</div></td><td>{sdcell}</td></tr>')
    heads = ''.join(f'<th>{h}</th>' for h in t['heads'])
    return f'''<!doctype html><html lang="{lang}"><head><meta charset="utf-8">
<link rel="stylesheet" href="node_modules/@fontsource/noto-sans-kr/400.css">
<link rel="stylesheet" href="node_modules/@fontsource/noto-sans-kr/700.css">
<style>{CSS}</style></head><body><div id="out"><h1>{t['title']}</h1><table><tr>{heads}</tr>{''.join(rows)}</table></div></body></html>'''
for lang in T:
    open(f'action-graph-{lang}.html', 'w', encoding='utf-8').write(build(lang))
