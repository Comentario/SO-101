"""Draw the ROS node graphs of the project, one image per process (docs/process1.png/.pdf).

Conventions: boxes = nodes (gray dashed = node of another process), ovals = topics.
An action/service is ONE arrow from client to server (name above, type below) and one arrow
back (what comes back above, its fields below). Run: python3 docs/graphs.py
"""
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Ellipse, FancyBboxPatch  # noqa: E402

BLUE, ORANGE, GREEN, GRAY, YEL = '#cfe2f3', '#fce5cd', '#d9ead3', '#eeeeee', '#fff2cc'
OUT = os.path.dirname(os.path.abspath(__file__))


class Canvas:
    def __init__(self, w, h):
        self.fig = plt.figure(figsize=(w / 100, h / 100))
        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.set_xlim(0, w)
        self.ax.set_ylim(h, 0)
        self.ax.axis('off')

    def text(self, x, y, s, size=13, bold=False, color='black', ha='center', va='center'):
        self.ax.text(x, y, s, fontsize=size, fontweight='bold' if bold else 'normal',
                     color=color, ha=ha, va=va, family='DejaVu Sans')

    def node(self, x, y, w, h, title, sub='', fill=BLUE, external=False):
        self.ax.add_patch(FancyBboxPatch(
            (x, y), w, h, boxstyle='round,pad=0,rounding_size=14', fc=fill,
            ec='#777777' if external else '#2f5f8f', lw=1.8,
            ls='--' if external else '-'))
        self.text(x + w / 2, y + h / 2 - (10 if sub else 0), title, 15 if len(title) < 22 else 13, True,
                  '#555555' if external else 'black')
        if sub:
            self.text(x + w / 2, y + h / 2 + 14, sub, 11.5, color='#555555')

    def topic(self, cx, cy, name, typ, unused=False, w=290, h=70):
        c = '#999999' if unused else '#bf9000'
        self.ax.add_patch(Ellipse((cx, cy), w, h, fc='#f3f3f3' if unused else YEL, ec=c,
                                  lw=1.8, ls='--' if unused else '-'))
        self.text(cx, cy - 9, name, 13.5, True, '#777777' if unused else 'black')
        self.text(cx, cy + 12, typ, 10.5, color='#666666')

    def arrow(self, x1, y1, x2, y2, above='', below='', bold_above=False, color='black',
              dashed=False):
        self.ax.annotate('', xy=(x2, y2), xytext=(x1, y1), arrowprops=dict(
            arrowstyle='-|>', lw=1.8, color=color, ls='--' if dashed else '-',
            shrinkA=0, shrinkB=0, mutation_scale=18))
        mx = (x1 + x2) / 2
        if above:
            self.text(mx, y1 - 13, above, 13, bold_above, color)
        if below:
            self.text(mx, y1 + 16, below, 11.5, color='#555555' if color == 'black' else color)

    def pair(self, x1, x2, y, name, typ, back, fields, color='black', dashed=False,
             gap=56):
        """Client (x1) -> server (x2): name/type; server -> client: back/fields."""
        self.arrow(x1, y, x2, y, name, typ, True, color, dashed)
        self.arrow(x2, y + gap, x1, y + gap, back, fields, False, color, dashed)

    def save(self, name):
        self.fig.savefig(os.path.join(OUT, name + '.png'), dpi=110)
        self.fig.savefig(os.path.join(OUT, name + '.pdf'))
        plt.close(self.fig)


def process1():
    W, H = 1800, 1950
    c = Canvas(W, H)
    c.text(30, 34, 'Process 1: run_mg.sh  ->  move_group.launch.py', 24, True, ha='left')
    c.text(30, 68, 'starts so101_driver + robot_state_publisher + move_group   (rviz2 is optional, '
           'see TOPICS)', 14, ha='left', color='#444444')
    c.text(30, 92, 'gray dashed = node of another process.  Arrow: name above, message type below.'
           '  Return arrow: what comes back above, its fields below.', 12.5, ha='left',
           color='#666666')

    # ---- interactions (client -> server) ----
    c.text(30, 135, 'ACTIONS AND SERVICES  (client -> server, and the answer back)', 17, True,
           ha='left', color='#2f5f8f')
    pp_x, mg_x, dr_x = 40, 760, 1470
    bw = 280
    top = 160
    c.node(pp_x, top, bw, 700, 'pick_place', '(Process 3)', GRAY, True)
    c.node(mg_x, top, bw, 400, 'move_group', 'MoveIt planner (OMPL)', GREEN)
    c.node(dr_x, top + 250, bw, 780, 'so101_driver', 'only node on the serial port', BLUE)
    c.node(pp_x, top + 800, bw, 200, 'run_real_pp.sh', 'shell script (Process 3)', GRAY, True)

    L, Rm = pp_x + bw, mg_x          # pick_place -> move_group lane
    y = top + 60
    c.pair(L, Rm, y, '/move_action', 'moveit_msgs/action/MoveGroup',
           'feedback + result', 'state: string  |  error_code, planned_trajectory')
    y += 130
    c.pair(L, Rm, y, '/apply_planning_scene', 'moveit_msgs/srv/ApplyPlanningScene',
           'response', 'success: bool', color='#1a6b35')
    # move_group -> driver
    y = top + 290
    c.pair(mg_x + bw, dr_x, y, '/so101/follow_joint_trajectory',
           'control_msgs/action/FollowJointTrajectory',
           'feedback + result', 'desired, actual, error  |  error_code, error_string')
    # pick_place -> driver (long arrows)
    y = top + 430
    c.pair(L, dr_x, y, '/so101/follow_joint_trajectory',
           'control_msgs/action/FollowJointTrajectory',
           'feedback + result', 'desired, actual, error  |  error_code, error_string')
    y = top + 590
    c.pair(L, dr_x, y, '/so101_gripper/gripper_command',
           'control_msgs/action/GripperCommand',
           'feedback + result', 'position, effort, stalled, reached_goal')
    y = top + 880
    c.pair(pp_x + bw, dr_x, y, '/so101/enable_torque', 'std_srvs/srv/SetBool   data: true',
           'response', 'success: bool, message: string', color='#1a6b35')
    c.text(660, top + 745, 'move_group also has the gripper controller configured '
           '(so101_gripper) but never uses it', 12, color='#888888')
    c.text(L + 25, top + 538, 'same action, called directly: straight vertical moves (above: free moves via MoveIt)', 12, color='#b45f06', ha='left')

    # ---- topics ----
    ty = 1290
    c.text(30, ty - 60, 'TOPICS  (publisher -> topic -> subscribers)', 17, True, ha='left',
           color='#2f5f8f')
    c.node(40, ty - 15, 280, 130, 'so101_driver', '', BLUE)
    c.topic(620, ty + 50, '/joint_states', 'sensor_msgs/msg/JointState   50 Hz')
    c.arrow(320, ty + 50, 475, ty + 50)
    c.node(1010, ty - 40, 330, 90, 'move_group', '', GREEN)
    c.node(1010, ty + 70, 330, 90, 'robot_state_publisher', '', ORANGE)
    c.node(1010, ty + 180, 330, 90, 'pick_place', '(Process 3)', GRAY, True)
    for yy in (ty + 5, ty + 115, ty + 225):
        c.arrow(765, ty + 50, 1010, yy)
    ty2 = ty + 400
    c.node(40, ty2 - 35, 300, 90, 'robot_state_publisher', '', ORANGE)
    c.topic(650, ty2 + 10, '/tf', 'tf2_msgs/msg/TFMessage')
    c.arrow(340, ty2 + 10, 505, ty2 + 10)  # /tf oval spans 505..795
    c.node(1010, ty2 - 35, 330, 90, 'rviz2', 'optional: rviz:=true (off in run_mg.sh)', '#e8dff5', True)
    c.arrow(795, ty2 + 10, 1010, ty2 + 10, dashed=True)
    c.text(1360, ty2 + 10, 'only consumer of /tf', 13, color='#888888', ha='left')
    ty3 = ty2 + 140
    c.topic(650, ty3 + 10, '/so101/joint_commands', 'sensor_msgs/msg/JointState',
            unused=True, w=350)
    c.node(1010, ty3 - 35, 300, 90, 'so101_driver', '', BLUE)
    c.arrow(825, ty3 + 10, 1010, ty3 + 10, color='#999999', dashed=True)
    c.text(40, ty3 + 10, 'no publisher: unused', 13, color='#888888', ha='left')
    c.save('process1')


def process2():
    W, H = 2030, 1150
    c = Canvas(W, H)
    c.text(30, 34, 'Process 2: run_cams.sh  ->  cameras.launch.py', 24, True, ha='left')
    c.text(30, 68, 'starts static_transform_publisher + usb_cam (overhead) + usb_cam (wrist, 3 s '
           'later) + block_detector   (args: fps=15, detect=true)', 14, ha='left', color='#444444')
    c.text(30, 92, 'gray dashed = node of another process.  This process has NO actions and NO '
           'services: everything is topics.', 12.5, ha='left', color='#666666')
    c.text(30, 135, 'TOPICS  (publisher -> topic -> subscriber)', 17, True, ha='left',
           color='#2f5f8f')
    CAM = '#e1d5e7'
    # left column: publishers
    c.node(40, 170, 290, 200, 'usb_cam  (overhead)', 'namespace /overhead, 1280x720', CAM)
    c.node(40, 430, 290, 110, 'static_transform_publisher', 'base_link -> overhead_camera', CAM)
    c.node(40, 640, 290, 230, 'usb_cam  (wrist)', 'namespace /wrist, 1280x720', CAM)
    # topics, inputs of the detector
    c.topic(600, 225, '/overhead/image_raw/compressed', 'sensor_msgs/msg/CompressedImage  15 Hz',
            w=420)
    c.topic(600, 325, '/overhead/camera_info', 'sensor_msgs/msg/CameraInfo', w=420)
    c.topic(600, 485, '/tf_static', 'tf2_msgs/msg/TFMessage', w=420)
    for y in (225, 325):
        c.arrow(330, y, 390, y)
    c.arrow(330, 485, 390, 485)
    # block_detector hub
    c.node(920, 170, 310, 400, '', '', GREEN)
    c.text(1075, 253, 'block_detector', 15, True)
    c.text(1075, 368, 'HSV blue blobs ->', 12.5, color='#333333')
    c.text(1075, 390, 'block pose on the table', 12.5, color='#333333')
    c.text(1075, 412, 'plane (z = block centre)', 12.5, color='#333333')
    c.text(1075, 448, 'workspace x .18-.45, |y| < .25 m', 12, color='#555555')
    c.text(1075, 468, 'area 600-2500 px2, no tracking:', 12, color='#555555')
    c.text(1075, 488, 'block_1 = nearest to the base', 12, color='#555555')
    for y in (225, 325, 485):
        c.arrow(810, y, 920, y)
    c.text(865, 465, 'listens', 11, color='#777777')
    # outputs
    c.topic(1480, 260, '/blocks', 'geometry_msgs/msg/PoseArray  (base_link)', w=440)
    c.arrow(1230, 260, 1260, 260)
    c.node(1780, 170, 230, 590, 'pick_place', '(Process 3)', GRAY, True)
    c.arrow(1700, 260, 1780, 260)
    c.topic(1480, 440, '/tf  (block_1, block_2)', 'tf2_msgs/msg/TFMessage', unused=True, w=330)
    c.arrow(1230, 440, 1315, 440, color='#999999', dashed=True)
    c.text(1480, 495, 'nobody uses it', 13, color='#888888')
    # wrist camera
    c.topic(600, 680, '/wrist/image_raw/compressed', 'sensor_msgs/msg/CompressedImage',
            w=420)
    c.arrow(330, 680, 390, 680)
    c.arrow(810, 680, 1780, 680)
    c.topic(600, 790, '/wrist/camera_info', 'sensor_msgs/msg/CameraInfo', unused=True, w=420)
    c.arrow(330, 790, 390, 790, color='#999999', dashed=True)
    c.text(830, 790, 'unused: the wrist servo works in pixels', 13, color='#888888',
           ha='left')
    c.text(1075, 662, 'wrist image: used by pick_place wrist_px()', 12.5, color='#444444')
    # files and hardware
    fy = 930
    c.text(30, fy, 'FILES AND HARDWARE', 17, True, ha='left', color='#2f5f8f')
    rows = [
        'overhead_calibration.yaml  -> usb_cam overhead (camera_info_url: intrinsics)',
        'wrist_calibration.yaml     -> usb_cam wrist (camera_info_url)',
        'overhead_extrinsics.yaml   -> static_transform_publisher (pose) and block_detector '
        '(table plane)',
        'devices.py picks the two NEWEST USB/IP ports in /dev/v4l/by-path (lower port = wrist); '
        'both cameras share serial SN0001',
    ]
    for i, r in enumerate(rows):
        c.text(50, fy + 38 + 30 * i, r, 13, ha='left', color='#333333')
    c.save('process2')


def process3():
    W, H = 2130, 1560
    c = Canvas(W, H)
    c.text(30, 34, 'Process 3: run_real_pp.sh  ->  pick_place', 24, True, ha='left')
    c.text(30, 68, 'one node (pick_place) that calls everything else: it is a client of 4 servers '
           'and subscribes to 3 topics, it publishes nothing', 14, ha='left', color='#444444')
    c.text(30, 92, 'gray dashed = node of another process.  Arrow: name above, message type below.'
           '  Return arrow: what comes back above, its fields below.', 12.5, ha='left',
           color='#666666')
    PP = '#d5e8d4'
    SH = '#fff2cc'
    # hub
    c.node(880, 270, 360, 980, '', '', PP)
    c.text(1060, 618, 'pick_place', 17, True)
    for i, t in enumerate(['one run = park, hover, descend, grasp,', 'lift, transport, place, park',
                           '', 'detect: 10 stable /blocks readings', 'refine: encoder-FK loop',
                           'wrist servo: pixel vs P_STAR',
                           'own FK/IK from the URDF',
                           'place: no visual correction', '',
                           'stage param: park, hover, settle,', 'jac, teach, descend, full']):
        c.text(1060, 663 + 24 * i, t, 12, color='#333333')
    # startup
    c.node(40, 120, 290, 230, 'run_real_pp.sh', 'shell script, starts the process', SH)
    c.arrow(330, 300, 880, 300, 'ros2 run so101_pick_place pick_place',
            '--ros-args  stage:=full  block:=1  place_xy:=[x, y]  ...  (parameters)', True)
    # external nodes on the right
    c.node(1590, 400, 200, 280, 'move_group', '(Process 1)', GRAY, True)
    c.node(1860, 120, 230, 1140, 'so101_driver', '(Process 1)', GRAY, True)
    # services / actions
    c.pair(330, 1860, 140, '/so101/enable_torque', 'std_srvs/srv/SetBool   data: true',
           'response', 'success: bool, message: string', color='#1a6b35')
    c.text(600, 240, '(called first, before pick_place starts)', 12, color='#888888')
    c.pair(1240, 1590, 440, '/move_action', 'moveit_msgs/action/MoveGroup',
           'feedback + result', 'state | error_code, planned_trajectory')
    c.pair(1240, 1590, 570, '/apply_planning_scene', 'moveit_msgs/srv/ApplyPlanningScene',
           'response', 'success: bool', color='#1a6b35')
    c.pair(1240, 1860, 800, '/so101/follow_joint_trajectory',
           'control_msgs/action/FollowJointTrajectory',
           'feedback + result', 'desired, actual, error  |  error_code, error_string')
    c.text(1550, 735, 'straight vertical moves, refine: resent after 10 s if the goal is lost',
           12, color='#b45f06')
    c.pair(1240, 1860, 960, '/so101_gripper/gripper_command',
           'control_msgs/action/GripperCommand',
           'feedback + result', 'position, effort, stalled, reached_goal')
    c.text(1550, 1080, 'stalled = holding a block,  reached_goal = closed on nothing', 12,
           color='#b45f06')
    # topics in
    c.node(40, 430, 290, 130, 'block_detector', '(Process 2)', GRAY, True)
    c.topic(590, 495, '/blocks', 'geometry_msgs/msg/PoseArray  (base_link)', w=440)
    c.arrow(330, 495, 370, 495)
    c.arrow(810, 495, 880, 495)
    c.node(40, 700, 290, 130, 'usb_cam  (wrist)', '(Process 2)', GRAY, True)
    c.topic(590, 765, '/wrist/image_raw/compressed', 'sensor_msgs/msg/CompressedImage', w=440)
    c.arrow(330, 765, 370, 765)
    c.arrow(810, 765, 880, 765)
    c.topic(1480, 1180, '/joint_states', 'sensor_msgs/msg/JointState   50 Hz', w=330)
    c.arrow(1860, 1180, 1645, 1180)
    c.arrow(1315, 1180, 1240, 1180)
    c.text(590, 1180, 'joint_states: encoders, used by refine and by the FK of the tip',
           12.5, color='#555555')
    # files
    fy = 1330
    c.text(30, fy, 'FILES READ AND PARAMETERS', 17, True, ha='left', color='#2f5f8f')
    rows = [
        'so101.urdf  (so101_description)  -> Arm(): link geometry for FK / IK',
        'so101.yaml  (so101_driver)       -> joint_limits(): same limits as the driver',
        'parameters: block, place_xy, open_rad, approach_m, table_top_z, place_z, '
        'gripper_close_rad, velocity_scaling, block_size, xy_gate_m, stage, hold_s, teach_xy',
        'constants in the code (no file): P_STAR and JAC (wrist camera taught pixels and '
        'Jacobian), LOOK_MAX, HOVER_LOOK_MAX, JOINT_SPEED',
    ]
    for i, r in enumerate(rows):
        c.text(50, fy + 38 + 30 * i, r, 13, ha='left', color='#333333')
    c.save('process3')


if __name__ == '__main__':
    process1()
    process2()
    process3()
