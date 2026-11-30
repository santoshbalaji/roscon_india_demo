#!/usr/bin/env python3
"""Record real ROS IK searches on a dedicated 1600x900 X display.

Requires the IK demo, robot_state_publisher and RViz on the same ROS domain.
Run with --pilot for timing-only checks or --record for the two MP4 captures.
Never publishes hardware commands; previews use ik_select_solution.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time
import tempfile
import xml.etree.ElementTree as ET

from shorten_recording import shorten

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from roscon_msgs.msg import IKSearch, IKSolutions, IKSelection
from sensor_msgs.msg import JointState
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'docs/videos'
URDF = Path(get_package_share_directory('roscon_kinematics')) / 'urdf/track.urdf'
INITIAL = [0., 0., -.2, -.6, -1., 1., 0.]
BACKENDS = ['fcl', 'spheres', 'sdf']
TARGET_JOINTS = [[.35, .25, -.3, -.6, -1., 1., .2], [-.35, -.25, -.1, -.5, -.8, 1.1, -.15], [.5, .45, -.35, -.45, -1.2, .9, .3]]


def fk(q):
    tree = ET.parse(URDF).getroot()
    joints = {j.find('child').attrib['link']: j for j in tree.findall('joint')}
    chain, link = [], 'flange'
    while link != 'track_base':
        j = joints[link]
        chain.insert(0, j)
        link = j.find('parent').attrib['link']
    T, k = np.eye(4), 0
    for j in chain:
        origin = j.find('origin')
        A = np.eye(4)
        if origin is not None:
            A[:3, 3] = list(map(float, origin.get('xyz', '0 0 0').split()))
            A[:3, :3] = Rotation.from_euler('xyz', list(map(float, origin.get('rpy', '0 0 0').split()))).as_matrix()
        T = T @ A
        if j.get('type') != 'fixed':
            A = np.eye(4)
            axis = np.array(list(map(float, j.find('axis').get('xyz').split())))
            if j.get('type') == 'prismatic':
                A[:3, 3] = q[k] * axis
            else:
                A[:3, :3] = Rotation.from_rotvec(q[k] * axis).as_matrix()
            T = T @ A
            k += 1
    p = PoseStamped()
    p.header.frame_id = 'track_base'
    p.pose.position.x, p.pose.position.y, p.pose.position.z = map(float, T[:3, 3])
    quat = Rotation.from_matrix(T[:3, :3]).as_quat()
    p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w = map(float, quat)
    return p


class Demo(QtWidgets.QWidget):
    def __init__(self, pilot):
        super().__init__()
        self.pilot = pilot
        self.setWindowFlags(QtCore.Qt.FramelessWindowHint)
        self.setGeometry(0, 0, 1600, 900)
        self.node = rclpy.create_node('ik_video_director')
        qos = rclpy.qos.QoSProfile(depth=100, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL)
        self.sub = self.node.create_subscription(IKSolutions, 'ik_solutions', self.on_result, qos)
        self.jsub = self.node.create_subscription(JointState, 'joint_states', self.on_joints, 10)
        self.pub = self.node.create_publisher(IKSearch, 'ik_search', 10)
        self.jpub = self.node.create_publisher(JointState, 'ik_joint_command', 10)
        self.preview_pub = self.node.create_publisher(IKSelection, 'ik_select_solution', 10)
        self.names = None
        self.latest = None
        self.active = False
        self.method = 'ipopt'
        self.index = 0
        self.backend_index = 0
        self.phase = 'CONNECTING TO ROS'
        self.first_ms = None
        self.result = None
        self.rows = []
        self.all_rows = []
        self.capture = None
        self.started = time.monotonic()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(10)
        self.deadline = time.monotonic() + 30
        self.connected = False
        self.warmup = True
        self.show()
        self.lower()  # Keep the separately launched RViz viewport above this backdrop.

    def on_joints(self, msg):
        self.names = msg.name

    def on_result(self, msg):
        self.latest = msg
        if not self.active or msg.generation <= self.generation or msg.method != self.method:
            return
        self.result = msg
        if msg.solutions and self.first_ms is None:
            self.first_ms = msg.elapsed_ms
        if msg.complete:
            self.active = False
            self.phase = 'SEARCH COMPLETE'
            p = fk(TARGET_JOINTS[self.index]).pose
            row = dict(collision_backend=msg.collision_backend, self_collision_rejections=msg.self_collision_rejections, environment_collision_rejections=msg.environment_collision_rejections, last_rejection=msg.last_rejection, method=self.method, target=self.index + 1,
                       xyz=[p.position.x,p.position.y,p.position.z],
                       quaternion_xyzw=[p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w],
                       initial_joints=INITIAL, first_valid_ms=self.first_ms,
                       generation_ms=msg.generation_ms, total_ms=msg.elapsed_ms,
                       candidates_checked=msg.seeds_tried,candidates_total=msg.seeds_total,
                       accepted=len(msg.solutions), check_errors=msg.check_errors,
                       solutions=[dict(joints=list(s.joints.position),position_error_m=s.position_error,
                                       orientation_error_rad=s.orientation_error,
                                       min_singular_value=s.minimum_singular_value) for s in msg.solutions])
            print(json.dumps(row), flush=True)
            if self.warmup:
                if self.method == 'ipopt':
                    self.method = 'learned'
                    QtCore.QTimer.singleShot(300, self.prepare)
                else:
                    self.warmup = False
                    self.method = 'ipopt'
                    QtCore.QTimer.singleShot(300, self.begin_method)
                return
            self.rows.append(row)
            self.all_rows.append(row)
            self.save()
            if self.pilot:
                QtCore.QTimer.singleShot(100, self.next_target)
            else:
                QtCore.QTimer.singleShot(2500, lambda: self.preview(0))

    def save(self):
        OUT.mkdir(parents=True, exist_ok=True)
        meta = dict(recorded_date='2026-12-01',cpu='Intel Core Ultra 9 290HX Plus',gpu='NVIDIA GeForce RTX 5080 Laptop GPU',
                    inference_device='CUDA',collision_backends=BACKENDS, collision_device='cpu', robot='7 DOF arm on linear track',sampling_seed=42,candidates=24,solution_limit=3,
                    model_sha256=hashlib.sha256((ROOT/'models/track_mdn.json').read_bytes()).hexdigest(),
                    timing='Node steady-clock elapsed_ms. First valid is the first progress message with accepted solutions. Total includes generation, correction/optimization, validation, collision checks and ROS candidate scheduling; excludes model load, startup and preview. One warmup per method. Recorded with RViz and ffmpeg active.',
                    trials=self.all_rows)
        destination = (Path(os.environ.get('IK_RECORD_LOG_DIR', tempfile.gettempdir()))
                       / 'ik_pilot_timings.json') if self.pilot else OUT / 'ik_recorded_timings.json'
        destination.write_text(json.dumps(meta, indent=2) + '\n')

    def tick(self):
        for _ in range(32):
            rclpy.spin_once(self.node, timeout_sec=0)
        if not self.connected and self.names and self.latest and self.pub.get_subscription_count():
            self.connected = True
            self.prepare()
        if not self.connected and time.monotonic() > self.deadline:
            raise RuntimeError('ROS connection timeout')
        if self.active and time.monotonic()-self.started>90:
            raise RuntimeError('IK search timeout')
        self.update()

    def reset(self):
        j=JointState(); j.name=list(self.names); j.position=INITIAL
        self.jpub.publish(j)

    def begin_method(self):
        self.rows=[]; self.index=0; self.backend_index=0; self.result=None; self.first_ms=None
        self.phase='READY • SAME TARGETS / SAME CHECKS'
        self.reset()
        if not self.pilot:
            name='ipopt_ik_demo.mp4' if self.method=='ipopt' else 'mdn_dls_ik_demo.mp4'
            self.capture=subprocess.Popen(['ffmpeg','-y','-loglevel','warning','-f','x11grab','-draw_mouse','0',
                '-video_size','1600x900','-framerate','30','-i',os.environ.get('DISPLAY',':89')+'+0,0',
                '-c:v','libx264','-preset','ultrafast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(OUT/name)],
                stdin=subprocess.PIPE,stdout=subprocess.DEVNULL,stderr=open('/tmp/ik_ffmpeg_'+self.method+'.log','w'))
        QtCore.QTimer.singleShot(200 if self.pilot else 3500, self.prepare)

    def prepare(self):
        self.reset(); self.result=None; self.first_ms=None
        self.phase='TARGET '+str(self.index+1)+' / 3 • READY'
        QtCore.QTimer.singleShot(200 if self.pilot or self.warmup else 1500, self.search)

    def search(self):
        self.generation=self.latest.generation
        req=IKSearch(); req.target=fk(TARGET_JOINTS[self.index]); req.method=self.method
        req.collision_backend=BACKENDS[self.backend_index]; req.candidates=24; req.random_seed=42
        self.first_ms=None; self.result=None; self.active=True; self.phase='SOLVING • LIVE / REAL TIME'
        self.started=time.monotonic(); self.pub.publish(req)

    def preview(self,index):
        if self.result and index<len(self.result.solutions):
            msg=IKSelection(); msg.generation=self.result.generation; msg.index=index
            self.preview_pub.publish(msg)
            self.phase=f'PREVIEW {index+1} / {len(self.result.solutions)} • VALID CONFIGURATION'
            QtCore.QTimer.singleShot(1600,lambda:self.preview(index+1))
        else:
            self.next_target()

    def next_target(self):
        self.index+=1
        if self.index<3:
            self.prepare()
        else:
            self.backend_index += 1
            if self.backend_index < len(BACKENDS):
                self.index=0; self.rows=[]; self.prepare()
            else:
                self.backend_index=2; self.index=2; self.phase='3 TARGETS × 3 BACKENDS • COMPLETE'
                QtCore.QTimer.singleShot(100 if self.pilot else 5000,self.end_method)

    def end_method(self):
        if self.capture:
            self.capture.communicate(b'q\n',timeout=15)
            if self.capture.returncode: raise RuntimeError('ffmpeg failed')
            self.capture=None
            shorten(OUT / ('ipopt_ik_demo.mp4' if self.method == 'ipopt' else 'mdn_dls_ik_demo.mp4'))
        if self.method=='ipopt':
            self.method='learned'; self.begin_method()
        else:
            QtWidgets.QApplication.quit()

    def paintEvent(self,event):
        p=QtGui.QPainter(self); p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.fillRect(self.rect(),QtGui.QColor('#0a1220'))
        accent='#43d6e8' if self.method=='ipopt' else '#b399ff'
        def text(x,y,s,size=18,color='#e6edf6',bold=False):
            p.setPen(QtGui.QColor(color)); f=QtGui.QFont('DejaVu Sans',size);f.setBold(bold);p.setFont(f);p.drawText(x,y,s)
        def line(y):
            p.setPen(QtGui.QColor('#28354a'));p.drawLine(26,y,487,y)
        text(28,39,'INVERSE KINEMATICS  /  LIVE ROS 2 DEMO',15,accent,True)
        text(28,84,'IPOPT' if self.method=='ipopt' else 'MDN + DLS',29,'#ffffff',True)
        text(520,44,'ABB IRB 1300 + LINEAR TRACK • 7 DOF',20,'#ffffff',True)
        text(520,80,self.phase,16,accent,True)
        text(28,133,'CPU constrained optimization' if self.method=='ipopt' else 'CUDA proposals + CPU correction',15,accent)
        line(155)
        text(28,190,f'{BACKENDS[self.backend_index].upper()}  •  TARGET {self.index+1} / 3',17,'#ffffff',True)
        pos=fk(TARGET_JOINTS[self.index]).pose.position
        text(28,221,f'XYZ  {pos.x:.3f}   {pos.y:.3f}   {pos.z:.3f} m',15)
        text(28,250,'Full position + orientation target',13,'#9facbf')
        line(270)
        text(28,306,'FIRST VALID SOLUTION',13,'#9facbf',True)
        text(28,355,'—' if self.first_ms is None else f'{self.first_ms:,.2f} ms',31,accent,True)
        text(28,398,'TOTAL SEARCH',13,'#9facbf',True)
        total=self.result.elapsed_ms if self.result else 0
        if self.active: total=(time.monotonic()-self.started)*1000
        text(28,447,f'{total:,.2f} ms' if self.active or self.result else '—',31,'#ffffff',True)
        count=len(self.result.solutions) if self.result else 0
        checked=self.result.seeds_tried if self.result else 0
        text(28,487,f'{count} accepted  /  {checked} candidates checked',15)
        text(28,516,'Display timer while solving; node timing at completion.',10,'#9facbf')
        line(536)
        text(28,573,'MATCHED TARGET RESULTS',13,'#9facbf',True)
        text(28,605,'Target       First valid          Total search',13)
        for i,r in enumerate(self.rows):
            first='none' if r['first_valid_ms'] is None else f"{r['first_valid_ms']:.2f} ms"
            text(28,635+i*29,f"  {r['target']}            {first:>11}         {r['total_ms']:.2f} ms",12,accent)
        if self.result:
            text(28,719,f'Candidate preparation: {self.result.generation_ms:.3f} ms',11,'#9facbf')
        line(730)
        text(28,755,f'COLLISION CHECKS: {BACKENDS[self.backend_index].upper()} / CPU',13,accent,True)
        if self.result:
            text(28,782,f'Rejected: self {self.result.self_collision_rejections} / environment {self.result.environment_collision_rejections}',12)
            text(28,808,f'Check errors: {self.result.check_errors}  •  Accepted: {len(self.result.solutions)}',12)
        text(520,830,'Backends: FCL mesh  /  spheres  /  signed distance field (SDF)',14,accent)
        text(28,839,'Pose limits: 5 mm / 0.02 rad • up to 3 solutions',11)
        text(520,854,'Configuration previews only — no motion plan or hardware commands',14,'#9facbf')
        p.fillRect(0,870,1600,30,QtGui.QColor('#121e31'))
        text(28,891,'Core Ultra 9 290HX Plus  |  RTX 5080 Laptop GPU  |  Warmed runtime  |  Original-speed capture',11,'#9facbf')


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--pilot',action='store_true');parser.add_argument('--record',action='store_true');args=parser.parse_args()
    rclpy.init(); app=QtWidgets.QApplication([]); demo=Demo(args.pilot)
    try: app.exec_()
    finally:
        if demo.capture: demo.capture.communicate(b'q\n',timeout=15)
        demo.node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
