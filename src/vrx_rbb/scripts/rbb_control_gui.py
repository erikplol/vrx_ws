#!/usr/bin/env python3
"""Control panel for the RBB: thrust, steering and PTZ, with live feedback.

Publishes the same std_msgs/Float64 commands as `ros2 topic pub`:
  /rbb/thrusters/main/thrust  [N]    -2500 ... 6000
  /rbb/thrusters/main/steer   [rad]  +-60 deg, positive = port
  /rbb/ptz/pan/cmd            [rad]  positive = left
  /rbb/ptz/tilt/cmd           [rad]  +-90 deg, positive = up

Every slider is laid out the way the boat moves: drag left to turn or look
left, up for more thrust or to look up. Commands are sent on every change
and repeated at 5 Hz, so a sim started after the panel still gets them.
Gazebo latches commands, so closing the panel sends thrust 0 and steer 0.

Keys: W/S thrust, A/D steer, Space stop, arrows pan/tilt, H PTZ home.
Plain Tk (no OpenGL), so closing it cannot trip the NVIDIA Xorg crash.
"""
import math
import tkinter as tk
from tkinter import ttk

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

THRUST_MIN, THRUST_MAX = -2500.0, 6000.0   # N, model.sdf Thruster limits
STEER_MAX = 60.0                           # deg
PAN_MAX = 180.0                            # deg (the joint is continuous)
TILT_MAX = 90.0                            # deg
REPEAT_MS = 200
MS_TO_KN = 1.0 / 0.514444


class RbbControl(Node):
    def __init__(self):
        super().__init__('rbb_control_gui')
        self.pubs = {k: self.create_publisher(Float64, t, 10) for k, t in (
            ('thrust', '/rbb/thrusters/main/thrust'),
            ('steer', '/rbb/thrusters/main/steer'),
            ('pan', '/rbb/ptz/pan/cmd'),
            ('tilt', '/rbb/ptz/tilt/cmd'))}
        self.joints = {}
        self.odom = None
        self.create_subscription(JointState, '/rbb/joint_states', self._on_joints, 10)
        self.create_subscription(
            Odometry, '/rbb/sensors/position/ground_truth_odometry', self._on_odom, 10)

    def _on_joints(self, msg):
        for i, name in enumerate(msg.name):
            pos = msg.position[i] if i < len(msg.position) else float('nan')
            vel = msg.velocity[i] if i < len(msg.velocity) else float('nan')
            self.joints[name] = (pos, vel)

    def _on_odom(self, msg):
        self.odom = msg

    def send(self, key, value):
        self.pubs[key].publish(Float64(data=float(value)))


class Panel:
    def __init__(self, root, node):
        self.root, self.node = root, node
        root.title('RBB control')
        root.resizable(False, False)
        root.protocol('WM_DELETE_WINDOW', self.close)

        self.thrust = tk.DoubleVar(value=0.0)
        self.steer = tk.DoubleVar(value=0.0)   # deg
        self.pan = tk.DoubleVar(value=0.0)     # deg
        self.tilt = tk.DoubleVar(value=0.0)    # deg
        self.repeat = tk.BooleanVar(value=True)

        pad = dict(padx=8, pady=6)
        boat = ttk.LabelFrame(root, text='Boat')
        boat.grid(row=0, column=0, sticky='nsew', **pad)
        ptz = ttk.LabelFrame(root, text='PTZ camera')
        ptz.grid(row=0, column=1, sticky='nsew', **pad)
        fb = ttk.LabelFrame(root, text='Feedback (actual)')
        fb.grid(row=1, column=0, columnspan=2, sticky='ew', **pad)

        # ---- boat: thrust (vertical, up = ahead) + steering (left = port)
        ttk.Label(boat, text='Thrust').grid(row=0, column=0)
        tk.Scale(boat, variable=self.thrust, from_=THRUST_MAX, to=THRUST_MIN,
                 resolution=100, length=220, showvalue=False, takefocus=0,
                 command=lambda _: self.changed('thrust')).grid(row=1, column=0, rowspan=4)
        self.thrust_lbl = ttk.Label(boat, width=18)
        self.thrust_lbl.grid(row=1, column=1, sticky='w')
        ttk.Button(boat, text='Thrust 0', takefocus=0,
                   command=lambda: self.set('thrust', 0)).grid(row=2, column=1, sticky='w')

        ttk.Label(boat, text='Steering  (port ◀  ▶ starboard)').grid(
            row=5, column=0, columnspan=2, pady=(10, 0))
        tk.Scale(boat, variable=self.steer, from_=STEER_MAX, to=-STEER_MAX,
                 orient='horizontal', resolution=1, length=260, showvalue=False,
                 takefocus=0, command=lambda _: self.changed('steer')).grid(
            row=6, column=0, columnspan=2)
        self.steer_lbl = ttk.Label(boat)
        self.steer_lbl.grid(row=7, column=0, columnspan=2)
        ttk.Button(boat, text='Centre', takefocus=0,
                   command=lambda: self.set('steer', 0)).grid(row=8, column=0, columnspan=2)
        tk.Button(boat, text='STOP  (Space)', bg='#c0392b', fg='white',
                  activebackground='#e74c3c', font=('TkDefaultFont', 11, 'bold'),
                  takefocus=0, command=self.stop).grid(
            row=9, column=0, columnspan=2, sticky='ew', pady=(10, 0))

        # ---- PTZ: pan (left = left) + tilt (up = up) + presets
        ttk.Label(ptz, text='Tilt').grid(row=0, column=0)
        tk.Scale(ptz, variable=self.tilt, from_=TILT_MAX, to=-TILT_MAX,
                 resolution=1, length=220, showvalue=False, takefocus=0,
                 command=lambda _: self.changed('tilt')).grid(row=1, column=0, rowspan=6)
        self.tilt_lbl = ttk.Label(ptz, width=14)
        self.tilt_lbl.grid(row=1, column=1, columnspan=2, sticky='w')

        presets = (('Front', 0, 0), ('Left', 90, 0), ('Right', -90, 0),
                   ('Back', 180, 0), ('Down', 0, -45), ('Horizon', None, 0))
        for i, (name, p, t) in enumerate(presets):
            ttk.Button(ptz, text=name, width=8, takefocus=0,
                       command=lambda p=p, t=t: self.preset(p, t)).grid(
                row=2 + i // 2, column=1 + i % 2, padx=2, pady=2)

        ttk.Label(ptz, text='Pan  (left ◀  ▶ right)').grid(
            row=7, column=0, columnspan=3, pady=(10, 0))
        tk.Scale(ptz, variable=self.pan, from_=PAN_MAX, to=-PAN_MAX,
                 orient='horizontal', resolution=1, length=260, showvalue=False,
                 takefocus=0, command=lambda _: self.changed('pan')).grid(
            row=8, column=0, columnspan=3)
        self.pan_lbl = ttk.Label(ptz)
        self.pan_lbl.grid(row=9, column=0, columnspan=3)
        ttk.Button(ptz, text='Home  (H)', takefocus=0,
                   command=lambda: self.preset(0, 0)).grid(row=10, column=0, columnspan=3)

        # ---- feedback
        self.fb = {}
        for i, (key, title) in enumerate((
                ('speed', 'Speed'), ('heading', 'Heading'), ('steer', 'Steer'),
                ('prop', 'Propeller'), ('pan', 'Pan'), ('tilt', 'Tilt'))):
            ttk.Label(fb, text=title + ':').grid(row=i // 3, column=2 * (i % 3), sticky='e', padx=(8, 2))
            self.fb[key] = ttk.Label(fb, text='—', width=13, font='TkFixedFont')
            self.fb[key].grid(row=i // 3, column=2 * (i % 3) + 1, sticky='w')
        ttk.Checkbutton(fb, text='Repeat commands at 5 Hz', variable=self.repeat,
                        takefocus=0).grid(row=2, column=0, columnspan=4, sticky='w', pady=(4, 0))
        ttk.Label(fb, text='W/S thrust · A/D steer · Space stop · arrows PTZ · H home',
                  foreground='#555').grid(row=3, column=0, columnspan=6, sticky='w')

        # ---- keys
        for keys, fn in (
                (('w', 'W'), lambda: self.nudge('thrust', 500)),
                (('s', 'S'), lambda: self.nudge('thrust', -500)),
                (('a', 'A'), lambda: self.nudge('steer', 10)),
                (('d', 'D'), lambda: self.nudge('steer', -10)),
                (('space',), self.stop),
                (('Left',), lambda: self.nudge('pan', 10)),
                (('Right',), lambda: self.nudge('pan', -10)),
                (('Up',), lambda: self.nudge('tilt', 5)),
                (('Down',), lambda: self.nudge('tilt', -5)),
                (('h', 'H'), lambda: self.preset(0, 0))):
            for k in keys:
                root.bind(f'<{k}>' if len(k) > 1 else k, lambda _e, fn=fn: fn())

        self.refresh_labels()
        root.after(20, self.spin)
        root.after(REPEAT_MS, self.repeat_all)
        root.after(250, self.update_feedback)

    # ---- commands
    def var(self, key):
        return {'thrust': self.thrust, 'steer': self.steer,
                'pan': self.pan, 'tilt': self.tilt}[key]

    def publish(self, key):
        v = self.var(key).get()
        self.node.send(key, v if key == 'thrust' else math.radians(v))

    def changed(self, key):
        self.publish(key)
        self.refresh_labels()

    def set(self, key, value):
        lim = {'thrust': (THRUST_MIN, THRUST_MAX), 'steer': (-STEER_MAX, STEER_MAX),
               'pan': (-PAN_MAX, PAN_MAX), 'tilt': (-TILT_MAX, TILT_MAX)}[key]
        self.var(key).set(min(max(value, lim[0]), lim[1]))
        self.changed(key)

    def nudge(self, key, step):
        self.set(key, self.var(key).get() + step)

    def stop(self):
        self.set('thrust', 0)
        self.set('steer', 0)

    def preset(self, pan, tilt):
        if pan is not None:
            self.set('pan', pan)
        self.set('tilt', tilt)

    def repeat_all(self):
        if self.repeat.get():
            for key in ('thrust', 'steer', 'pan', 'tilt'):
                self.publish(key)
        self.root.after(REPEAT_MS, self.repeat_all)

    def close(self):
        self.node.send('thrust', 0.0)
        self.node.send('steer', 0.0)
        self.root.destroy()

    # ---- display
    def refresh_labels(self):
        t = self.thrust.get()
        pct = 100 * t / (THRUST_MAX if t >= 0 else -THRUST_MIN)
        self.thrust_lbl.config(text=f'{t:+.0f} N  ({pct:+.0f}%)\n'
                                    + ('ahead' if t > 0 else 'astern' if t < 0 else 'neutral'))
        s = self.steer.get()
        self.steer_lbl.config(text=f'{abs(s):.0f}° ' + ('port' if s > 0 else 'starboard' if s < 0 else 'centre'))
        p = self.pan.get()
        self.pan_lbl.config(text=f'{abs(p):.0f}° ' + ('left' if p > 0 else 'right' if p < 0 else 'ahead'))
        self.tilt_lbl.config(text=f'{self.tilt.get():+.0f}°')

    def spin(self):
        for _ in range(50):
            rclpy.spin_once(self.node, timeout_sec=0.0)
        self.root.after(20, self.spin)

    def update_feedback(self):
        j, o = self.node.joints, self.node.odom
        deg = lambda n: f'{math.degrees(j[n][0]):+7.1f}°' if n in j else '—'
        self.fb['steer'].config(text=deg('engine_steer_joint'))
        self.fb['pan'].config(text=deg('ptz_pan_joint'))
        self.fb['tilt'].config(text=deg('ptz_tilt_joint'))
        if 'propeller_joint' in j:
            rpm = j['propeller_joint'][1] * 60 / (2 * math.pi)
            self.fb['prop'].config(text=f'{rpm:+7.0f} rpm' if math.isfinite(rpm) else '—')
        if o is not None:
            v = o.twist.twist.linear
            self.fb['speed'].config(text=f'{math.hypot(v.x, v.y) * MS_TO_KN:6.1f} kn')
            q = o.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            # odom is ENU (yaw 0 = east, CCW); show it as a compass heading.
            self.fb['heading'].config(text=f'{(90 - math.degrees(yaw)) % 360:6.1f}° T')
        self.root.after(250, self.update_feedback)


def main():
    rclpy.init()
    node = RbbControl()
    root = tk.Tk()
    Panel(root, node)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        node.send('thrust', 0.0)
        node.send('steer', 0.0)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
