"""Keyboard-controlled MuJoCo field view and local ROS 2 simulation supervisor."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from copy import copy
import csv
from datetime import datetime
from math import asin, degrees
import os
from pathlib import Path
import re
import signal
import struct
import subprocess
import sys
from threading import Lock
import time

import glfw
import mujoco as mj
import numpy as np
from plot_telemetry import plot_telemetry
from map_frame import display_origin, odometry_prior, recording_start
from robot import (Field, STARTS, BODY_TO_IMU, OFFSET, HEIGHT, GROUND, RISE, LANDING,
                   WHEEL_GEOMETRY, WHEEL_RADII, chassis)

ROOT = Path(__file__).resolve().parents[2]
BUILD = ROOT/'build'
MAPS = {'ring': BUILD/'field/ring45_both/ros_reference.map',
        'ramps': BUILD/'field/ramps45/ros_reference.map'}
# Keyboard targets (m/s, rad/s). Keep a low gear for precise turns on L1.
SLOW, NORMAL, FAST_DRIVE = (.8, 1.), (1.6, 1.6), (3., 2.)
FAST = BUILD/'frontend/install/fast_lio/lib/fast_lio/fastlio_mapping'


def stop(procs, timeout=20):
    for proc in procs:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
    for proc in procs:
        try:
            proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


SWITCHES = {
    'local_icp_regularization': 'add a covariance floor to new local ICP factors',
    'btc_coarse_registration': 'retry failed loop registration with an independent BTC corner seed',
    'btc_adaptive_corners': 'supplement sparse BTC windows using a gravity-aligned projection',
    'btc_post_icp_inliers': 'recount BTC matches after reciprocal ICP and use distributed support',
    'loop_adaptive_covariance': 'reduce XY and yaw weight for loops with weak BTC support',
    'loop_long_baseline_guard': 'reduce coupled lateral and yaw weight on long loop baselines',
    'frontend_health': 'publish FAST-LIO2 diagnostics on /lixvo/frontend_health',
}


class Session:
    def __init__(self, output, map_name, blind, fusion, global_odom_source, map_start=None, switches=None):
        self.output = output
        self.map_name = map_name
        self.map_start = map_start
        self.map_path = None
        if map_name != 'online':
            self.map_path = MAPS.get(map_name, Path(map_name).expanduser()).resolve()
            if map_name not in MAPS and not self.map_start:
                self.map_start = recording_start(self.map_path)
            subprocess.run([BUILD/'lixvo_map', 'export', self.map_path, output/'prior.ply'], check=True)
        self.blind = blind
        self.fusion = fusion
        self.global_odom_source = global_odom_source
        self.switches = switches or {}
        self.workers = []
        self.log = (output/'session.log').open('a')
        self.rviz = None
        self.index = 0
        self.loop_count = 0
        self.loop_line = ''

    def spawn(self, cmd, **options):
        return subprocess.Popen(cmd, cwd=self.output, stderr=options.pop('stderr', self.log),
                                stdout=options.pop('stdout', self.log), **options)

    def read_node_log(self):
        if not self.workers:
            return
        self.node_buffer += self.node.stdout.read() or b''
        lines = self.node_buffer.split(b'\n')
        self.node_buffer = lines.pop()
        if self.node.poll() is not None and self.node_buffer:
            lines.append(self.node_buffer)
            self.node_buffer = b''
        for line in lines:
            text = line.decode(errors='replace')
            print(text, file=self.log, flush=True)
            print(text, flush=True)
            match = re.search(r'\bLOOP_SUCCESS from_node=(\d+) to_node=(\d+)', text)
            if match:
                self.loop_count += 1
                self.loop_line = f'Last  {match[1]} -> {match[2]}'

    def stop_workers(self):
        had_workers = bool(self.workers)
        stop(self.workers)
        self.read_node_log()
        self.workers.clear()
        if had_workers and hasattr(self, 'telemetry'):
            try:
                plot = plot_telemetry(self.telemetry)
                if plot:
                    print(f'Telemetry plot: {plot}', flush=True)
                    print(f'Telemetry plot: {plot}', file=self.log, flush=True)
            except (OSError, ValueError, KeyError, csv.Error) as exc:
                message = f'Could not generate telemetry plot for {self.telemetry}: {exc}'
                print(message, flush=True)
                print(message, file=self.log, flush=True)

    def start(self, start, *, rviz=True):
        self.stop_workers()
        self.ready = False
        self.status = {}
        self.buffer = b''
        self.node_buffer = b''
        self.loop_count = 0
        self.loop_line = ''
        self.index += 1
        self.started = time.monotonic()
        self.telemetry = self.output/f'run_{self.index:02}_{start}.csv'
        print('Telemetry:', self.telemetry, flush=True)
        print(f'--- {self.telemetry.stem} map={self.map_name} fusion={self.fusion} '
              f'global_odom={self.global_odom_source} ---',
              file=self.log, flush=True)
        if self.map_name == 'online':
            prior = ['-p', 'online_mapping:=true', '-p', 'save_on_exit:=true',
                     '-p', 'save_path:='+str(self.telemetry.with_suffix('.map')),
                     '-p', 'stable_map_path:='+str(self.telemetry.with_suffix('.stable.map'))]
            reference = '--online'
        else:
            prior = ['-p', 'load_map:='+str(self.map_path),
                     '-p', 'save_path:='+str(self.telemetry.with_suffix('.aligned.map')),
                     '-p', 'save_on_exit:=true']
            if not self.blind:
                prior += ['-p', 'map_from_odom_xyyaw_deg:='+str(odometry_prior(start, self.map_start))]
            reference = self.output/'prior.ply'
        sensors = ['-p', 'use_external_imu:='+str(self.fusion != 'lio').lower(),
                   '-p', 'use_wheels:='+str(self.fusion == 'wheels').lower()]
        for name, enabled in self.switches.items():
            sensors += ['-p', f'{name}:={str(enabled).lower()}']
        if self.fusion == 'wheels':
            sensors += ['-p', 'wheel_geometry:='+str(WHEEL_GEOMETRY.ravel().tolist()),
                        '-p', 'wheel_radii:='+str(WHEEL_RADII.tolist()),
                        '-p', f'imu_to_wheel_origin_m:=[{-OFFSET},0.0,{-HEIGHT}]']
        node = self.spawn([BUILD/'lixvo_node', '--ros-args', '--params-file',
                            ROOT/'config/indoor.yaml', *prior,
                            *sensors,
                            '-p', f'global_odom_source:={self.global_odom_source}',
                            '-p', 'lio_mount_rpy_deg:=[45.0,0.0,90.0]'],
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        self.workers.append(node)
        os.set_blocking(node.stdout.fileno(), False)
        self.node = node
        self.workers.append(self.spawn([FAST, '--ros-args', '--params-file', ROOT/'config/mid360_indoor.yaml',
                            '-p', 'mapping.extrinsic_est_en:=false', '-p', 'mapping.extrinsic_T:=[0.0,0.0,0.0]']))
        self.bridge = self.spawn(['/usr/bin/python3', ROOT/'tools/drive/bridge.py',
                                  reference, self.telemetry, self.fusion,
                                  *map(str, display_origin(self.map_start))],
                                 stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.workers.append(self.bridge)
        os.set_blocking(self.bridge.stdout.fileno(), False)
        if rviz:
            self.open_rviz()

    def open_rviz(self):
        if self.rviz is None:
            try:
                self.rviz = self.spawn(['rviz2', '-d', ROOT/'config/drive.rviz'])
            except OSError as exc:
                print(f'RViz2 launch failed: {exc}', file=self.log, flush=True)

    def poll(self):
        self.read_node_log()
        if self.rviz is not None and self.rviz.poll() is not None:
            print(f'RViz2 exited ({self.rviz.returncode})', file=self.log, flush=True)
            self.rviz = None
        if any(p.poll() is not None for p in self.workers):
            raise RuntimeError(f'ROS process exited, check {self.log.name}')
        if not self.ready and time.monotonic()-self.started > 22:
            raise RuntimeError(f'ROS discovery timed out, check {self.log.name}')
        self.buffer += self.bridge.stdout.read() or b''
        while b'\n' in self.buffer:
            line, self.buffer = self.buffer.split(b'\n', 1)
            fields = line.split()
            if fields == [b'READY']:
                self.ready = True
            if fields and fields[0] == b'POSE':
                self.status[int(fields[1])] = tuple(map(float, fields[2:]))

    def close(self):
        self.stop_workers()
        if self.rviz:
            stop([self.rviz])
        self.log.close()


def send_sweep(field, pipe, command, pose_callback=None):
    samples, points = field.sweep(command, pose_callback)
    pipe.write(struct.pack('<I', len(points))+samples.tobytes()+points.tobytes())
    pipe.flush()


class SweepWorker:
    """At most one scan in flight. Only the worker touches the live robot."""
    def __init__(self, field, pipe):
        self.field = field
        self.pipe = pipe
        self.robot = copy(field.robot)
        self.live_base = tuple(self.robot.base)
        self.pose_lock = Lock()
        self.frame = 0
        self.pending = None
        self.due = 0.
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='lidar-sweep')

    def send(self, command):
        send_sweep(self.field, self.pipe, command, self.update_live_pose)
        return copy(self.field.robot)

    def update_live_pose(self, base):
        with self.pose_lock:
            self.live_base = tuple(base)

    def poll(self):
        if self.pending is not None and self.pending.done():
            self.robot = self.pending.result()
            self.frame += 1
            self.pending = None

    def display_base(self):
        # The worker reports every 5 ms simulation step while it integrates a sweep.
        # This is display truth only and never enters FAST-LIO or the estimators.
        with self.pose_lock:
            return self.live_base

    def submit(self, command):
        now = time.monotonic()
        if self.pending is not None or now < self.due:
            return False
        self.pending = self.pool.submit(self.send, command)
        self.due = max(self.due+.1, now+.075)
        return True

    def close(self):
        self.pool.shutdown(wait=True)


class View:
    def __init__(self, field):
        if not glfw.init():
            raise RuntimeError('GLFW could not open the desktop display')
        self.window = glfw.create_window(930, 900, 'RC LIXVO  |  MuJoCo  |  Keyboard drive', None, None)
        if not self.window:
            raise RuntimeError('GLFW window creation failed')
        glfw.set_window_pos(self.window, 12, 70)
        glfw.make_context_current(self.window)
        glfw.swap_interval(1)
        self.model = field.model
        self.data = mj.MjData(self.model)
        mj.mj_forward(self.model, self.data)
        self.ctx = mj.MjrContext(field.model, mj.mjtFontScale.mjFONTSCALE_150)
        self.cam, self.opt = mj.MjvCamera(), mj.MjvOption()
        self.scene = mj.MjvScene(field.model, maxgeom=1200)
        self.cam.type = mj.mjtCamera.mjCAMERA_FREE
        self.cam.azimuth = 90
        self.follow = False
        self.zoom = 1.
        self.paused = False
        self.focused = glfw.get_window_attrib(self.window, glfw.FOCUSED)
        self.pressed = set()
        self.reopen = False
        self.reset = None
        self.start = None
        self.trail = []
        glfw.set_key_callback(self.window, self.key)
        glfw.set_scroll_callback(self.window, self.scroll)
        glfw.set_window_focus_callback(self.window, self.focus)

    def key(self, window, key, scancode, action, mods):
        if action != glfw.PRESS:
            return
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        elif key == glfw.KEY_C:
            self.follow = not self.follow
            self.zoom = 1.
        elif key == glfw.KEY_P:
            self.paused = not self.paused
            self.pressed.clear()
        elif key == glfw.KEY_V:
            self.reopen = True
        elif key == glfw.KEY_R:
            self.reset = self.start
        elif glfw.KEY_1 <= key <= glfw.KEY_6:
            self.reset = list(STARTS)[key-glfw.KEY_1]
        elif self.focused and not self.paused:
            # Keep taps shorter than the 100 ms scan interval for one command.
            self.pressed.add(key)

    def focus(self, window, focused):
        self.focused = focused
        self.pressed.clear()

    def scroll(self, window, dx, dy):
        self.zoom = min(2., max(.28, self.zoom*.91**dy))

    def command(self):
        def held(*keys):
            return int(any(k in self.pressed or glfw.get_key(self.window, k) == glfw.PRESS for k in keys))
        speed, yaw_rate = NORMAL
        if held(glfw.KEY_LEFT_CONTROL, glfw.KEY_RIGHT_CONTROL):
            speed, yaw_rate = SLOW
        elif held(glfw.KEY_LEFT_SHIFT, glfw.KEY_RIGHT_SHIFT):
            speed, yaw_rate = FAST_DRIVE
        return (speed*(held(glfw.KEY_W, glfw.KEY_UP)-held(glfw.KEY_S, glfw.KEY_DOWN)),
                yaw_rate*(held(glfw.KEY_A, glfw.KEY_LEFT)-held(glfw.KEY_D, glfw.KEY_RIGHT)),
                held(glfw.KEY_SPACE))

    def geom(self, kind, size, pos, mat, rgba):
        g = self.scene.geoms[self.scene.ngeom]
        mj.mjv_initGeom(g, kind, np.asarray(size, float), np.asarray(pos, float), mat.ravel(),
                        np.asarray(rgba, np.float32))
        self.scene.ngeom += 1
        return g

    def draw(self, sweeps, session, state):
        w, h = glfw.get_framebuffer_size(self.window)
        if not w or not h:
            return
        rect = mj.MjrRect(0, 0, w, h)
        robot = sweeps.robot
        pose = sweeps.display_base()
        x, y, yaw = pose
        base, rot = chassis(pose)
        self.cam.lookat[:] = [x, y, base[2]+.3] if self.follow else [0., 0., .12]
        self.cam.distance = (5.5 if self.follow else 18.0)*self.zoom
        self.cam.elevation = -52 if self.follow else -84
        self.cam.azimuth = degrees(yaw) if self.follow else 90.
        mj.mjv_updateScene(self.model, self.data, self.opt, None, self.cam,
                           mj.mjtCatBit.mjCAT_ALL, self.scene)
        green, dark, amber = (0.,.9,.65,1.), (.03,.11,.18,1.), (1.,.5,.04,1.)
        box, cyl = mj.mjtGeom.mjGEOM_BOX, mj.mjtGeom.mjGEOM_CYLINDER
        self.geom(box, [.2,.2,.14], base+rot@[0,0,.165], rot, dark)
        self.geom(box, [.19,.18,.028], base+rot@[0,0,.325], rot, green)
        self.geom(box, [.045,.15,.03], base+rot@[.16,0,.38], rot, amber)
        self.geom(cyl, [.024,.34,0], base+rot@[OFFSET,0,.68], rot, dark)
        self.geom(cyl, [.069,.045,0], base+rot@[OFFSET,0,HEIGHT], rot@BODY_TO_IMU.T, amber)
        if not self.trail or np.linalg.norm(base-self.trail[-1]) > .10:
            self.trail.append(base)
            self.trail = self.trail[-360:]
        for a, b in zip(self.trail, self.trail[1:]):
            g = self.geom(box, [.01]*3, a, rot, green)
            mj.mjv_connector(g, mj.mjtGeom.mjGEOM_LINE, 3., a+[0,0,.05], b+[0,0,.05])
        arrow = self.geom(box, [.1]*3, base, rot, amber)
        mj.mjv_connector(arrow, mj.mjtGeom.mjGEOM_ARROW, .05, base+rot@[0,0,.6], base+rot@[.73,0,.6])
        mj.mjr_render(rect, self.scene, self.ctx)
        def text(pos, msg):
            mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL, pos, rect, msg, '', self.ctx)
        Grid = mj.mjtGridPos
        text(Grid.mjGRID_TOPLEFT, f'RC  /  MID-360   +45 deg      {self.start.upper()}\n{state}\n'
             f'{sweeps.frame/10:5.1f} s    {robot.distance:.2f} m    {robot.v:+.2f} m/s    {degrees(robot.w):+.0f} deg/s\n'
             f'Rise {base[2]-GROUND:.3f} m    Nose {degrees(asin(rot[2,0])):+.1f} deg')
        stats = ['ONLINE MAPPING' if session.map_name == 'online' else
                 Path(session.map_name).stem.upper()+('   BLIND START' if session.blind else '   ODOM AID')]
        if session.map_path:
            stats.append('RELOCALIZED' if 2 in session.status else 'RELOCALIZING')
        stats.append({'lio': 'FAST-LIO2', 'eskf': 'ESKF   G365',
                      'wheels': 'ESKF   G365 + 3 ENC'}[session.fusion])
        stats.append(f'LOOP SUCCESS  {session.loop_count}')
        if session.loop_line:
            stats.append(session.loop_line)
        for i, name in [(1, 'ODOM'), (2, 'GLOBAL'), (3, 'LOCAL OPT')]:
            if i in session.status:
                t, e, a, dz, nose = session.status[i]
                stats.append(f'{name}  XY {100*e:.1f} cm   Yaw {a:+.1f} deg\n'
                             f'    dZ {100*dz:+.1f} cm   Nose {nose:+.1f} deg'
                             if sweeps.frame*.1-t < .8 else name+'   STALE')
            else:
                stats.append(name+('   WARMUP' if i == 1 else '   SEARCHING'))
        if session.rviz is None:
            stats.append('RViz offline    V to reopen')
        text(Grid.mjGRID_TOPRIGHT, '\n'.join(stats))
        text(Grid.mjGRID_BOTTOMLEFT, 'W/S  Drive    A/D  Turn    Shift  Fast    Ctrl  Slow    Space  Brake\n'
             'P  Pause / resume      C  Camera      R  Restart      Esc  Quit\n'
             '1-4  Ring     5  Red ramp     6  Blue ramp     V  RViz')
        glfw.swap_buffers(self.window)

    def close(self):
        self.ctx.free()
        glfw.destroy_window(self.window)
        glfw.terminate()


def check_ramp_localization(path, end):
    # Score the full trajectory, including any transient wrong-side fixes.
    with path.open() as stream:
        rows = [row for row in csv.DictReader(stream) if row['source'] == 'global']
    if not rows:
        raise RuntimeError('No global localization during the ramp test')
    t, xy, yaw, dz = np.array([[float(row[k]) for k in ('t_s', 'xy_m', 'yaw_deg', 'z_error_m')]
                               for row in rows]).T
    print(f'Global first {t[0]:.2f}s, XY RMSE {np.sqrt(np.mean(xy**2)):.3f}m, '
          f'max XY {max(xy):.3f}m, yaw {max(abs(yaw)):.2f}deg, Z {max(abs(dz)):.3f}m')
    if not np.isfinite([t, xy, yaw, dz]).all() or t[0] > 9 or end-t[-1] > .6 or max(np.diff(t), default=0) > .6:
        raise RuntimeError('Missing or delayed global poses while climbing')
    if max(xy) > .35 or max(abs(yaw)) > 10 or max(abs(dz)) > .2:
        raise RuntimeError('Global localization outside ramp tolerances')


def run_headless(root, session, start, commands):
    try:
        field = Field(root, start, manual=True, eskf=session.fusion != 'lio')
        session.start(start, rviz=False)
        while not session.ready:
            session.poll()
            time.sleep(.01)
        for count, command in commands:
            for _ in range(count):
                session.poll()
                send_sweep(field, session.bridge.stdin, command)
                time.sleep(.08)
        end = field.frame * .1
        deadline = time.monotonic() + 3.
        outputs = (1, 2) if session.fusion == 'lio' else (1, 2, 3)
        while min(session.status.get(i, (0.,))[0] for i in outputs) < end-.25:
            session.poll()
            if time.monotonic() > deadline:
                raise RuntimeError(f'Missing final pose, check {session.log.name}')
            time.sleep(.01)
    finally:
        session.close()
    return end


def check_contact(root, output, switches=None):
    """Drive into the east corner, turn, reverse and stop without opening a GUI."""
    session = Session(output, 'online', False, 'eskf', 'local_opt', switches=switches)
    commands = [(15, (0., 0., False)), (28, (3., 0., False)), (10, (3., -2., False)),
                (5, (0., 0., True)), (35, (-3., 0., False)), (11, (0., 2., False)),
                (32, (3., 0., False)), (15, (0., 0., True))]
    run_headless(root, session, 'east', commands)
    with session.telemetry.open() as stream:
        rows = list(csv.DictReader(stream))
    for source in ('local', 'local_opt', 'global'):
        data = [(float(r['t_s']), float(r['xy_m'])) for r in rows if r['source'] == source]
        if not data or not np.isfinite(data).all():
            raise RuntimeError(f'Invalid {source} telemetry')
        t, xy = np.array(data).T
        print(f'{source} peak XY error {xy.max():.3f} m')
        if t[0] > 2. or np.diff(t).max(initial=0.) > .3 or xy.max() > .30:
            raise RuntimeError(f'{source} lost tracking during contact test')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--start', choices=STARTS, default='east')
    parser.add_argument('--root', type=Path, default=Path.home()/'lidar_and_robot')
    checks = parser.add_mutually_exclusive_group()
    checks.add_argument('--check', action='store_true', help='short scripted smoke test then exit')
    checks.add_argument('--check-contact', action='store_true',
                        help='headless east corner regression with online mapping, ESKF and Local Opt')
    checks.add_argument('--check-relocalization', action='store_true',
                        help='test global alignment and tracking against the selected map without a GUI')
    parser.add_argument('--map', default='ring', metavar='ring|ramps|online|FILE.map',
                        help='load a prior survey or drive snapshot, or start a new online map')
    parser.add_argument('--map-start', choices=STARTS,
                        help='recording zone for a renamed snapshot, independent of --start')
    parser.add_argument('--blind', action='store_true', help='omit the odometry origin for cold start')
    parser.add_argument('--fusion', choices=('lio', 'eskf', 'wheels'), default='eskf',
                        help='FAST-LIO2 alone, ESKF with simulated G365, or ESKF with G365 and encoders')
    parser.add_argument('--global-odom', choices=('eskf', 'local_opt'), default=None,
                        help='global graph odometry (default: local_opt with IMU fusion, eskf with lio)')
    for name, help_text in SWITCHES.items():
        parser.add_argument('--'+name.replace('_', '-'), action=argparse.BooleanOptionalAction,
                            default=None, help=help_text)
    args = parser.parse_args()
    if args.global_odom is None:
        args.global_odom = 'eskf' if args.fusion == 'lio' else 'local_opt'
    switches = {k: getattr(args, k) for k in SWITCHES if getattr(args, k) is not None}
    if args.check_relocalization and args.map == 'online':
        parser.error('--check-relocalization requires an existing map')
    if args.global_odom == 'local_opt' and args.fusion == 'lio':
        parser.error('--global-odom local_opt requires --fusion eskf or wheels')
    output = BUILD/'drive'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    output.mkdir(parents=True)
    os.environ['ROS_LOG_DIR'] = str(output/'ros')
    if args.check_contact:
        return check_contact(args.root, output, switches)
    if args.map_start and (args.map in MAPS or args.map == 'online'):
        parser.error('--map-start applies only to a drive snapshot')
    try:
        session = Session(output, args.map, args.blind, args.fusion, args.global_odom,
                          args.map_start, switches)
    except (ValueError, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))
    if args.check_relocalization:
        commands = [(25, (0., 0., False)), (43, (.8, 0., False)), (10, (0., 0., True)),
                    (40, (-.8, 0., False)), (12, (0., 0., True))]
        end = run_headless(args.root, session, args.start, commands)
        if not session.loop_count:
            raise RuntimeError('No verified cross-session constraint')
        return check_ramp_localization(session.telemetry, end)
    view = sweeps = None
    try:
        field = Field(args.root, args.start, manual=not args.check, eskf=args.fusion != 'lio')
        view = View(field)
        view.start = args.start
        view.follow = args.start in ('red', 'blue')
        session.start(args.start)
        sweeps = SweepWorker(field, session.bridge.stdin)
        moving = False
        while not glfw.window_should_close(view.window):
            glfw.poll_events()
            session.poll()
            sweeps.poll()
            if view.reopen:
                session.open_rviz()
                view.reopen = False
            if view.reset:
                view.start, view.reset = view.reset, None
                view.follow = view.start in ('red', 'blue')
                view.zoom = 1.
                view.trail.clear()
                view.paused = moving = False
                view.pressed.clear()
                session.start(view.start)
                sweeps.close()
                field = Field(args.root, view.start, manual=not args.check, eskf=args.fusion != 'lio')
                sweeps = SweepWorker(field, session.bridge.stdin)
            frame = sweeps.frame
            command = view.command()
            ramp_test = args.check and view.start in ('red', 'blue')
            revisit_test = args.check and args.map == 'online' and view.start == 'east'
            if args.check:
                if session.rviz is None or time.monotonic()-session.started > 30:
                    raise RuntimeError(f'RViz2 exited or smoke test timed out, check {session.log.name}')
                command = (.8 if frame < 52 else 0., .7 if 47 <= frame < 60 else 0., False)
                if revisit_test:
                    # Return along the same corridor after the 8 s exclusion interval.
                    command = (.8 if frame < 65 else -.8 if 88 <= frame < 133 else 0., 0., False)
                if ramp_test:
                    turn = 1. if view.start == 'red' else -1.
                    command = (.8 if frame < 100 or 124 <= frame < 138 else 0.,
                               turn if 102 <= frame < 118 else 0., False)
            active = False
            if not session.ready:
                state = 'Starting ROS 2 ...'
                view.pressed.clear()
            elif frame < 20:
                state = 'IMU initialization  /  hold still'
                active = True
                view.pressed.clear()
                command = (0., 0., False)
            elif not args.check and not view.focused:
                state = 'Click MuJoCo to drive'
            elif not args.check and view.paused:
                state = 'PAUSED    Press P to resume'
            elif not moving and not any(command[:2]):
                state = 'READY    Hold W to climb' if view.start in ('red','blue') else 'READY    Hold W to start'
                view.pressed.clear()
            else:
                active = moving = True
                x, y, _ = sweeps.robot.base
                if sweeps.robot.blocked:
                    state = 'BOUNDARY    Reverse or turn'
                elif 3. <= abs(x) <= 4. and abs(y-LANDING) < .12:
                    state = 'LANDING    Turn '+('left (A)' if x < 0 else 'right (D)')+' to L1'
                elif abs(x) < 3. and abs(y) < 3.:
                    state = 'L1 PLATFORM'
                elif 3. <= abs(x) <= 4. and -.8 <= y <= 2.7:
                    state = 'RAMP'
                else:
                    state = 'DRIVING'
            if active and sweeps.submit(command):
                view.pressed.clear()
            if session.ready and frame >= 20 and 1 not in session.status and time.monotonic()-session.started > 12:
                raise RuntimeError(f'No FAST-LIO odometry, check {session.log.name}')
            view.draw(sweeps, session, state)
            if args.check and frame >= (158 if revisit_test else 148 if ramp_test else 76):
                print('Smoke test', sweeps.robot.base, session.status, 'loops', session.loop_count)
                if 1 not in session.status or session.status[1][0] < frame*.1-.6:
                    raise RuntimeError('Missing odometry')
                if args.fusion != 'lio':
                    with session.telemetry.open() as stream:
                        local = [r for r in csv.DictReader(stream) if r['source'] == 'local']
                    stamps = np.array([float(r['t_s']) for r in local])
                    velocity = np.array([float(r['vx_m_s']) for r in local])
                    print(f'ESKF {len(local)} samples, max vx={velocity.max():.3f} m/s')
                    if (len(stamps) < (frame-15)*20 or np.any(np.diff(stamps) <= 0)
                            or not np.isfinite(velocity).all() or velocity.max() < .4):
                        raise RuntimeError('Invalid ESKF timestamps, output rate or body velocity')
                if (revisit_test or (args.map == 'ring' and view.start == 'east' and not args.blind)) and not session.loop_count:
                    raise RuntimeError('No confirmed loop during the east test')
                if ramp_test:
                    base, _ = chassis(sweeps.robot.base)
                    if abs(base[0]) >= 2.7 or abs(base[2]-GROUND-RISE) > .001:
                        raise RuntimeError('Failed to reach L1 through the ramp landing')
                    if not args.blind:
                        check_ramp_localization(session.telemetry, frame*.1)
                break
            glfw.wait_events_timeout(.018 if active else .08)
    finally:
        # Stop the bridge first so even a blocked pipe write gets released.
        session.close()
        if sweeps:
            sweeps.close()
        if view:
            view.close()


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    try:
        main()
    except KeyboardInterrupt:
        pass
