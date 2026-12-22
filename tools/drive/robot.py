"""Terrain-following RC chassis and raw, tilted MID-360 sweeps."""
from math import atan2, cos, hypot, sin, pi, sqrt
import numpy as np

DT = .005
GROUND = .025
HEIGHT = 1.0  # above chassis contact plane, along body Z
OFFSET = .15
RISE, TOE, CREST = .60, 2.70, -.80
GRADE = RISE/(TOE-CREST)
LANDING = -1.30
# Body centre, yaw. The sensor is ahead of this point.
STARTS = {'east': (4.79, 0., pi/2), 'north': (0., 3.60, pi),
          'west': (-4.42, 0., pi/2), 'south': (0., -5.16, pi),
          'red': (-3.50, 4.25, -pi/2), 'blue': (3.50, 4.25, -pi/2)}
C = 2**-.5
BODY_TO_IMU = np.array([[0., 1., 0.], [-C, 0., C], [C, 0., C]])
# Two longitudinal encoders and one lateral encoder. Simulation geometry only.
WHEEL_GEOMETRY = np.array([[1., 0., -.16], [1., 0., .16], [0., 1., 0.]])
WHEEL_RADII = np.full(3, .03)


def knee(d):
    """Smooth positive part and derivative across the 40 cm chassis footprint."""
    if d <= -.2:
        return 0., 0.
    if d >= .2:
        return d, 1.
    u = (d+.2)/.4
    return .4*u**3*(1.-.5*u), u*u*(3.-2*u)


def terrain(x, y):
    # Only evaluated at admissible centres. L1 can be entered through either landing.
    if abs(x) < 3. and abs(y) < 3.:
        return GROUND+RISE, 0.
    if not 3. <= abs(x) <= 4. or y < -1.8:
        return GROUND, 0.
    lo, dlo = knee(TOE-y)
    hi, dhi = knee(CREST-y)
    return GROUND+GRADE*(lo-hi), -GRADE*(dlo-dhi)


def chassis(base):
    x, y, a = base
    z, slope = terrain(x, y)
    # Preserve horizontal heading and put the body Z axis along the terrain normal.
    c, s = cos(a), sin(a)
    forward = np.array([c, s, slope*s])/hypot(1., slope*s)
    up = np.array([0., -slope, 1.])/hypot(1., slope)
    return np.array([x, y, z]), np.column_stack((forward, np.cross(up, forward), up))


def sensor(base):
    centre, rot = chassis(base)
    return centre+rot @ [OFFSET, 0., HEIGHT], rot


def approach(value, target, limit):
    return value + max(-limit, min(limit, target-value))


class Robot:
    def __init__(self, start, blocks, manual=False):
        self.base = STARTS[start]
        self.v = self.w = 0.
        self.blocks = blocks
        self.blocked = False
        self.distance = 0.
        self.reserve_turn = manual
        # Preserve the recorded survey and scripted localization test profiles.
        self.accel, self.braking, self.turn_accel = (3.5, 8., 6.) if manual else (1.5, 4.5, 3.5)

    def free(self, x, y, yaw):
        # Project the oriented 40 cm square onto field axes (conservative at corners).
        r = .2*(abs(cos(yaw))+abs(sin(yaw)))
        if max(abs(x), abs(y))+r >= 5.50:
            return False
        ax = abs(x)
        # The visible side rails have openings at the 1 m transfer platforms.
        # The invisible MJCF boxes span these openings, so use the mesh limits.
        if 3+r <= ax <= 4-r and y >= -1.8+r:
            return True
        if abs(y-LANDING) <= .5-r and 2.5 <= ax <= 4-r:
            return True
        if ax <= 2.95-r and abs(y) <= 2.95-r:
            return not ((ax < 1.5+r and abs(y) < 1.5+r) or
                        (ax < 1.8+r and abs(y) < .5+r))
        if (ax < 3+r and abs(y) < 3+r) or (ax < 4+r and abs(y) < TOE+r):
            return False
        if abs(x) < .135+r and abs(y-4.25) < .135+r:
            return False
        return all(abs(x-bx) >= r+.1 or abs(y-by) >= r+.1 for bx, by in self.blocks)

    @staticmethod
    def advance(base, v0, w0, v, w):
        x, y, yaw = base
        ds, da = DT*(v0+v)/2, DT*(w0+w)/2
        a = yaw+da/2
        ds_xy = ds/hypot(1., terrain(x, y)[1]*sin(a))
        return x+ds_xy*cos(a), y+ds_xy*sin(a), yaw+da

    def can_stop(self, base, v, w):
        # Test the whole braking arc, including rotation of the square footprint.
        # The same discrete steps are available as a fallback at the next tick.
        while self.free(*base):
            if v == w == 0.:
                # At the stop, allow a manual driver to turn either way in place.
                return not self.reserve_turn or self.free(base[0], base[1], pi/4)
            nv = approach(v, 0., DT*self.braking)
            nw = approach(w, 0., DT*8.)
            base = self.advance(base, v, w, nv, nw)
            v, w = nv, nw
        return False

    def step(self, command):
        forward, turn, brake = command
        x, y, yaw = self.base
        # Leave enough room to rotate on the landing without rolling down the stairs.
        if 3. <= abs(x) <= 4. and -1.8 < y < TOE and sin(yaw)*forward < 0:
            limit = sqrt(2*self.accel*max(0., y-LANDING))
            if abs(sin(yaw)) > .15:
                forward = approach(0., forward, limit/abs(sin(yaw)))
        v = approach(self.v, 0. if brake else forward, DT*(self.braking if brake else self.accel))
        w = approach(self.w, 0. if brake else turn, DT*(8. if brake else self.turn_accel))
        stop_v = approach(self.v, 0., DT*self.braking)
        stop_w = approach(self.w, 0., DT*8.)
        self.blocked = False
        for nv, nw in ((v, w), (stop_v, w), (v, stop_w), (stop_v, stop_w)):
            base = self.advance(self.base, self.v, self.w, nv, nw)
            if self.can_stop(base, nv, nw):
                self.distance += abs(DT*(self.v+nv)/2)
                self.base, self.v, self.w = base, nv, nw
                break
            self.blocked = True
        else:
            # Only possible after an external reset to an unsafe pose or speed.
            self.v = self.w = 0.
        return sensor(self.base)


class Field:
    def __init__(self, root, start, manual=False, eskf=False):
        import mujoco as mj
        self.model = mj.MjModel.from_xml_path(str(root/'rc2027_field/field_with_objects.xml'))
        self.data = mj.MjData(self.model)
        mj.mj_forward(self.model, self.data)
        blocks = [tuple(self.data.body(f'skyblock_{i:02}').xpos[:2]) for i in range(1, 13)]
        self.robot = Robot(start, blocks, manual=manual)
        pattern = root/'catkin_ws/src/livox_laser_simulation/scan_mode/mid360.csv'
        az, zen = np.deg2rad(np.loadtxt(pattern, delimiter=',', skiprows=1, usecols=(1, 2))).T
        self.beams = np.column_stack((np.sin(zen)*np.cos(az), np.sin(zen)*np.sin(az), np.cos(zen)))
        self.level = self.beams @ BODY_TO_IMU
        self.ids, self.dist = np.empty(1000, np.int32), np.empty(1000)
        self.current = self.previous = sensor(self.robot.base)
        self.rng = np.random.default_rng(2029+['north','south','east','west','red','blue'].index(start))
        self.phase = self.rng.integers(len(az))
        self.frame = 0
        self.eskf = eskf
        self.aux_rng = np.random.default_rng(365)

    def sweep(self, command, pose_callback=None):
        import mujoco as mj
        samples, hits = [], []
        for k in range(20):
            prev, r0 = self.previous
            p, rot = self.current
            base = self.robot.base
            speed = self.robot.v
            nxt, r2 = self.robot.step(command)
            if pose_callback is not None:
                pose_callback(self.robot.base)
            # Specific force at the offset sensor includes both pitch and yaw lever arms.
            acc = rot.T @ ((nxt+prev-2*p)/DT**2 + [0., 0., 9.81])
            skew = rot.T @ (r2-r0)/(2*DT)
            skew = .5*(skew-skew.T)
            gyro = np.array([skew[2,1], skew[0,2], skew[1,0]])
            aux = []
            if self.eskf:
                # Independent sensor errors at the same reference point, in chassis axes.
                ext_g = gyro + self.aux_rng.normal(0, .001, 3) + [.0002, -.0003, .0004]
                ext_a = acc + self.aux_rng.normal(0, .015, 3) + [.008, -.006, .005]
                rim = WHEEL_GEOMETRY @ [speed, 0., gyro[2]]
                encoder = (rim + self.aux_rng.normal(0, .01, 3)) / WHEEL_RADII
                aux = np.r_[ext_g, ext_a, encoder]
            acc += self.rng.normal(0, .02, 3)
            gyro += self.rng.normal(0, .002, 3)
            nose = atan2(rot[2,0], hypot(rot[0,0], rot[1,0]))
            roll = atan2(rot[2,1], rot[2,2])
            samples.append(np.r_[BODY_TO_IMU@gyro, BODY_TO_IMU@acc, p, base[2], nose, roll, aux])
            self.previous, self.current = self.current, (nxt, r2)
            origin, mid = sensor(tuple((a+b)/2 for a,b in zip(base, self.robot.base)))
            idx = (self.phase+np.arange(1000)) % len(self.beams)
            self.phase += 1000
            rays = self.level[idx] @ mid.T
            mj.mj_multiRay(self.model, self.data, origin, rays.ravel(), None, True, -1,
                           self.ids, self.dist, None, 1000, 70.)
            ok = (self.dist >= .5) & (self.dist <= 13.) & (self.rng.random(1000) >= .1)
            depth = (self.dist[ok]+self.rng.normal(0, .02, ok.sum()))[:, None]
            # Last three columns are visualization-only field hits, never used in the estimator.
            hits.append(np.column_stack((self.beams[idx[ok]]*depth, np.flatnonzero(ok)+k*1000,
                                         origin+rays[ok]*depth)))
        self.frame += 1
        return np.array(samples, dtype='<f8'), np.vstack(hits).astype('<f4')
