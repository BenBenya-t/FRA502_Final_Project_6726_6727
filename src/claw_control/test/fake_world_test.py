"""End-to-end test of the auto-mode state machine without ROS or Gazebo.

Fake machine: axes move at fixed speeds, servo takes 0.5 s, the camera renders a synthetic top view
(floor + bags + open jaws) and the REAL snack detector (claw_vision/detector.py) measures the offset.
A grasp succeeds when the cup centre is within GRASP_TOL of the bag centre.

  python3 test/fake_world_test.py
"""
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'claw_control'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'claw_vision', 'claw_vision'))
from task_logic import ClawTask, TaskConfig          # noqa: E402
from detector import Params, detect, pixel_to_gripper  # noqa: E402

W, H, HFOV = 1280, 720, math.radians(69)
FX = (W / 2) / math.tan(HFOV / 2)
LENS_H0 = 0.234            # lens to bag tops at z = 0
GRASP_TOL = 0.015          # m, cup centre to bag centre for a successful grasp
TCP_Y = 0.033
BAG = 0.08                 # bag size, m
GRID_X = [-0.097, 0.0, 0.097]
GRID_Y = [-0.060, 0.028, 0.120]


class FakeIO:
    def __init__(self, bags, dt=0.05, seed=0):
        self.t, self.dt = 0.0, dt
        self.pos = np.array([0.0, 0.0, 0.0])
        self.goal = None
        self.mstat, self.hstat, self.gstat = 'idle', 'idle', 'ok'
        self.jaw_open, self.g_until, self.g_target = False, 0.0, False
        self.bags = [dict(x=b[0], y=b[1], yaw=b[2], col=b[3]) for b in bags]
        self.carried = None
        self.dropped = []
        self.last_grasp = False
        self.fail_grasps = 0          # force this many grasps to slip (tests retry-until-picked)
        self.rng = np.random.default_rng(seed)
        self.homing = False
        self.images = []

    # ----- io API -----
    def now(self):
        return self.t

    def move_to(self, x, y, z):
        self.goal = np.array([x, y, z]); self.mstat = 'running'

    def move_status(self):
        return self.mstat

    def home(self):
        self.goal = np.array([0.0, 0.0, 0.0]); self.hstat = 'running'; self.homing = True

    def home_status(self):
        return self.hstat

    def gripper(self, mode):
        self.g_target = (mode == 'open'); self.gstat = 'running'; self.g_until = self.t + 0.5

    def gripper_status(self):
        return self.gstat

    def grasped(self):
        return self.last_grasp

    def stop_all(self):
        self.goal = None; self.mstat = 'idle'

    def vision(self, since):
        if self.mstat == 'running' or self.t < since:
            return None
        img = self.render()
        p = Params(roi=(0.25, 0.0, 0.75, 1.0), bag_size_m=BAG)
        h = LENS_H0 + self.pos[2]
        dets, _, _ = detect(img, p, FX, h)
        if len(self.images) < 6:
            self.images.append(img)
        if not dets:
            return (0.0, 0.0, False)
        dx, dy = pixel_to_gripper(dets[0], W, H, FX, FX, h)
        return (dx, dy, True)

    # ----- simulation -----
    def tick(self):
        self.t += self.dt
        if self.goal is not None:
            d = self.goal - self.pos
            v = np.array([0.08, 0.08, 0.05]) * self.dt
            self.pos += np.clip(d, -v, v)
            if np.all(np.abs(self.goal - self.pos) < 1e-4):
                self.goal = None
                if self.homing:
                    self.hstat, self.homing = 'ok', False
                else:
                    self.mstat = 'ok'
        if self.gstat == 'running' and self.t >= self.g_until:
            self.gstat = 'ok'
            if not self.g_target:                     # closing
                self.last_grasp = False
                if self.fail_grasps > 0:
                    self.fail_grasps -= 1
                elif self.pos[2] < -0.12:
                    cx, cy = self.pos[0], self.pos[1] + TCP_Y
                    for b in self.bags:
                        if math.hypot(b['x'] - cx, b['y'] - cy) < GRASP_TOL:
                            self.carried = b; self.bags.remove(b); self.last_grasp = True; break
            else:                                      # opening
                if self.carried is not None:
                    self.dropped.append((self.carried, tuple(self.pos[:3])))
                    self.carried = None
            self.jaw_open = self.g_target

    def render(self):
        img = np.full((H, W, 3), (205, 208, 210), np.uint8)
        h = LENS_H0 + self.pos[2]
        cx, cy = self.pos[0], self.pos[1] + TCP_Y
        s = FX / h
        for b in self.bags:
            u = W / 2 + (b['x'] - cx) * s
            v = H / 2 - (b['y'] - cy) * s
            box = cv2.boxPoints(((u, v), (BAG * s, BAG * s), b['yaw'])).astype(np.int32)
            cv2.fillPoly(img, [box], b['col'])
            cv2.circle(img, (int(u - 15), int(v + 10)), int(0.015 * s), (245, 245, 245), -1)
        if self.jaw_open:
            img[:, :int(0.24 * W)] = (110, 190, 90)
            img[:, int(0.76 * W):] = (110, 190, 90)
        return np.clip(img + self.rng.normal(0, 4, img.shape), 0, 255).astype(np.uint8)


def run(cfg, title):
    """Keyboard-style jobs: one pick per (col, row) like claw_keyboard sends, on the 3x3 grid."""
    print(f'===== {title} =====')
    rng = np.random.default_rng(7)
    palette = [(40, 190, 235), (180, 160, 240), (200, 120, 40), (90, 200, 90), (60, 140, 240),
               (200, 90, 170), (70, 70, 210), (200, 200, 60)]
    cells = [(c, r) for r in (3, 2, 1) for c in (1, 2, 3) if (c, r) != (3, 1)]
    # bags lie up to ~1 cm off their cell centre (people never place them exactly)
    bags = [(GRID_X[c - 1] + rng.uniform(-0.008, 0.008), GRID_Y[r - 1] + rng.uniform(-0.003, 0.003),
             float(rng.uniform(-3, 3)), palette[i]) for i, (c, r) in enumerate(cells) if (c, r) != (2, 2)]
    io = FakeIO(bags)
    log = []
    results = []
    task = ClawTask(io, cfg, log=lambda m: log.append(f'{io.t:6.2f}s {m}'),
                    on_done=lambda st: results.append(st))
    jobs = [(2, 3), (2, 2), (1, 1), (3, 2), (1, 3)]      # (2,2) is empty on purpose
    for col, row in jobs:
        if (col, row) == (1, 1):
            io.fail_grasps = 3            # slips 3 times, must keep trying and get it on the 4th
        assert task.pick(GRID_X[col - 1], GRID_Y[row - 1])
        assert not task.pick(0.0, 0.0), 'second request while busy must be refused'
        n = len(results)
        while len(results) == n and io.t < 600:
            task.step(); io.tick()
        print(f'job ({col},{row}): {results[-1]}')
    print('\n'.join(l for l in log if 'aligned' in l or 'no snack' in l or 'miss' in l or 'HOMING' in l))
    assert sum('try again' in l for l in log) == 3, 'three slips -> three retries'
    assert all(abs(at[2] - (-0.09)) < 0.003 for _, at in io.dropped), 'released low over the chute'
    print(f'\ntime {io.t:.1f}s  bags left {len(io.bags)}  dropped {len(io.dropped)}')
    for b, at in io.dropped:
        print(f'  dropped bag from ({b["x"]:+.3f},{b["y"]:+.3f}) at pivot ({at[0]:+.4f},{at[1]:+.4f}, z {at[2]:+.3f})')
    if io.images:
        cv2.imwrite(os.path.join(HERE, 'fake_camera_example.png'), io.images[0])
    picked = [r['picked'] for r in results]
    assert picked == [1, 0, 1, 1, 1], results
    assert results[1]['no_snack'] == 1, results
    assert sum('[IDLE] -> [HOMING]' in l for l in log) == 1, 'homes only before the first job'
    if cfg.verify_with_camera:
        assert sum('VERIFY: bag still in the cell' in l for l in log) == 3, 'camera sees the 3 slips'
    print('PASS')


def main():
    run(TaskConfig(use_force_sensor=False, verify_with_camera=True), 'real machine: no FSR, camera check')
    run(TaskConfig(use_force_sensor=True, verify_with_camera=False), 'force sensor (old behaviour)')


if __name__ == '__main__':
    main()
