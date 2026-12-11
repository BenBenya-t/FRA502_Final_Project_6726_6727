"""Auto-mode state machine of the claw machine - pure Python (no ROS), so it can be tested alone.

The ROS node (claw_task_manager.py) gives it an `io` object and calls step() at ~20 Hz.

io must provide (all non-blocking):
  now() -> float seconds
  move_to(x, y, z)          start a MoveTo goal (pivot position, joint coordinates)
  move_status() -> 'idle' | 'running' | 'ok' | 'fail'
  home()                    start homing;   home_status() -> same strings
  gripper(mode)             'open' | 'close'; gripper_status() -> 'running' | 'ok' | 'fail'
  grasped() -> bool         result of the last close (always True without a force sensor)
  vision(since) -> None | (dx, dy, seen)   newest snack offset from an image taken after `since`
  stop_all()                cancel goals + /gantry/stop

States: IDLE HOMING NEXT OPEN MOVE_ABOVE ALIGN DESCEND CLOSE LIFT MOVE_DROP LOWER_DROP RELEASE RAISE
        RETURN VERIFY ERROR STOPPING

Grasp check without a force sensor (use_force_sensor False, verify_with_camera True):
  the bag is always carried to the chute and released, then the gantry goes back above the cell
  (RETURN) and the camera looks again (VERIFY). The jaw is empty and open there, so it cannot hide
  or be mistaken for a bag.  Bag still in the cell -> missed -> ALIGN again;  cell empty -> picked.
"""
import math
from dataclasses import dataclass, field


@dataclass
class TaskConfig:
    targets: list = field(default_factory=list)  # [(x, y)] for start(): pick them all, in order
    drop: tuple = (0.097, -0.0965)             # pivot position above the chute
    tcp_offset_y: float = 0.033                # cup centre is +33 mm in y from the pivot
    z_safe: float = 0.0
    z_pick: float = -0.13
    z_drop: float = -0.09                      # release height over the chute: low, so the bag falls
                                               # straight in instead of bouncing onto the next cell
    x_lim: tuple = (-0.097, 0.097)
    y_lim: tuple = (-0.0965, 0.095)
    max_attempts: int = 0                      # grasp tries per target; 0 = keep trying until picked
                                               # (stops anyway when the camera sees no bag in the cell)
    align_tol: float = 0.005                   # m
    align_max_iter: int = 4
    reach_margin: float = 0.006                # m: a bag further than this outside the reach cannot
                                               # be gripped (the jaw tip would land on it)
    align_max_shift: float = 0.035             # m: a bag further than this from the cell is another cell's
    settle: float = 0.4                        # s after a move before trusting the camera
    use_force_sensor: bool = False             # True: trust io.grasped() after CLOSE (sim has one)
    verify_with_camera: bool = True            # look at the cell again after the drop
    vision_timeout: float = 2.0                # s without a detection -> no snack here
    park_after_job: bool = True                # go back above the chute (= bench home spot) when done


class ClawTask:
    def __init__(self, io, cfg: TaskConfig, log=print, on_done=None):
        self.io, self.cfg, self.log = io, cfg, log
        self.on_done = on_done            # called with the stats dict when a job ends
        self.queue = []                   # targets of the current job
        self.homed = False
        self.state = 'IDLE'
        self.entered = False
        self.t_state = 0.0
        self.idx = 0
        self.attempt = 0
        self.align_iter = 0
        self.px = self.py = 0.0
        self.holding = False
        self.blocked = False
        self.stats = {'picked': 0, 'missed': 0, 'no_snack': 0}
        self._start = self._stop = False

    # ---------- commands from outside ----------
    def start(self):
        """Pick every target of cfg.targets."""
        self.queue = list(self.cfg.targets)
        self._start = True

    def pick(self, x, y):
        """Pick the snack at one position (cup centre). Returns False when busy."""
        if not self.idle():
            return False
        self.queue = [(x, y)]
        self._start = True
        return True

    def idle(self):
        return self.state in ('IDLE', 'ERROR') and not self._start

    def stop(self):
        self._stop = True

    # ---------- helpers ----------
    def go(self, state):
        if state != self.state:
            self.log(f'[{self.state}] -> [{state}]')
        self.state, self.entered, self.t_state = state, False, self.io.now()

    def first(self):
        """True once, on the first step() of a state (issue the command there)."""
        if not self.entered:
            self.entered = True
            return True
        return False

    def clamp(self, x, y):
        c = self.cfg
        return min(max(x, c.x_lim[0]), c.x_lim[1]), min(max(y, c.y_lim[0]), c.y_lim[1])

    def set_target(self):
        tx, ty = self.queue[self.idx]
        self.px, self.py = self.clamp(tx, ty - self.cfg.tcp_offset_y)
        self.tx0, self.ty0 = tx, ty - self.cfg.tcp_offset_y   # cell centre (pivot coordinates)
        self.align_iter = 0

    def missed(self, retry_state):
        """Grasp failed: try the same cell again (retry_state) or give up after max_attempts."""
        c = self.cfg
        self.attempt += 1
        if c.max_attempts <= 0 or self.attempt < c.max_attempts:
            self.log(f'missed - try again (attempt {self.attempt + 1})')
            self.align_iter = 0
            self.go(retry_state)
        else:
            self.stats['missed'] += 1
            self.idx += 1
            self.go('NEXT')

    def _finish(self):
        if self.on_done is not None:
            self.on_done(dict(self.stats))

    def wait(self, status):
        """Common handling: returns 'ok' / 'running'; a failure moves to ERROR."""
        if status == 'fail':
            self.log(f'{self.state} failed')
            self.io.stop_all()
            self.homed = False
            self.stats['error'] = 1
            self.go('ERROR')
            self._finish()
            return 'fail'
        return status

    # ---------- main loop ----------
    def step(self):
        io, c = self.io, self.cfg
        if self._stop:
            self._stop = self._start = False
            if self.state not in ('IDLE',):
                io.stop_all()
                self.go('STOPPING')
        s = self.state

        if s == 'IDLE' or s == 'ERROR':
            if self._start:
                self._start = False
                self.idx, self.stats = 0, {'picked': 0, 'missed': 0, 'no_snack': 0}
                self.go('NEXT' if self.homed else 'HOMING')

        elif s == 'HOMING' or s == 'STOPPING':
            if self.first():
                io.home()
            st = self.wait(io.home_status())
            if st == 'ok':
                self.homed = True
                if s == 'HOMING':
                    self.go('NEXT')
                else:
                    self.stats['stopped'] = 1
                    self.go('IDLE')
                    self._finish()

        elif s == 'NEXT':
            if self.idx >= len(self.queue):
                self.log(f'done: {self.stats}')
                if c.park_after_job:
                    self.go('PARK')
                else:
                    self.go('IDLE')
                    self._finish()
            else:
                self.attempt = 0
                self.blocked = False
                self.set_target()
                self.go('OPEN')

        elif s == 'PARK':                         # job over: wait above the chute
            if self.first():
                io.move_to(c.drop[0], c.drop[1], c.z_safe)
            if self.wait(io.move_status()) == 'ok':
                self.go('IDLE')
                self._finish()

        elif s == 'OPEN':
            if self.first():
                io.gripper('open')
            if self.wait(io.gripper_status()) == 'ok':
                self.go('MOVE_ABOVE')

        elif s == 'MOVE_ABOVE':
            if self.first():
                io.move_to(self.px, self.py, c.z_safe)
            if self.wait(io.move_status()) == 'ok':
                self.go('ALIGN')

        elif s == 'ALIGN':
            if io.now() - self.t_state < c.settle:
                return
            v = io.vision(self.t_state + c.settle)
            if v is None or not v[2]:
                if io.now() - self.t_state > c.settle + c.vision_timeout:
                    self.log(f'target {self.idx}: no snack seen')
                    self.stats['no_snack'] += 1
                    self.idx += 1
                    self.go('NEXT')
                return
            dx, dy, _ = v
            if math.hypot(self.px + dx - self.tx0, self.py + dy - self.ty0) > c.align_max_shift:
                self.log(f'target {self.idx}: nearest bag is '
                         f'{100 * math.hypot(self.px + dx - self.tx0, self.py + dy - self.ty0):.1f} cm '
                         f'from the cell - belongs to another cell, nothing here')
                self.stats['no_snack'] += 1
                self.idx += 1
                self.go('NEXT')
                return
            if (abs(dx) < c.align_tol and abs(dy) < c.align_tol) or self.align_iter >= c.align_max_iter:
                self.log(f'aligned after {self.align_iter} corrections (err {dx*1000:+.1f}, {dy*1000:+.1f} mm)')
                self.go('DESCEND')
                return
            nx, ny = self.clamp(self.px + dx, self.py + dy)
            out = math.hypot(self.px + dx - nx, self.py + dy - ny)     # how far the bag is beyond reach
            if out > c.reach_margin:
                # pushed against the side panel: the jaw tip would land on the bag every time
                self.log(f'target {self.idx}: bag is {out * 1000:.0f} mm outside the reach '
                         f'(pushed against the wall?) - cannot pick it')
                self.stats['unreachable'] = self.stats.get('unreachable', 0) + 1
                self.idx += 1
                self.go('NEXT')
                return
            if abs(nx - self.px) < 0.001 and abs(ny - self.py) < 0.001:
                self.log('at the workspace limit - picking from here')
                self.go('DESCEND')
                return
            self.px, self.py = nx, ny
            self.align_iter += 1
            self.go('MOVE_ABOVE')

        elif s == 'DESCEND':
            if self.first():
                io.move_to(self.px, self.py, c.z_pick)
            st = io.move_status()
            if st == 'fail':
                # blocked on the way down (jaw on a wall or a neighbouring bag): not a hardware fault -
                # go back up and count it as a missed grasp, so the next target still runs
                self.log('DESCEND blocked - lifting, then align and try again')
                self.holding = False
                self.blocked = True
                self.go('LIFT')
            elif st == 'ok':
                self.go('CLOSE')

        elif s == 'CLOSE':
            if self.first():
                io.gripper('close')
            if self.wait(io.gripper_status()) == 'ok':
                self.holding = io.grasped()
                self.go('LIFT')

        elif s == 'LIFT':
            if self.first():
                io.move_to(self.px, self.py, c.z_safe)
            if self.wait(io.move_status()) == 'ok':
                failed = self.blocked or (c.use_force_sensor and not self.holding)
                self.blocked = False
                if not failed:
                    self.go('MOVE_DROP')        # without a force sensor: always carry it, check later
                else:
                    self.missed('OPEN')

        elif s == 'MOVE_DROP':
            if self.first():
                io.move_to(c.drop[0], c.drop[1], c.z_safe)
            if self.wait(io.move_status()) == 'ok':
                self.go('LOWER_DROP')

        elif s == 'LOWER_DROP':
            if self.first():
                io.move_to(c.drop[0], c.drop[1], c.z_drop)
            if self.wait(io.move_status()) == 'ok':
                self.go('RELEASE')

        elif s == 'RELEASE':
            if self.first():
                io.gripper('open')
            if self.wait(io.gripper_status()) == 'ok':
                if not c.verify_with_camera:
                    self.stats['picked'] += 1
                self.go('RAISE')

        elif s == 'RAISE':                        # back up before moving: the open jaws are low
            if self.first():
                io.move_to(c.drop[0], c.drop[1], c.z_safe)
            if self.wait(io.move_status()) == 'ok':
                if c.verify_with_camera:
                    self.go('RETURN')
                else:
                    self.idx += 1
                    self.go('NEXT')

        elif s == 'RETURN':                       # back above the cell, jaw empty and open
            if self.first():
                self.px, self.py = self.clamp(self.tx0, self.ty0)
                io.move_to(self.px, self.py, c.z_safe)
            if self.wait(io.move_status()) == 'ok':
                self.go('VERIFY')

        elif s == 'VERIFY':
            if io.now() - self.t_state < c.settle:
                return
            v = io.vision(self.t_state + c.settle)
            if v is not None and v[2]:
                d = math.hypot(self.px + v[0] - self.tx0, self.py + v[1] - self.ty0)
                if d <= c.align_max_shift:
                    self.log(f'VERIFY: bag still in the cell ({d * 100:.1f} cm from centre)')
                    self.missed('ALIGN')
                    return
                self.log(f'VERIFY: cell empty (nearest bag {d * 100:.1f} cm away) - picked')
            elif io.now() - self.t_state <= c.settle + c.vision_timeout:
                return                            # keep looking a little longer
            else:
                self.log('VERIFY: no bag seen - picked')
            self.stats['picked'] += 1
            self.idx += 1
            self.go('NEXT')
