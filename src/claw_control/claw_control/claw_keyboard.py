"""claw_keyboard: choose a snack from the laptop keyboard.

Run it in its own terminal (it reads the keyboard, so not from a launch file):
  ros2 run claw_control claw_keyboard

Type the piece number 1-8 and press Enter (seen from the front of the cabinet).
Real machine (default):                 Gazebo (-p layout:=sim):
      left  middle right                    left  middle right
     [chute] [8]   [7]    back               [1]   [2]   [3]     back
       [6]   [5]   [4]                       [4]   [5]   [6]
       [3]   [2]   [1]    front              [7]   [8]  [chute]  front
"X Y" (column, row) also works, e.g. "2 2" = the middle one.
While the claw is working, Ctrl+C stops it (/claw/stop); Ctrl+C at the prompt or q quits.

  client  /claw/pick_at (claw_interfaces/PickAt), /claw/stop (std_srvs/Trigger)
  sub     /claw/state, /claw/result (std_msgs/String, latched)
"""
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from std_srvs.srv import Trigger

from claw_interfaces.srv import PickAt

# piece number -> (col, row).  col 1 = left, row 1 = front, seen from the front of the cabinet.
# real machine (numbers written on the cabinet, 2026-12-10): front row right -> left = 1 2 3,
#   middle row = 4 5 6, back row = 7 8, chute (no. 9) = back left
LAYOUTS = {
    'real': {1: (3, 1), 2: (2, 1), 3: (1, 1), 4: (3, 2), 5: (2, 2), 6: (1, 2), 7: (3, 3), 8: (2, 3)},
    # Gazebo world: back row first, left to right, chute = front right
    'sim': {1: (1, 3), 2: (2, 3), 3: (3, 3), 4: (1, 2), 5: (2, 2), 6: (3, 2), 7: (1, 1), 8: (2, 1)},
}
PIECES = dict(LAYOUTS['real'])
CELL_TO_PIECE = {v: k for k, v in PIECES.items()}


def set_layout(name):
    PIECES.clear(); PIECES.update(LAYOUTS.get(name, LAYOUTS['real']))
    CELL_TO_PIECE.clear(); CELL_TO_PIECE.update({v: k for k, v in PIECES.items()})

RESULT_TH = {
    'picked': 'หยิบได้แล้ว ขนมลงช่องรับแล้ว',
    'missed': 'คีบพลาด (ลองครบจำนวนครั้งที่ตั้งไว้แล้ว)',
    'no_snack': 'กล้องไม่เห็นขนมที่ช่องนี้ (ว่าง หรือซองถูกเบียดออกไปจากช่อง)',
    'stopped': 'ถูกสั่งหยุด',
    'error': 'เกิด error ที่มอเตอร์หรือ gripper - ดู log ของ claw_task_manager',
    'partly': 'หยิบได้บางส่วน',
    'unreachable': 'ซองถูกดันไปชิดผนังเกินระยะที่ gripper ไปถึง - คีบไม่ได้ ต้องเลื่อนซองกลับเข้ามา',
}


def grid_text(taken=()):
    """Map of the pieces; taken = piece numbers already picked in this session."""
    def cell(c, r):
        if (c, r) not in CELL_TO_PIECE:
            return ' รู '
        n = CELL_TO_PIECE[(c, r)]
        return ' -- ' if n in taken else f'[{n}] '
    lines = ['', '              ซ้าย  กลาง  ขวา']
    for r, side in ((3, 'หลังตู้ '), (2, '       '), (1, 'หน้าตู้ ')):
        lines.append(f'     {side}  ' + '  '.join(cell(c, r) for c in (1, 2, 3)))
    return '\n'.join(lines) + '\n'


class ClawKeyboard(Node):
    def __init__(self):
        super().__init__('claw_keyboard')
        self.cli = self.create_client(PickAt, '/claw/pick_at')
        self.stop_cli = self.create_client(Trigger, '/claw/stop')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/claw/state', self.on_state, latched)
        self.create_subscription(String, '/claw/result', self.on_result, latched)
        self.state = '?'
        self.result = None
        self.result_event = threading.Event()

    def on_state(self, msg):
        if msg.data != self.state:
            self.state = msg.data
            print(f'   ... {msg.data}', flush=True)

    def on_result(self, msg):
        self.result = msg.data
        self.result_event.set()

    def call(self, col, row, timeout=5.0):
        done = threading.Event()
        fut = self.cli.call_async(PickAt.Request(col=col, row=row))
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout):
            return None
        return fut.result()


def parse(line):
    """'5' -> (col, row) of piece 5;  '2 3' -> (2, 3);  anything else -> None."""
    parts = line.replace(',', ' ').split()
    if not parts or not all(p.isdigit() for p in parts):
        return None
    if len(parts) == 1:
        return PIECES.get(int(parts[0]), (0, 0))       # (0, 0) = not a piece -> refused below
    if len(parts) == 2:
        return int(parts[0]), int(parts[1])
    return None


def main():
    rclpy.init()
    node = ClawKeyboard()
    # ros2 run claw_control claw_keyboard --ros-args -p layout:=sim   (Gazebo numbering)
    set_layout(node.declare_parameter('layout', 'real').value)
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    taken = set()

    print(grid_text())
    print('พิมพ์เลขชิ้น 1-8 แล้วกด Enter   (ระหว่างหุ่นทำงาน Ctrl+C = หยุด,  q = ออก)')
    if not node.cli.wait_for_service(timeout_sec=5.0):
        print('ยังไม่เจอ /claw/pick_at - เปิด control.launch.py ก่อน (จะรอต่อ)')
        node.cli.wait_for_service()
    # /claw/result is latched: the result of an earlier job arrives right after subscribing.
    # Wait for it here; result_event is cleared before every request, so it is never taken as ours.
    threading.Event().wait(1.0)

    while rclpy.ok():
        try:
            line = input('\nเลือกชิ้น (1-8) > ').strip()
        except (EOFError, KeyboardInterrupt):
            break
        if line.lower() in ('q', 'quit', 'exit'):
            break
        cell = parse(line)
        if cell is None:
            print('พิมพ์เลขชิ้น 1-8 อย่างเดียว เช่น  5')
            continue
        col, row = cell
        if (col, row) == (0, 0):
            print('ไม่มีชิ้นนี้: เลือก 1-8')
            continue
        piece = CELL_TO_PIECE.get((col, row))
        name = f'ชิ้น {piece}' if piece else f'ช่อง ({col},{row})'
        node.result_event.clear()
        resp = node.call(col, row)
        if resp is None:
            print('claw_task_manager ไม่ตอบ - ยังรันอยู่ไหม?')
            continue
        if not resp.accepted:
            why = ('ช่องนี้คือรูหย่อน เลือกช่องอื่น' if 'chute' in resp.message else
                   'ไม่มีช่องนี้' if 'outside' in resp.message else
                   'กำลังหยิบอยู่ รอให้เสร็จก่อน' if 'busy' in resp.message else resp.message)
            print(f'ไม่รับคำสั่ง: {why}')
            continue
        print(f'กำลังไปหยิบ{name} ... (Ctrl+C = หยุด)')
        try:
            while not node.result_event.wait(0.2):
                pass
        except KeyboardInterrupt:
            print('\nสั่งหยุด ...')
            node.stop_cli.call_async(Trigger.Request())
            while not node.result_event.wait(0.2):
                pass
        outcome = node.result.split()[1] if node.result and len(node.result.split()) > 1 else '?'
        print(f'ผล {name}: {RESULT_TH.get(outcome, outcome)}')
        if outcome == 'picked' and piece:
            taken.add(piece)
        print(grid_text(taken))
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
