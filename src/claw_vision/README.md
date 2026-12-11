# claw_vision — ตรวจจับซองขนมจากกล้องบน gripper

## 1. ทดสอบกล้องสดก่อน (ไม่ต้องใช้ ROS)

```bash
pip install opencv-python numpy        # ถ้ายังไม่มี
python3 tools/live_test.py              # กล้อง /dev/video0  (ตัวอื่น: --cam 1)
```

| ปุ่ม | ทำอะไร |
|---|---|
| `b` | จำขนาดซอง 1 ชิ้น: ให้มีซองชิ้นเดียวในภาพแล้วกด → ซองที่วางชิดกันจะถูกแยก |
| `n` | ลืมขนาดซองที่จำไว้ (กลับไปคิดจาก `--height` / `--hfov`) |
| `f` | จำสีพื้น: หันกล้องไปที่พื้นว่าง ๆ ก่อนแล้วกด |
| `a` | กลับไปประมาณสีพื้นอัตโนมัติ |
| `s` | เซฟภาพ (`snap_*_raw.png`, `snap_*_det.png`) ส่งมาให้ปรับค่า |
| `q` | ออก |

slider: `thresh` (ความต่างสีจากพื้น), `roi x0/x1` (ตัดขอบซ้ายขวาที่ก้ามบัง), `min area`
หน้าจอ: กากบาทเหลือง = กลางอุ้งก้าม, จุดเขียว = ซองที่ใกล้ที่สุด, `dx dy` = ระยะที่ต้องขยับ gripper (mm)

## 1.5 Calibrate กล้อง (ทำครั้งเดียว)

1. พิมพ์ `tools/chessboard_9x6_25mm_A4.pdf` แบบ **100% / Actual size** แล้ววัดขนาดช่องด้วยเวอร์เนีย
2. `py tools\calibrate_camera.py --square 25.0` (ใส่ขนาดช่องที่วัดได้จริง)
3. ถือกระดาษให้เรียบ เปลี่ยนตำแหน่ง/เอียง/ระยะ กด `SPACE` เก็บภาพ 20–25 ภาพ (บริเวณที่เก็บแล้วจะเป็นสีเขียว พยายามให้ทั่วภาพ) แล้วกด `c`
4. ได้ `camera.yaml` + ค่า fx, fy, FOV, RMS (ดีถ้า < 0.5 px)
5. ใช้กับ live test: `py tools\live_test.py --calib camera.yaml --height 0.23`
   ใน ROS: `camera_info_url:=file:///path/camera.yaml`

ปุ่ม `t` ใน live_test: วางซองให้ตรงกลางอุ้งก้ามพอดี (หลังติดกล้องแล้ว) แล้วกด → ได้ `bias_x`, `bias_y` ไปใส่ใน `config/snack_aligner.yaml` (ชดเชยกล้องติดเบี้ยว)

## 2. ใน ROS2

```bash
colcon build --packages-select claw_vision && source install/setup.bash
ros2 launch claw_vision camera.launch.py video_device:=/dev/video0   # กล้องจริง (usb_cam)
ros2 launch claw_vision camera.launch.py sim:=true                   # ใน Gazebo
ros2 run rqt_image_view rqt_image_view /vision/debug_image
ros2 service call /vision/learn_floor std_srvs/srv/Trigger
```

| Interface | Type | |
|---|---|---|
| `/vision/snack_offset` | `geometry_msgs/PointStamped` | x, y = ขยับ gripper เท่านี้ (m), z = 1 เจอซอง / 0 ไม่เจอ |
| `/vision/aligned` | `std_msgs/Bool` | \|dx\|, \|dy\| < 5 mm |
| `/vision/debug_image` | `sensor_msgs/Image` | ภาพพร้อมกรอบตรวจจับ |
| `/vision/learn_floor` | `std_srvs/Trigger` | จำสีพื้นจากภาพล่าสุด |

ค่าที่ได้จาก `live_test.py` ให้ใส่ใน `config/snack_aligner.yaml`

## ข้อควรรู้
- ได้ผลดีเมื่อ **พื้นเป็นสีเรียบสีเดียว และตัดกับสีซอง** (เช่น พื้นขาว/เทาอ่อน) และมีไฟ LED ในตู้
- ซองที่วางชิดกัน (2–4 ชิ้นเรียงกัน) จะถูกแยกด้วยขนาดซอง + จุดที่สีเปลี่ยน ต้องรู้ขนาดซองที่ถูกต้อง: ใน live_test กด `b`, ใน ROS ตั้ง `hfov_deg` ให้ตรงกล้อง
- ซองที่ซ้อนทับกันหรือกองเป็นกองแยกไม่ได้
- ถ้าซองโดนก้ามบังบางส่วน ค่า offset จะออกมาน้อยกว่าจริง แต่ทิศถูก ให้ ALIGN วนแก้ 2–3 รอบจะเข้าศูนย์เอง
