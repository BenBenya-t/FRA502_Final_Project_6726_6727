# Automatic Claw Machine: ตู้คีบขนมอัตโนมัติด้วย ROS 2
 

<p align="center">
  <img src="claw_machine_1.jpg" width="360" alt="ตู้คีบขนม">
  <img src="claw_machine_2.jpg" width="360" alt="ตู้คีบขนม">
  <img src="claw_sim.png" width="720" alt="ตู้คีบขนม sim">
</p>

 
<p align="center">
  <b>เครื่องจริง</b><br>
  <video src="DEMO_real.mp4" controls width="720"></video>
</p>
<p align="center">
  <b>Simulation (Gazebo)</b><br>
  <video src="DEMO_sim.mp4" controls width="720"></video>
</p>
 
## สมาชิก
 
| ชื่อ | รหัสนักศึกษา |
|---|---|
| น.ส.เบญญา บูรณะบัญญัติ | 67340500026 | 
| น.ส.ปกรวรรณ เหลืองเกษมนิตย์ | 67340500027 |
 
## 1. Introduction
 
### 1.1 Overview
 
โครงงานนี้คือ **ตู้คีบขนมอัตโนมัติ** ที่มีการเคลื่อนที่ของ Gripper แบบ Cartesian 3 แกน (X-Y-Z) โดยใช้ Stepper Motor ควบคุมการเคลื่อนที่ในแนวแกน X, Y, Z และใช้ Servo Motor ควบคุมการเปิดปิดของ Gripper ซึ่งในส่วนของผู้ใช้จะสามารถเลือกหมายเลขขนมที่ต้องการผ่านการพิมพ์ที่คีย์บอร์ดบนโน้ตบุ๊ก โดยสามารถกรอกเลขตั้งแต่ 1-8 ระบบจะเลื่อน Gripper ไปเหนือช่องนั้น และใช้**กล้องบน Gripper**ตรวจจับขนม และบอกระยะห่างระหว่างจุดกึ่งกลางของซองขนมกับตำแหน่งกึ่งกลางของ Gripper เพื่อให้ Gripper สามารถปรับตำแหน่งกึ่งกลางตัวเองให้ใกล้เคียงกับกึ่งกลางของซองขนมได้ เมื่อจุดกึ่งกลางใกล้เคียงกันแล้ว (ทั้งแกน x y ห่างกันไม่เกิน +-2 mm) จึงจะดำเนินการคีบขนม และนำไปหย่อนที่ช่องรับขนม เมื่อหย่อนเสร็จจะกลับไปตรวจตำแหน่งที่หยิบขนมอีกครั้งด้วยกล้องว่าคีบสำเร็จหรือไม่ จากนั้นจึงจะทำงานเสร็จสิ้น
 
ระบบทั้งหมดเขียนบน **ROS 2 Jazzy**

| ส่วน | รายละเอียด |
|---|---|
| ควบคุม (logic) | state machine, การเคลื่อนที่, ก้ามคีบ, ประมวลผลภาพ |
| hardware | เครื่องจริง: บอร์ด STM32G474RE ผ่าน micro-ROS Sim: Gazebo Harmonic |
 
การควบคุมเป็น**โค้ดชุดเดียวกัน**ทั้งใน sim และเครื่องจริง เพราะส่วน hardware ทั้งสองแบบใช้ topic ชื่อเดียวกัน โดยสลับกันรันได้โดยการเปลี่ยนการเรียกใช้ launch argument และไฟล์ yaml
 
### 1.2 Objective
 
* ออกแบบตู้/gripper และสร้างตู้คีบขนมอัตโนมัติที่ทำงานได้จริง ทั้งโครงสร้าง กลไก และระบบไฟฟ้า
* ประยุกต์ใช้ Publisher, Subscriber, Service, Action และ Custom Interface ของ ROS 2 ในระบบจริง
* เชื่อมไมโครคอนโทรลเลอร์ STM32 เข้ากับ ROS 2 ด้วย micro-ROS
* ใช้กล้อง และประมวลผลภาพปรับตำแหน่ง gripper ให้ตรงกับขนม และ re-check ผลการคีบว่าสำเร็จหรือไม่
* สร้าง simulation ใน Gazebo ที่ใช้ logic ควบคุมแบบเดียวกับเครื่องจริง
 
---
 
## 2. Hardware
 
### 2.1 Structure
 
| ส่วน | รายละเอียด |
|---|---|
| โครงตู้ | Aluminium Profile 20 series ขนาด 40 × 40 cm สูง 52 cm พื้นที่วางขนมยกสูงประมาณ 15 cm |
| แกน X, Y | สายพาน GT2 + pulley 20 ฟัน (40 mm ต่อรอบ) บนรางสไลด์ |
| แกน Z | rack and pinion พิมพ์ 3D (module 1, 20 ฟัน = 62.8 mm ต่อรอบ) เสายาว 250 mm |
| Gripper | ก้าม 2 ข้างทำจาก 3D-print ใช้ servo ในการขยับ |
| กล้อง | USB webcam ติดบน gripper มองลงผ่านช่องระหว่างก้าม 2 ข้าง |
 
### 2.2 Electronic
 
| อุปกรณ์ | รุ่น | หน้าที่ |
|---|---|---|
| MCU | STM32G474RE Nucleo | รัน firmware micro-ROS (`/claw_hw_node`) |
| Stepper Motor | Usongshine 17HS4023 × 3 | ขับแกน Y, Z |
| Stepper Motor | HANPOSE 17HS3401S × 1 | ขับแกน X |
| Motor Drive | DM542 × 3 | ขับ Stepper Motor (ตั้ง 800 pulse/rev) |
| Servo Motor | MG958 | ควบคุมการเปิด-ปิด gripper (PWM 50 Hz) |
| Power supply | 24 V 5 A | จ่ายไฟ Stepper Motor |
| Step-Down | LM2596S | จ่ายไฟ Servo Motor |
| Camera | USB webcam 1080p | สำหรับดูตำแหน่งของซองขนม และปรับจูนให้กึ่งกลางของ gripper ตรงกับกึ่งกลางของซองขนม |
 
### 2.3 ตำแหน่งขนมในตู้
 
ขนมวางเป็นตาราง 3 × 3 ระยะห่างจุดกลาง 9 cm ช่องหลังซ้ายเป็น**ช่องหย่อนขนม** และมีขนมให้คีบ 8 ชิ้น หมายเลข (เมื่อมองจากหน้าตู้):
 
```
             ซ้าย   กลาง   ขวา
  หลังตู้     ช่องหย่อน     [8]    [7]
             [6]    [5]    [4]
  หน้าตู้     [3]    [2]    [1]
```
 
**จุด home** ของเครื่องจริงคือ**เหนือช่องหย่อน Z บนสุด** และตำแหน่งทุกจุดวัดเทียบจากจุดนี้
 
---
 
## 3. Installation
 
### 3.1 สิ่งที่ต้องมี
 
* Ubuntu 24.04 + ROS 2 Jazzy
* Gazebo Harmonic (สำหรับ sim)
* Docker (สำหรับ micro-ROS agent บนเครื่องจริง)
* STM32CubeIDE (สำหรับ build/flash firmware)
 
### 3.2 ติดตั้ง dependency
 
```bash
sudo apt update
sudo apt install -y \
 ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher \
 ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2 \
 ros-jazzy-usb-cam ros-jazzy-cv-bridge ros-jazzy-image-transport-plugins \
 ros-jazzy-rqt-image-view v4l-utils python3-opencv python3-numpy
 
# micro-ROS agent (เครื่องจริง)
docker pull microros/micro-ros-agent:jazzy
 
# ให้ผู้ใช้เปิดพอร์ต serial ได้ (logout/login หลังรัน)
sudo usermod -aG dialout $USER
```
 
### 3.3 Build workspace
 
```bash
mkdir -p ~/Project && cd ~/Project
git clone <URL ของ repository นี้> claw_ws
cd claw_ws
colcon build
source install/setup.bash
```
 
ทดสอบตรรกะ state machine โดยไม่ต้องเปิด Gazebo หรือเครื่องจริง:
 
```bash
python3 src/claw_control/test/fake_world_test.py     # ต้องขึ้น PASS
```
 
### 3.4 Firmware STM32
 
1. เปิดโปรเจกต์ `final_project` ใน STM32CubeIDE
2. ตรวจค่าใน `Core/Inc/claw_config.h`
 
  | ค่า | ค่าที่ใช้ | ความหมาย |
  |---|---|---|
  | `ROS_DOMAIN_ID` | `33` | ต้องตรงกับ `ROS_DOMAIN_ID` บน PC |
  | `ROS_NODE_NAME` | `"claw_hw_node"` | ชื่อ node บนบอร์ด |
  | `BENCH_TEST_NO_LIMITS` | `1` | ไม่ใช้ limit switch: home = ตำแหน่งปัจจุบัน |
  | `BENCH_HOME_X_M`, `_Y_M`, `_Z_M` | `0.0f` | ค่าที่ตั้งให้ตำแหน่ง home |
  | `MICROSTEP_PER_REV` | `1600.0f` | ต้องตรงกับ DIP switch ของ DM542 |
  | `SERVO_US_CLOSED`, `SERVO_US_PER_RAD` | `868`, `+636.6` | สูตรแปลงมุม rad เป็น pulse servo |
 
3. Build แล้วกด **Run** เพื่อ flash ลงบอร์ด ให้ใน Console ขึ้น `Download verified successfully`
 
---
 
## 4. การรันระบบ
 
### 4.1 รันใน Simulation (Gazebo)
 
ทุก terminal ให้ใส่:
 
```bash
cd ~/Project/claw_ws && source install/setup.bash
export ROS_DOMAIN_ID=34
unset FASTDDS_BUILTIN_TRANSPORTS
ros2 daemon stop
```
 
| Terminal | คำสั่ง | สิ่งที่เปิด |
|---|---|---|
| 1 | `ros2 launch claw_gazebo sim.launch.py` | Gazebo + `ros_gz_bridge` + `gz_claw_hw` + `robot_state_publisher` (รอให้ gripper เลื่อนไปเหนือช่องหย่อน) |
| 2 | `ros2 launch claw_control control.launch.py sim:=true` | `claw_task_manager`, `gantry_motion_server`, `gripper_server`, `snack_aligner` |
| 3 | `ros2 run claw_control claw_keyboard --ros-args -p layout:=sim` | สำหรับกรอกค่าตำแหน่งขนมที่ต้องการ (กรอกเลข 1-8) |
| 4 (ถ้าต้องการดูกล้องใน sim) | `ros2 run rqt_image_view rqt_image_view` | ดูภาพ `/vision/debug_image` |
 
> sim ใช้ `ROS_DOMAIN_ID=34` เพื่อไม่ให้ชนกับเครื่องจริงที่ใช้ 33
 
### 4.2 รันกับเครื่องจริง
 
**ก่อนเริ่มทุกครั้ง:** ตัดไฟมอเตอร์ → ดันหัวคีบไปตำแหน่ง home (เหนือช่องหย่อน) ยกแกน Z ขึ้นบนสุด → เปิดไฟมอเตอร์ → เสียบ USB บอร์ด และกล้อง
 
ทุก terminal (ยกเว้น Terminal 1) ใส่ 3 บรรทัดนี้ก่อน:
 
```bash
cd ~/Project/claw_ws && source install/setup.bash
export ROS_DOMAIN_ID=33
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
```
 
**Terminal 1: micro-ROS agent** (ต้องมี agent ตัวเดียว เช็กด้วย `docker ps`)
 
```bash
docker run -it --rm --net=host --ipc=host --privileged -v /dev:/dev \
 microros/micro-ros-agent:jazzy serial --dev /dev/ttyACM0 -b 115200
```
 
รอจนขึ้น `session established` ถ้าไม่ขึ้นให้กด Reset บอร์ด
 
**Terminal 2: ระบบควบคุม**
 
```bash
ros2 launch claw_control control.launch.py camera:=false
```
 
**Terminal 3: กล้อง**
 
```bash
v4l2-ctl --list-devices                                        # หาเลข /dev/videoN ของกล้อง USB
ros2 launch claw_vision camera.launch.py video_device:=/dev/video2
```
 
**Terminal 4: คีย์บอร์ด**
 
```bash
ros2 run claw_control claw_keyboard
```
 
**Terminal 5: ดูภาพกล้อง**
 
```bash
ros2 run rqt_image_view rqt_image_view        # เลือก /vision/debug_image
```
 
check ว่าเชื่อมต่อครบ:
 
```bash
ros2 topic echo /gantry/status --once           # 0 = ยังไม่ home, 1 = พร้อม
ros2 topic echo /joint_states --once            # ตำแหน่ง x, y, z
ros2 topic hz /camera/image_raw/compressed      # ประมาณ 15 Hz
```
 
### 4.3 การสั่งงาน
 
ในหน้าต่าง `claw_keyboard`:
 
| พิมพ์ | ผล |
|---|---|
| `1`–`8` แล้ว Enter | คีบขนมที่ตำแหน่งหมายเลขนั้น ๆ |
| `col row` เช่น `2 3` | คีบช่องตามคอลัมน์และแถว |
| กด Ctrl+C (ระหว่างหุ่นทำงาน) | หยุดงาน (`/claw/stop`) |
| `q` | ออกจากโปรแกรม |
 
ระหว่างทำงานหน้าต่างจะแสดงสถานะ เช่น `... ALIGN`, `... LIFT` และจบด้วยผล เช่น `(2,2) picked {...}`
 
คำสั่งอื่นจาก command line:
 
```bash
ros2 service call /claw/start std_srvs/srv/Trigger          # คีบทุกช่องอัตโนมัติ
ros2 service call /claw/stop std_srvs/srv/Trigger           # หยุดงาน
ros2 service call /vision/learn_floor std_srvs/srv/Trigger  # ให้กล้องจำสีพื้นใหม่ (ก้ามกาง ไม่มีขนมใต้ก้าม)
ros2 topic pub --once /gantry/stop std_msgs/msg/Empty "{}"  # หยุดฉุกเฉินที่บอร์ดโดยตรง
```
 
### 4.4 ปิดระบบ
 
1. ให้ gripper กลับไปตำแหน่งเหนือช่องหย่อน
2. กด Ctrl+C ย้อนลำดับ: keyboard → กล้อง → control → agent
3. ตัดไฟมอเตอร์
 
> **ข้อควรระวัง:** หลังถอด USB บอร์ด/ขยับ gripper ด้วยมือ/กด stop กลางงาน หรือมอเตอร์รันเกินราง ต้องดัน gripper กลับเหนือช่องหย่อนแล้ว home ใหม่ (`ros2 topic pub --once -w 1 /gantry/home_cmd std_msgs/msg/Empty "{}"`)
 
---
 
## 5. System architecture
 
### 5.1 Package
 
| แพ็กเกจ | ภาษา | เนื้อหา |
|---|---|---|
| `claw_interfaces` | CMake | Custom service `PickAt`, `GripperCommand` และ action `MoveTo` |
| `claw_control` | Python | `claw_keyboard`, `claw_task_manager` (+ `task_logic.py`), `gantry_motion_server`, `gripper_server`, `control.launch.py`, ไฟล์ yaml |
| `claw_vision` | Python | `snack_aligner` (+ `detector.py`), `camera.launch.py`, ไฟล์ yaml ของกล้อง |
| `claw_description` | CMake | URDF/xacro, mesh ของก้ามคีบ, RViz config |
| `claw_gazebo` | Python | `gz_claw_hw`, world `claw_world.sdf`, config bridge, `sim.launch.py` |
| firmware `final_project` | C (STM32CubeIDE) | `/claw_hw_node` บน STM32G474RE ใช้ micro-ROS + FreeRTOS |
 
### 5.2 Node
 
| Node | Sim | Real | หน้าที่ |
|---|:---:|:---:|---|
| `/claw_keyboard`  | / | / | รับเลขชิ้นขนมจากผู้ใช้ เรียก `/claw/pick_at` แสดงสถานะและผล |
| `/claw_task_manager` | / | / | state machine คุมลำดับงานทั้งหมด |
| `/gantry_motion_server` | / | / | action server `MoveTo` ส่งตำแหน่งให้บอร์ดแล้วเฝ้าจนถึง ตรวจ stall และ timeout |
| `/gripper_server` | / | / | service กาง/หุบก้าม แปลงเป็นมุม servo |
| `/snack_aligner` | / | / | หาซองขนมในภาพ คำนวณระยะเยื้องจากกลางก้าม |
| `/claw_hw_node` | – | / | firmware บน STM32: เมตร → step ขับ stepper motor และ servo รายงานตำแหน่ง |
| `micro_ros_agent` | – | / | เชื่อม USB serial ↔ ROS 2 DDS |
| `/usb_cam` | – | / | อ่าน webcam ส่งภาพ JPEG |
| `/gz_claw_hw` | / | – | แทนบอร์ดใน sim: รับ topic ชุดเดียวกับบอร์ด สั่งข้อต่อใน Gazebo |
| Gazebo + `ros_gz_bridge` | / | – | จำลองฟิสิกส์ และกล้อง แปลง topic ระหว่าง Gazebo ↔ ROS 2 |
| `/robot_state_publisher` | / | – | ส่ง URDF และ TF |
 
### 5.3 Topic
 
| Topic | Type | Publisher → Subscriber | ใช้ทำอะไร |
|---|---|---|---|
| `/claw/state` | `std_msgs/String` (latched) | task manager → keyboard | ชื่อ state ปัจจุบัน ส่งเมื่อเปลี่ยน |
| `/claw/result` | `std_msgs/String` (latched) | task manager → keyboard | ผลงาน: `picked` / `missed` / `no_snack` / `stopped` / `error` |
| `/gantry/cmd_position` | `geometry_msgs/Point` | motion server → บอร์ด | ตำแหน่งเป้าหมาย (เมตร) |
| `/gantry/home_cmd` | `std_msgs/Empty` | motion server → บอร์ด | สั่ง home |
| `/gantry/stop` | `std_msgs/Empty` | task manager, motion server → บอร์ด | หยุดทุกแกน |
| `/gantry/status` | `std_msgs/UInt8` | บอร์ด → motion server | 0 NOT_HOMED, 1 IDLE, 2 MOVING, 3 HOMING, 4 ERROR |
| `/joint_states` | `sensor_msgs/JointState` | บอร์ด / bridge → motion server, aligner | ตำแหน่ง x, y, z และมุมก้าม (20 Hz) |
| `/gripper/cmd_angle` | `std_msgs/Float32` | gripper server → บอร์ด | มุมก้าม (rad, 0 = หุบ) |
| `/gripper/force` | `std_msgs/Float32` | gz_claw_hw → gripper server | แรงบีบจำลอง (sim) |
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | usb_cam → aligner | ภาพกล้องจริง |
| `/camera/image_raw` | `sensor_msgs/Image` | bridge → aligner | ภาพกล้องใน sim |
| `/vision/snack_offset` | `geometry_msgs/PointStamped` | aligner → task manager | ซองเยื้องจากกลางก้ามกี่เมตร |
| `/vision/aligned` | `std_msgs/Bool` | aligner → (debug) | เช็คกึ่งกลางของ gripper กับกึ่งกลางซองขนมว่าตรงพอแล้วหรือยัง |
| `/vision/debug_image` | `sensor_msgs/Image` | aligner → rqt | ภาพพร้อมกรอบ ROI (ตัดส่วนที่เห็นก้าม gripper ออกไป)และผลการตรวจจับบนหน้าต่างที่แสดงภาพกล้อง |
| `/sim/{x,y,z,jaw}_cmd` | `std_msgs/Float64` | gz_claw_hw → bridge | ตำแหน่งแต่ละแกนใน Gazebo (sim) |
 
### 5.4 Service และ Action
 
| ชื่อ | ชนิด | Client → Server | ใช้ทำอะไร |
|---|---|---|---|
| `/claw/pick_at` | Service `PickAt` | keyboard → task manager | ขอคีบช่อง (col, row) ตอบทันทีว่ารับงานไหม |
| `/claw/start` | Service `std_srvs/Trigger` | CLI → task manager | คีบทุกช่องอัตโนมัติ |
| `/claw/stop` | Service `std_srvs/Trigger` | keyboard → task manager | หยุดงาน |
| `/gantry/home` | Service `std_srvs/Trigger` | task manager → motion server | home แล้วรอจนเสร็จ |
| `/gripper/command` | Service `GripperCommand` | task manager → gripper server | กาง / หุบ / ตั้งมุม แล้วรอ servo เข้าที่ |
| `/vision/learn_floor` | Service `std_srvs/Trigger` | CLI → aligner | จำสีพื้นตู้ใหม่ |
| `/gantry/move_to` | **Action** `MoveTo` | task manager → motion server | เลื่อนไปตำแหน่งเป้าหมาย มี feedback ระยะที่เหลือ ยกเลิกได้ |
 
### 5.5 Custom Interfaces
 
**`claw_interfaces/srv/PickAt`**
```
int32 col        # 1 = ซ้าย, 2 = กลาง, 3 = ขวา (มองจากหน้าตู้)
int32 row        # 1 = หน้า, 2 = กลาง, 3 = หลัง
---
bool accepted
string message
```
 
**`claw_interfaces/srv/GripperCommand`**
```
uint8 OPEN=0
uint8 CLOSE=1
uint8 ANGLE=2
uint8 mode
float32 angle    # rad ใช้เมื่อ mode = ANGLE
---
bool success
bool grasped     # แรงบีบเกินเกณฑ์หลังหุบ (sim)
float32 force
```
 
**`claw_interfaces/action/MoveTo`**
```
geometry_msgs/Point target     # เมตร (z: 0 = บนสุด, ลบ = ลง)
float32 max_speed
---
bool success
string message
geometry_msgs/Point final_position
---
geometry_msgs/Point current_position
float32 distance_remaining
```
 
### 5.6 System Diagram
 
**Simulation (Gazebo)**

<p align="center">
  <img src="system_architecture_sim.png" width="100%" alt="System architecture simulation">
</p>

**เครื่องจริง**

<p align="center">
  <img src="system_architecture_real.png" width="100%" alt="System architecture real machine">
</p>
เส้นสีเขียว = topic, สีฟ้า = service, สีส้ม = action · กล่องขาว = เขียนเอง, กล่องเทาเส้นประ = แพ็กเกจสำเร็จรูป
 
**เส้นทางคำสั่งตำแหน่ง (เครื่องจริง):** ผู้ใช้ส่ง (col, row) → `claw_task_manager` แปลงเป็นเมตรจาก `grid_x`, `grid_y` → action `/gantry/move_to` → `gantry_motion_server` → topic `/gantry/cmd_position` → `micro_ros_agent` → firmware แปลงเมตรเป็นสเต็ป (`STEPS_PER_M`) → DM542 → มอเตอร์ → firmware ส่ง `/joint_states` และ `/gantry/status` กลับ → motion server ตอบ action ว่าถึงแล้ว
 
---
 
## 6. ลำดับการทำงาน (State Machine)
 
`claw_task_manager` ไล่สถานะต่อไปนี้ทุก 50 ms แต่ละสถานะสั่งงาน 1 อย่าง แล้วรอผลตอบกลับก่อนไปสถานะถัดไป
 
| State | ทำอะไร | ใช้ |
|---|---|---|
| `HOMING` | ตั้งจุดอ้างอิง (ครั้งแรกของ session) | service `/gantry/home` |
| `NEXT` | เลือกช่องเป้าหมาย | – |
| `OPEN` | กางก้าม (ให้กล้องมองผ่านช่องระหว่างก้าม) | service `/gripper/command` |
| `MOVE_ABOVE` | ไปเหนือช่อง Z บนสุด | action `/gantry/move_to` |
| `ALIGN` | อ่านระยะเยื้องจากกล้อง แล้วเลื่อนแก้ (สูงสุด 4 รอบ) | topic `/vision/snack_offset` + action |
| `DESCEND` | ลงไปที่ `z_pick` | action |
| `CLOSE` | หุบก้าม | service |
| `LIFT` | ยกขึ้น | action |
| `MOVE_DROP` → `LOWER_DROP` | ไปเหนือช่องหย่อน แล้วลดระดับ | action |
| `RELEASE` → `RAISE` | กางก้ามปล่อยซอง แล้วยกขึ้น | service + action |
| `RETURN` → `VERIFY` | กลับไปดูช่องเดิม ถ้ายังเห็นซอง = พลาด → กลับไป `ALIGN` | action + topic |
| `PARK` → `IDLE` | จอดเหนือช่องหย่อน รองานถัดไป | action |
 
ทุกครั้งที่ state เปลี่ยนจะส่ง `/claw/state` และเมื่อจบงานส่ง `/claw/result`
 
---
 
## 7. Vision
 
`snack_aligner` ใช้การประมวลผลภาพแบบดั้งเดิมด้วย OpenCV
 
1. ตัดเฉพาะ ROI (ช่องระหว่างก้าม)
2. แปลงเป็นปริภูมิสี **CIELAB** แล้ววัดความต่างของสีจากสีพื้นที่เรียนรู้ไว้ (`floor_lab`) ให้น้ำหนักช่องความสว่างน้อยลงเพื่อลดผลของแสง
3. ตัดเงา แล้วใช้ morphology (open/close) ทำความสะอาด mask
4. หา contour ที่ขนาดใกล้เคียงซองขนม แล้วหาจุดกึ่งกลาง
5. แปลงพิกเซลเป็นเมตรจากความสูงของเลนส์ (จาก `z_joint` ใน `/joint_states`) และค่าเลนส์ ชดเชย bias และทิศของกล้อง
6. หาค่ามัธยฐาน 5 เฟรมล่าสุด แล้วส่ง `/vision/snack_offset`
 
กล้องล็อก exposure ที่ 10 ms และตั้ง power line frequency 50 Hz เพื่อกันภาพกะพริบจากไฟห้อง
 
---
 
## 8. การตั้งค่าพารามิเตอร์
 
สามารถกำหนดใหม่ได้จากไฟล์ yaml 
 
**`claw_control/config/claw_params_real.yaml`** (เครื่องจริง) และ `claw_params.yaml` (sim)
 
| พารามิเตอร์ | ค่า (จริง) | ความหมาย |
|---|---|---|
| `grid_x` | `[0.000, 0.065, 0.100]` | ตำแหน่ง X ของคอลัมน์ 1, 2, 3 (ค่าที่สั่ง) |
| `grid_y` | `[0.105, 0.065, 0.000]` | ตำแหน่ง Y ของแถว 1, 2, 3 |
| `blocked_cells` | `[1, 3]` | ช่องหย่อน (col, row) ห้ามคีบ |
| `drop` | `[0.0, 0.0]` | ตำแหน่งเหนือช่องหย่อน (= home) |
| `z_pick` | `-0.06` | ความลึกตอนลงคีบ |
| `z_drop` | `-0.045` | ความลึกตอนลงหย่อน |
| `align_tol` | `0.003` | เยื้องไม่เกินเท่านี้ถือว่าตรงแล้ว (m) |
| `align_max_iter` | `4` | จำนวนรอบ ALIGN สูงสุด |
| `max_attempts` | `0` | 0 = ลองช่องเดิมจนกว่าจะคีบได้ |
| `park_after_job` | `true` | จบงานแล้วกลับไปจอดเหนือช่องหย่อน |
 
**`claw_vision/config/snack_aligner.yaml`** (กล้องจริง)
 
| พารามิเตอร์ | ความหมาย |
|---|---|
| `roi` | กรอบพื้นที่ที่ใช้ตรวจ `[x0, y0, x1, y1]` สัดส่วนของภาพ |
| `floor_lab` | สีพื้นตู้ (เปลี่ยนด้วย `/vision/learn_floor`) |
| `diff_thresh`, `l_weight`, `shadow_margin` | เกณฑ์แยกซองออกจากพื้นและเงา |
| `bag_size_m` | ขนาดซองโดยประมาณ (m) |
| `bias_x`, `bias_y` | ชดเชยตำแหน่งกล้องที่ไม่ตรงกลางก้าม |
| `rotate_180`, `flip_y`, `scale_x`, `scale_y` | แปลงทิศและสเกลของกล้องให้ตรงกับแกนเครื่อง |
| `smooth_n` | จำนวนเฟรมที่ใช้หาค่ามัธยฐาน |
 
 
---

