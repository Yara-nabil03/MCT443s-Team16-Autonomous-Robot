# MCT443s Autonomous Mobile Robot — Final Integration, Deployment & Test Guide

This guide covers the complete end-to-end hardware and software pipeline:
- **Low-level controller (ESP32)**: `hardware/esp32_low_level/` (100 Hz 2-DOF PI+FF motors + encoders + MPU-6050 IMU + Core-0 ultrasonic + BLE dashboard + 20 Hz ROS 2 USB bridge)
- **High-level controller (Raspberry Pi 4, Ubuntu 24.04 + ROS 2 Jazzy)**: `ros2_ws/src/autonomous_lane/` (Pi Camera 5MP Rev 1.3 + adaptive black-tape lane detector + `esp32_bridge.py` + Task 1 & Task 2 controllers)
- **Simulation & Bonus**: Gazebo Harmonic (`task1.launch.py` / `task2.launch.py`) + MATLAB/Simulink (`matlab_simulation/`) and Simscape Multibody (`robotauto_solid/`) bonus models

---

## Step 1 — Flash & Verify the ESP32 Low-Level Firmware

1. Copy these files from `hardware/esp32_low_level/` into your Arduino sketch folder:
   - `esp32_low_level.ino`
   - `motor_driver.h`, `motor_driver.cpp`
   - `imu_mpu6050.h`, `imu_mpu6050.cpp`
   - `ultrasonic_sensor.h`, `ultrasonic_sensor.cpp`
2. In **Arduino IDE**:
   - Select your ESP32 board.
   - Set **Tools → Partition Scheme → `Huge APP (3MB No OTA/1MB SPIFFS)`**.
   - Click **Upload**.
3. Open **Serial Monitor** (`115200` baud) with the robot **stationary for 3 seconds** and verify:
   - `[INIT] MotorDriver OK | Vbat=11.xx V`
   - `[INIT] MPU-6050 OK` and `[CAL] OK`
   - `[INIT] Ultrasonic OK`
   - `[INIT] BLE UART ready | Advertised as 'MCT443s-AMR'`
4. *(Optional standalone check)* Open `hardware/esp32_low_level/bluetooth_dashboard.html` in Chrome/Edge, connect to **`MCT443s-AMR`**, lift the wheels off the floor, and verify both wheels spin forward on **FWD** and ultrasonic reacts to a hand/box.

---

## Step 2 — Deploy & Build the ROS 2 Package on Raspberry Pi 4

Connect the ESP32 to the Raspberry Pi 4 via USB cable, then SSH into the Pi from your Ubuntu laptop (use your own Pi user name and IP address):

```bash
ssh <user>@<PI_IP>
```

### 2.1 One-time serial & permission setup on the Pi
```bash
sudo apt update
sudo apt install -y python3-serial
sudo usermod -aG dialout $USER
# Log out and SSH back in once so the dialout group takes effect
ls /dev/ttyUSB* /dev/ttyACM*
```
Note whether the ESP32 appears as `/dev/ttyUSB0` or `/dev/ttyACM0`.

### 2.2 Copy the updated `autonomous_lane` package from your laptop to the Pi
From your **laptop** (inside the project folder):
```bash
scp -r ros2_ws/src/autonomous_lane <user>@<PI_IP>:~/ros2_ws/src/
```

### 2.3 Build on the Raspberry Pi
```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select autonomous_lane
source install/setup.bash
```

### 2.4 Verify ROS 2 network discovery on BOTH Pi and Laptop (`~/.bashrc`)
```bash
export ROS_DOMAIN_ID=43
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
```
Reload on both machines:
```bash
source ~/.bashrc && ros2 daemon stop && ros2 daemon start
```

---

## Step 3 — Camera & Black-Tape Calibration Test (Motors OFF)

Place the robot centered inside a real 40 cm black electrical-tape lane on your test floor.

**On Raspberry Pi (SSH Terminal 1):**
```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch autonomous_lane hardware_camera_check.launch.py
```

**On Laptop (Terminal 1 — Live Visual Dashboard over Wi-Fi):**
```bash
export ROS_DOMAIN_ID=43
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export ADAPTIVE_TAPE=1 DARK_THRESH=85 DARK_DROP=38 SCANLINE_FRAC=0.85 CAMERA_FLIP=0
python3 ros2_ws/src/autonomous_lane/control/sensor_dashboard.py 2 --compressed
```

### What to check on the Dashboard
- **Image right-side up?** If upside down, pass `camera_flip:=1` on the Pi and `CAMERA_FLIP=1` on the laptop.
- **Green dots on BOTH left & right black tapes?**
  - If tapes are missed in bright light -> raise `dark_thresh:=110` or lower `dark_drop:=25`.
  - If floor shadows trigger false orange dots -> lower `dark_thresh:=65` or raise `dark_drop:=45`.
  - If the camera sees too far ahead or hits the chassis -> adjust `scanline_frac:=0.75` (higher up in image) or `0.90` (closer to robot).
- Verify **`LANE DETECTED`** stays green and **`Lane error`** goes positive when you shift the robot left and negative when you shift it right (or check sign with the wheels lifted in Step 4).

Press `Ctrl+C` on the Pi once camera detection is solid.

---

## Step 4 — Verify Full Hardware Bridge (Wheels OFF the Ground!)

Lift the robot on a stand so the wheels spin freely without touching the floor. Keep the robot **still for 4 seconds** after launching while the ESP32 completes its MPU-6050 gyro calibration.

**On Raspberry Pi (SSH Terminal 1):**
```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch autonomous_lane hardware_task2.launch.py serial_port:=/dev/ttyUSB0
```

**On Laptop (Terminal 2 — Verify all ROS 2 topics are live):**
```bash
ros2 topic list
# Expected:
#   /cmd_vel
#   /demo/controller_status
#   /esp32/battery_v
#   /front_center/scan
#   /imu/data
#   /lane_camera/image
#   /lane_camera/image/compressed
#   /odom
#   /road/front
#   /road/lane
```
Check sensor streams:
```bash
ros2 topic echo /esp32/battery_v --once
ros2 topic echo /road/front --once
ros2 topic echo /demo/controller_status --once
```
Wait until `/demo/controller_status` prints **`Ready - call /start_run`** (the robot must see both tapes so `LANE DETECTED` is green!).

Then test arming on the stand:
```bash
ros2 service call /start_run std_srvs/srv/Trigger '{}'
```
- Both wheels should spin smoothly forward.
- Put a cardboard box ~80 cm in front of the ultrasonic -> watch the controller print **`Changing lane`** and steer smoothly left!
- Put the box `< 24 cm` -> wheels stop immediately (`Obstacle too close`).
- Press `Ctrl+C` in Pi Terminal 1 -> ESP32 immediately stops the motors.

---

## Step 5 — Floor Run: Task 1 (10 m Single-Lane Following)

1. Place the robot centered at the start of the 40 cm × 10 m lane and keep it still.
2. **On Pi:**
   ```bash
   ros2 launch autonomous_lane hardware_task1.launch.py serial_port:=/dev/ttyUSB0 race_speed:=0.45
   ```
   *(Add `camera_flip:=1` or your tuned `dark_thresh:=...` from Step 3 if needed.)*
3. **On Laptop** (optional live monitor):
   ```bash
   python3 ros2_ws/src/autonomous_lane/control/sensor_dashboard.py 1 --compressed
   ```
4. Once status says `Ready - call /start_run`, start the run:
   ```bash
   ros2 service call /start_run std_srvs/srv/Trigger '{}'
   ```
5. **Tuning for speed bonus (Section 7.4)**: Once stable at `0.45 m/s` with zero tape touches, increase gradually (`race_speed:=0.52`, up to `0.60`).
6. Press `Ctrl+C` on the Pi between runs to reset odometry cleanly.

---

## Step 6 — Floor Run: Task 2 (10 m Two-Lane Obstacle Avoidance)

1. Place obstacles at **4 m (right lane)** and **8 m (left lane)** per the course spec.
2. Place the robot centered in the **right lane** at the start and keep it still.
3. **On Pi:**
   ```bash
   ros2 launch autonomous_lane hardware_task2.launch.py serial_port:=/dev/ttyUSB0 race_speed:=0.45 switch_speed:=0.32 trigger_max:=1.35
   ```
4. Once status says `Ready - call /start_run`:
   ```bash
   ros2 service call /start_run std_srvs/srv/Trigger '{}'
   ```
5. **Quick tuning tips**:
   - Switches too early / too late? Adjust `trigger_max:=1.20` (later) or `1.50` (earlier).
   - Too fast during S-curve? Lower `switch_speed:=0.26`.
   - Record **3 runs per task** (completion time + tape touches) for your Technical Report!

---

## Step 7 — Safe Shutdown

Always shut down the Raspberry Pi safely before unplugging power:
```bash
sudo shutdown -h now
```
Wait for the green LED to stop blinking before disconnecting USB-C power.

---

## Troubleshooting

| Problem | What to do |
|---|---|
| `/start_run` says it is waiting for the camera or IMU | The camera must see both black tapes (`LANE DETECTED` is green), and `/odom` and `/road/front` must be live |
| `[FAULT] MotorDriver I2C fault!` | Turn on the 12 V motor battery (USB powers only the ESP32). Check SDA = 21, SCL = 22 and the common GND |
| No such file `/dev/ttyUSB0` | Run `ls /dev/ttyUSB* /dev/ttyACM*` on the Pi and pass the right one, e.g. `serial_port:=/dev/ttyACM0` |
| Tape missed or detected wrongly | Brighter floor: `dark_thresh:=105`. Shadows: `dark_drop:=45`. Camera aim: `scanline_frac:=0.75` to `0.90` |
| Dashboard stays on "Waiting for camera" | Check that `ROS_DOMAIN_ID=43` and `SUBNET` are set on both machines, and that the firewall is not blocking them |

## Safety

- Do not run `do-release-upgrade` on the Pi: ROS 2 Jazzy needs Ubuntu 24.04.
- Always run `sudo shutdown -h now` and wait for the green LED before unplugging the Pi.
- Connect or remove the camera ribbon cable only when the Pi is powered off.
