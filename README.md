# Loon Python SDK

Official Python SDK for communicating with and controlling the **Loon Industries robotic arm**.

Python APIs for both **WebSocket (WiFi)** and **Serial (USB)** communication, supporting direct joint angle commands, Cartesian pose control (Inverse Kinematics), motor homing, motor settings, and real-time telemetry streaming.

---

## Features

- **Dual Transports**: Seamlessly switch between WiFi WebSocket (`ws://...`) and USB Serial (`/dev/ttyUSB0` or `COM3`).
- **Joint & IK Control**: Command direct joint angles or stream Cartesian end-effector coordinates solved by the on-board IK engine.
- **Real-Time Telemetry**: Every motor's angle, target, speed, PID gains and CAN state, plus the forward-kinematics end-effector pose, in one snapshot ~5 times a second.
- **Motor Settings**: Read and change each motor's gains, speed, current and homing with one config object, live or saved on the arm.

---

## Installation

```bash
pip install loon-python-sdk
```

Or install locally in editable mode:

```bash
git clone https://github.com/LoonIndustries/loon_python_sdk.git
cd loon_python_sdk
pip install -e .
```

---

## Quickstart

### 1. Control Over WiFi (WebSocket)

```python
from loon_python_sdk import Loon5Arm

# Connect to the ESP32 access point (default: 192.168.4.1)
arm = Loon5Arm.from_websocket("ws://192.168.4.1:80/ws")
arm.start()

# 1. Command the five motor joints (degrees) plus the claw servo in one call
#    (the claw is a servo, not one of the CAN motors)
arm.set_joint_angles(base=0.0, shoulder=20.0, elbow=45.0, wrist=-15.0, twist=0.0, claw=50.0)

# 2. Command an individual motor angle
arm.set_angle(can_id=1, degrees=45.0)  # Rotate the base

# 3. Disconnect
arm.close()
```

### 2. Control Over USB (Serial)

```python
from loon_python_sdk import Loon5Arm

# Connect via USB serial (same commands and telemetry as WiFi)
arm = Loon5Arm.from_serial("/dev/ttyUSB0", baudrate=115200)
arm.show_device_log = True  # optional: print the ESP32's debug log, which shares the port
arm.start()

# Home arm motors 2, 3, and 4 in sequence
arm.home_arm()

arm.close()
```

### 3. Cartesian Pose Control (Inverse Kinematics)

```python
# Command end-effector pose (x, y, z, roll, pitch, yaw, grip)
# The tool goes there in a straight line; the ESP32's on-board IK solver computes
# the joint angles along the way. If there is no straight path, the joints turn
# directly to the pose (straight_only=True refuses the move instead)
arm.set_pose(x=200.0, y=0.0, z=150.0, roll=0.0, pitch=15.0, yaw=0.0, grip=30.0)

# Change only the height; everything else holds still
arm.update_pose(z=180.0)
```

#### Jogging (gamepads, keyboards)

Streaming many small position steps makes the motors re-plan constantly and
crawl. For a held stick, jog instead: one command per speed change, and the
motor runs smoothly toward the target until you stop it.

```python
# Run the base toward +172 deg (its limit) at 45 deg/s. Repeat at least every
# arm.JOG_TIMEOUT_S (0.5 s) while it should keep going: repeats cost no CAN
# traffic, and the ESP32 stops a jog that isn't refreshed.
arm.jog(can_id=1, target_deg=172.0, speed_deg_s=45.0)
arm.stop_jog(1)  # decelerate to a stop where it is

# NaN in set_joint_angles leaves that motor alone, e.g. to move only the claw:
arm.set_joint_angles(*[float("nan")] * 5, claw=80.0)
```

### 4. Listening to Real-Time Telemetry

The arm broadcasts a telemetry snapshot about 5 times a second: every motor plus
the end-effector pose computed from those motor positions (forward kinematics).

```python
def on_telemetry(t):
    for can_id, m in t.motors.items():
        print(f"Motor {can_id}: pos={m.position_deg:.1f}°, speed={m.speed_rpm:.1f} RPM")
    print(f"Tool at x={t.pose.x:.1f} y={t.pose.y:.1f} z={t.pose.z:.1f}")

arm = Loon5Arm.from_websocket("ws://192.168.4.1:80/ws", on_telemetry=on_telemetry)
arm.start()
```

Or poll the latest snapshot instead of using callbacks:

```python
t = arm.get_telemetry()          # ArmTelemetry, or None before the first frame
print(t.pose.x, t.pose.y, t.pose.z)
print(t.motors[2].position_deg)  # keyed by CAN id
```

---

### 5. Motor Settings

Each motor's settings are one `MotorConfig`, stored on the ESP32 in `loon_config.json`:
PID gains, speed and acceleration, working current, homing, and gravity compensation.

```python
config = arm.get_motor_config(2)
print(config.velocity, config.kp)

arm.update_motor_config(2, velocity=300)                       # change it and save it
arm.update_motor_config(2, kp=260, ki=100, save=False)         # until the ESP32 reboots
arm.update_motor_config(2, home_speed=50, home_current=600)

config.working_current_ma = 1500
arm.set_motor_config(2, config)                                # replace all of it
arm.get_config()                                               # all motors, keyed by CAN id
```

Saving stores all of that motor's current settings, including earlier changes
made with `save=False`. This needs firmware
version 2 or later.

The WiFi network the arm joins, from its next restart:

```python
arm.set_wifi("My network", "password")
arm.get_wifi()                      # "My network"; the arm doesn't give out the password
```

### 6. Emergency Stop

```python
arm.emergency_stop()        # every motor stops where it is and holds; homing is cancelled
arm.clear_emergency_stop()  # until then the arm refuses to move, for every client
```

This is a software stop: it needs the connection and the ESP32 to work. Keep the
power switch within reach.

### 7. Other Motor Commands

```python
arm.enable_motor(2, False)          # freewheel (True holds torque); also cancels homing
arm.zero_motor(2)                   # current position becomes the motor's zero
arm.home_motor(2)                   # home one motor
arm.set_angle(2, 20, velocity_rpm=300, accel=100)  # one move at its own speed
arm.request_telemetry()             # an immediate snapshot instead of waiting ~200 ms
arm.send_log("calibration start")   # printed on the ESP32's serial console
```

Telemetry is too slow to see how a motor responds to a move. `read_position()`
asks one motor directly, so you can sample it as fast as the connection allows:

```python
position_deg, time_us = arm.read_position(2)
```

### 8. Updating the Firmware

```python
arm.update_firmware("loon-firmware.zip",
                    on_progress=lambda stage, fraction: print(stage, f"{fraction:.0%}"))
```

This works over WiFi and USB, whichever `arm` is connected with, and keeps the
arm's settings. The arm restarts, so rest it on something first.

Updating over USB needs Python 3.10 or later. If an arm doesn't start any more, repair it over USB, without
calling `start()` first:

```python
Loon5Arm.from_serial("/dev/ttyUSB0").update_firmware("loon-firmware.zip")
```

### Upgrading from 0.0.x

The SDK now only has the arm's basic commands. These were removed:

| Removed | Use instead |
| --- | --- |
| `set_pid`, `save_pid`, `set_working_current`, `config_homing` | `update_motor_config(can_id, ...)` |
| `read_pid` | `get_motor_config(can_id)`, or `kp`/`ki`/`kd`/`kv` in the telemetry |
| `step_test`, `analyze_step` | `set_angle()` and `read_position()`; the Loon app has a step test |

## License

This project is licensed under the [Apache-2.0 License](LICENSE).
