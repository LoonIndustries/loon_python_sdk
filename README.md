# Loon Python SDK

Official Python SDK for communicating with and controlling the **Loon Industries robotic arm**.

Python APIs for both **WebSocket (WiFi)** and **Serial (USB)** communication, supporting direct joint angle commands, Cartesian pose control (Inverse Kinematics), motor homing, PID gain configuration, and real-time telemetry streaming.

---

## Features

- **Dual Transports**: Seamlessly switch between WiFi WebSocket (`ws://...`) and USB Serial (`/dev/ttyUSB0` or `COM3`).
- **Joint & IK Control**: Command direct joint angles or stream Cartesian end-effector coordinates solved by the on-board IK engine.
- **Real-Time Telemetry**: Every motor's angle, target, speed, PID gains and CAN state, plus the forward-kinematics end-effector pose, in one snapshot ~5 times a second.
- **PID Tuning**: Read, apply and save each motor driver's gains, and run step tests sampled every few ms, with rise time, overshoot and settling analysis.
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
# The ESP32's on-board IK solver computes target joint angles automatically
arm.set_pose(x=200.0, y=0.0, z=150.0, roll=0.0, pitch=15.0, yaw=0.0, grip=30.0)
```

#### Jogging (gamepads, keyboards)

Streaming many small position steps makes the motors re-plan constantly and
crawl. For a held stick, jog instead: one command per speed change, and the
motor runs smoothly toward the target until you stop it.

```python
# Run the base toward +180 deg at 45 deg/s. Repeat at least every
# arm.JOG_TIMEOUT_S (0.5 s) while it should keep going: repeats cost no CAN
# traffic, and the ESP32 stops a jog that isn't refreshed.
arm.jog(can_id=1, target_deg=180.0, speed_deg_s=45.0)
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

### 5. Tuning a Motor's PID

The motor drivers (MKS SERVO42D/57D) run the position loop themselves, with integer
gains 0-1024. Change them carefully: start from the factory defaults (Kp 220, Ki 100,
Kd 270, Kv 320) and change one gain at a time.

```python
from loon_python_sdk import Loon5Arm, PidGains, analyze_step

with Loon5Arm.from_serial("/dev/ttyUSB0") as arm:
    print(arm.read_pid(2))                       # what the driver is using now

    arm.set_pid(2, kp=260, ki=100, kd=300)        # live only, until the motor reboots
    # The motor moves 15 deg and back. A high speed shows the position loop
    # rather than the speed ramp.
    response = arm.step_test(2, step_deg=15, duration_ms=1500, velocity_rpm=1500, accel=240)
    print(analyze_step(response).summary())

    arm.save_pid(2, PidGains(kp=260, ki=100, kd=300, kv=320))  # applied at every boot
```

The ESP32 holds the CAN bus during a step test, so telemetry from the other motors
pauses; disabling a motor (E-stop) aborts the test.

### 6. Other Motor Commands

```python
arm.enable_motor(2, False)          # freewheel (True holds torque)
arm.zero_motor(2)                   # current position becomes the motor's zero
arm.set_working_current(2, 2000)    # operating current limit, mA (stored in the motor)
arm.home_motor(2)                   # home one motor
arm.request_telemetry()             # an immediate snapshot instead of waiting ~200 ms
arm.send_log("calibration start")   # printed on the ESP32's serial console
```

## License

This project is licensed under the [Apache-2.0 License](LICENSE).
