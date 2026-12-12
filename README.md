<div align="center">

<img src="assets/project-title.svg" alt="2-DOF Wireless Robotic Arm" width="760">

A dual-ESP32 robotic arm combining hand-motion tracking, manual joint control, and a live web dashboard.

<br>

<img src="assets/robot-arm-animation.svg" alt="Animated illustration of the two-degree-of-freedom robotic arm showing yaw and pitch motion" width="900">

<br>

![ESP32](https://img.shields.io/badge/Controller-ESP32-E7352C?style=for-the-badge&logo=espressif&logoColor=white)
![Degrees of Freedom](https://img.shields.io/badge/DOF-2-06b6d4?style=for-the-badge)
![Control](https://img.shields.io/badge/Control-Manual%20%7C%20Motion%20Tracking-8b5cf6?style=for-the-badge)
![Interface](https://img.shields.io/badge/Interface-Web%20Dashboard-10b981?style=for-the-badge)

</div>

---

## Project Overview

**2-DOF Wireless Robotic Arm** is a wireless mechatronics project built around two rotational joints:

- **Joint 1 — Yaw:** rotates the robot around its vertical axis.
- **Joint 2 — Pitch:** raises and lowers the arm link.

The system uses two ESP32 boards. The **Central ESP32** is installed on the robot and handles motor control, encoder feedback, the web server, and communication with the hand controller. The **Hand ESP32** is worn by the operator and reads an MPU6050 inertial sensor to capture hand tilt.

The robot can be operated from a browser dashboard in either Manual Control mode or Motion Tracking mode.\n\n<div align="center">\n  <img src="assets/control-workflow.svg" alt="Animated sensing, processing and actuation workflow" width="1000">\n</div>

## Animated Robot Preview

The animation above is an illustrative SVG model created for the repository README. It visually demonstrates the two degrees of freedom: base yaw and arm pitch. It is a documentation animation, not a live visualization streamed from the physical robot.

## Mechanical Design

The complete mechanical design and assembly are also available on GrabCAD: [2-DOF Robotic Arm — Mechanical Design (Complete Assembly)](https://grabcad.com/library/2-dof-robotic-arm-mechanical-design-complete-assembly-1).


<div align="center">
  <img src="Assem1.PNG" alt="Robotic arm mechanical assembly" width="820">
  <br>
  <em>Mechanical assembly of the 2-DOF robotic arm.</em>
</div>

## System Architecture

The diagram below illustrates the wireless links and the main control/data paths between the two ESP32 boards, motor drivers, and browser dashboard.


<div align="center">
  <img src="assets/system-architecture.svg" alt="Animated system architecture showing the two ESP32 controllers, Wi-Fi, TCP communication, motor drivers and web dashboard" width="1000">
</div>

Both ESP32 boards connect to the same Wi-Fi hotspot. The Central ESP32 provides the HTTP dashboard on port **80** and listens for hand-controller data over TCP port **8080**. The hand controller discovers the central board through the mDNS hostname `robotarm.local`.

## Operating Modes

### 1. Manual Control

In Manual Control mode, the operator uses the web dashboard to set the target position and speed limit for each joint:

- Joint 1 target position and speed limit.
- Joint 2 target position and speed limit.
- Commands are sent to the central controller through the dashboard's HTTP interface.
- The central ESP32 uses encoder feedback and PID control to drive the motors toward the requested targets.

### 2. Motion Tracking

In Motion Tracking mode:

1. The MPU6050 on the hand-mounted ESP32 measures acceleration.
2. The hand firmware calculates pitch and roll angles.
3. Calibration offsets are removed and a low-pass filter smooths the readings.
4. The hand ESP32 sends the filtered values to the Central ESP32 as comma-separated TCP packets.
5. The central firmware maps the received hand motion to the robot's joint targets and controls the motors using encoder feedback.

The hand firmware sends packets in this format:

```text
pitch,roll\n
```

The source code uses a nominal 50 ms loop delay for transmission.

## Live Dashboard & Telemetry\n\n<div align="center">\n  <img src="assets/control-workflow.svg" alt="Animated sensing to processing to actuation flow" width="900">\n</div>

The web dashboard displays four motion/dynamics quantities for the selected joint:

| Quantity | Symbol | Unit | Meaning |
|---|---:|---:|---|
| Position | θ | degrees (°) | Measured joint angular position |
| Velocity | ω / θ̇ | degrees/s | Calculated angular velocity |
| Acceleration | α / θ̈ | degrees/s² | Calculated angular acceleration |
| Torque | τ | N·m | Calculated joint torque estimate |

The dashboard includes Joint 1 / Joint 2 selection, live value readouts, and plots for all four quantities. The central firmware derives position from encoder counts and calculates velocity and acceleration from successive position samples. Torque is calculated from the model parameters in the firmware; it should be treated as an estimate, not as a direct reading from a physical torque sensor.

## Repository Contents

| File | Description |
|---|---|
| `Assem1.PNG` | Mechanical assembly image of the robotic arm. |
| `central.ino` | Main firmware for the robot-mounted ESP32. It manages Wi-Fi, HTTP and TCP servers, motor outputs, encoder interrupts, PID control, operating modes, LCD status, and telemetry calculations. The web page is also embedded in this sketch. |
| `hand.ino` | Firmware for the hand-mounted ESP32. It initializes and calibrates the MPU6050, calculates pitch and roll, filters the readings, connects to the central ESP32 through mDNS/TCP, and transmits motion packets. |
| `web.html` | Standalone browser dashboard source containing the HTML structure, CSS styling, JavaScript controls, mode selection, demo preview, and telemetry charts. |
| `assets/robot-arm-animation.svg` | Animated light-theme SVG illustration showing the yaw and pitch joints moving. |
| `assets/system-architecture.svg` | Animated system architecture diagram showing network and control-data flow. |
| `assets/project-title.svg` | Animated project title banner. |
| `assets/engineered-by.svg` | Animated author credit banner. |\n| `assets/control-workflow.svg` | Animated sensing, processing, and actuation workflow. |\n| `assets/contact-banner.svg` | Animated contact email banner. |

### `central.ino` — Robot-Side Controller

The central firmware is the main embedded program on the robotic arm. Its implementation includes:

- Wi-Fi station-mode connection to the configured hotspot.
- mDNS hostname: `robotarm`.
- HTTP server on port `80`.
- TCP server on port `8080` for the hand controller.
- Motor driver output pins and encoder input pins for both joints.
- Encoder interrupt routines for position feedback.
- PID control for the two motorized joints.
- Idle, ready, switching, manual, and motion-tracking states.
- A three-second transition delay when changing operating modes.
- I²C LCD status display.
- Position, velocity, acceleration, and torque-estimation calculations.
- HTTP routes used by the dashboard: `/`, `/start`, `/stop`, `/mode`, `/manual`, and `/status`.

The dashboard HTML is embedded in this sketch as a program-memory string, so the central ESP32 can serve the interface directly to a browser.

### `hand.ino` — Wearable Motion Controller

The hand controller uses an **MPU6050** connected over I²C:

- I²C address: `0x68`.
- SDA: GPIO `21`.
- SCL: GPIO `22`.
- The sensor is awakened during setup and checked before calibration.
- Calibration averages 300 valid samples after a short stillness period.
- Pitch and roll are calculated from the accelerometer readings.
- A low-pass filter with `alpha = 0.90` smooths the motion values.
- The ESP32 discovers `robotarm.local` and connects to TCP port `8080`.
- Filtered pitch and roll are sent as text packets approximately every 50 ms.
- The firmware attempts to reconnect if the Wi-Fi or TCP connection is lost.

### `web.html` — Browser-Based Control Interface

The standalone HTML file contains the front-end implementation:

- Branded start screen and project identity.
- Manual Control and Motion Tracking mode selection.
- Joint position and speed-limit sliders.
- Start and STOP controls.
- Demo Preview interaction.
- Connection and operating-mode status badges.
- Joint tabs and four live telemetry charts.
- Browser requests to the central ESP32's HTTP endpoints.

The standalone file is useful for editing and previewing the dashboard. The version embedded inside `central.ino` must be kept synchronized with it when the interface is changed.

## Technical Parameters in Firmware

| Parameter | Value in source |
|---|---:|
| Encoder counts per revolution | 1030 |
| Link 1 length | 0.20 m |
| Link 1 mass | 0.060 kg |
| Link 2 length | 0.15 m |
| Link 2 mass | 0.040 kg |
| Motor 2 mass used in model | 0.100 kg |
| Gravity | 9.81 m/s² |
| Dynamic calculation interval | 50 ms |
| HTTP port | 80 |
| Hand-controller TCP port | 8080 |
| mDNS hostname | `robotarm.local` |
| MPU6050 I²C address | `0x68` |

These are the values currently defined in the repository source. Mechanical limits and calibration should be verified on the physical hardware before operation.

## Setup & Operation

1. Open `central.ino` and `hand.ino` in the Arduino IDE.
2. Install the libraries required by the sketches, including the ESP32 core and `LiquidCrystal_I2C` for the central controller.
3. Set `WIFI_SSID` and `WIFI_PASS` in **both** sketches to the same phone-hotspot credentials.
4. Verify the board selection, wiring, motor-driver pins, encoder connections, LCD, and MPU6050 connections.
5. Upload `central.ino` to the robot-mounted ESP32.
6. Upload `hand.ino` to the hand-mounted ESP32.
7. Power the robot and hand controller using the intended power arrangement.
8. Connect the browser device to the same hotspot.
9. Find the Central ESP32 IP address from its Serial Monitor or LCD, then open that address in a browser. If mDNS is supported on the client network, `http://robotarm.local` may also be used.

> **Configuration note:** The repository currently contains placeholder Wi-Fi credentials (`YOUR_HOTSPOT_NAME` and `YOUR_HOTSPOT_PASSWORD`). Replace them before uploading. The exact wiring and motor-driver hardware must match the pin definitions in the firmware.

## Contact\n\n<div align="center">\n  <img src="assets/contact-banner.svg" alt="Contact email: eslamelshick@gmail.com" width="820">\n  <br>\n  Email: [eslamelshick@gmail.com](mailto:eslamelshick@gmail.com)\n</div>\n\n## Safety

- Test the arm with low speed limits and conservative target positions first.
- Keep hands, cables, and loose objects clear of moving joints.
- Verify the mechanical travel limits before commanding the full range.
- Keep a physical way to disconnect motor power within reach.
- The software STOP command is not a substitute for a physical emergency power disconnect.

---

<div align="center">

<img src="assets/engineered-by.svg" alt="Engineered by Eslam A. Abd El-Razk" width="620">

</div>
