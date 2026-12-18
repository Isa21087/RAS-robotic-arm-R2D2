
<p align="right">
  <b>English</b> | <a href="./README.es.md">Español</a>
</p>

# 🤖 RAS R2D2 — Robotic Arm

A collaborative extracurricular robotics project integrating ROS 2, Arduino and joystick-based control for a robotic arm with four servomotors.

![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-cba6f7?style=flat-square)
![Arduino](https://img.shields.io/badge/Arduino-89b4fa?style=flat-square&logo=arduino&logoColor=1e1e2e)
![Python](https://img.shields.io/badge/Python-f5c2e7?style=flat-square&logo=python&logoColor=1e1e2e)
![C++](https://img.shields.io/badge/C%2B%2B-a6e3a1?style=flat-square&logo=cplusplus&logoColor=1e1e2e)

## 📚 Project Context

- **University:** Pontificia Universidad Javeriana
- **Organization:** IEEE Robotics and Automation Society (RAS)
- **Project Type:** Collaborative extracurricular project
- **Team:** Three students

## 🎬 Demonstration

[▶️ Watch the robotic arm demonstration](https://youtu.be/hoDyDBRrRAo)

## ✨ Features

- Control of four servomotors.
- Keyboard-based operation through ROS 2 topics.
- Continuous joystick-based control.
- Gripper control.
- USB serial communication between ROS 2 and Arduino.
- Input validation and servo angle mapping.

## 🏗️ System Architecture

```
Keyboard / Joystick
         |
         v
    ROS 2 Nodes
         |
    Serial USB
         |
         v
      Arduino
         |
         v
  Four Servomotors
```

## 🧩 Components

| Component | Responsibility |
| --- | --- |
| Arduino_robotic_arm_controller | Firmware for keyboard-based control |
| Arduino_joystick_2 | Firmware for joystick-based control |
| robotic_arm_servo_controller | ROS 2 package for keyboard commands |
| robotic_arm_joy | ROS 2 package for joystick input |

## 📂 Repository Structure

```
RAS-robotic-arm-R2D2/
├── Arduino_robotic_arm_controller/
├── Arduino_joystick_2/
├── robotic_arm_servo_controller/
├── robotic_arm_joy/
├── README.md
└── README.es.md
```

## 🛠️ Technologies

- ROS 2 Jazzy
- Python
- C++
- Arduino
- PlatformIO
- rclpy
- pyserial
- ROS 2 messages and topics
- USB serial communication

## ⚙️ Setup and Operation

The system requires compatible Arduino hardware, an appropriately configured ROS 2 workspace and the corresponding firmware.

The original Spanish documentation contains the detailed setup instructions, communication formats and operating procedures.

[Read the complete technical documentation](./README.es.md)

## 🤝 Team

- Marlon Jhoan Garcia Restrepo — Systems Engineering
- Isabella Hermosa Losada — Systems Engineering
- Luis Felipe Rincón Sierra — Mechatronics Engineering

## 📌 Repository Context

This repository is a fork of the original collaborative robotics project. It preserves the team's work and documents the project as part of our participation in IEEE RAS.

## License

This checkout does not include a LICENSE file at the repository root. Consult the original repository and its usage terms before reusing or redistributing the code.

---

IEEE Robotics and Automation Society — Pontificia Universidad Javeriana.
