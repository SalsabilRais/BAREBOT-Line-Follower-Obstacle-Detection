
# 🤖 BAREBOT
## Autonomous Line-Following & Obstacle-Avoidance Robot

BAREBOT is an Arduino Uno-based autonomous mobile robot developed as an embedded systems and robotics project.

The robot follows a black line. When an obstacle blocks the way, it is programmed to stop, look for a free side, go around it and find the line again.

## 🎯 Project Objectives

- Develop an autonomous mobile robotic platform.
- Implement black-line tracking.
- Detect obstacles along the robot's path and go around them.
- Control DC motors using sensor readings.
- Integrate hardware and embedded software.

## ⚙️ Hardware Components

- Arduino Uno
- Motor driver: Module L298N
- DC geared motors
- Four-wheel robot chassis
- Line-tracking sensors: IR sensor
- Obstacle detection sensor: HC-SR04
- Servo motor (turns the sensor to check each side)
- Battery power supply
- Breadboard and connecting wires

## 💻 Technologies

- Embedded C (AVR_GCC)
- Arduino IDE
- Arduino Uno
- GPIO
- PWM
- Sensor integration
- Motor control
- Robotics

## 🚀 Main Functionalities

1. Black-line detection and tracking.
2. Obstacle detection: the robot stops when an obstacle is 20 cm away or closer.
3. Obstacle avoidance: it checks the right side, then the left, and goes around on the first free side. If both are blocked, it stops.
4. Sensor-based motor control.
5. Autonomous navigation logic.




## 📸 Project Gallery

<p align="center">
  <img src="./BAREBOT-robot.jpeg"
       alt="BAREBOT autonomous robot prototype"
       width="48%">

  <img src="./BAREBOT-test.jpeg"
       alt="BAREBOT during testing"
       width="48%">
</p>

<p align="center">
  <img src="./BAREBOT.png"
       alt="BAREBOT robot with Arduino Uno, motor driver and sensors"
       width="55%">
</p>

<p align="center">
  <em>BAREBOT — Autonomous Line-Following and Obstacle-Avoidance Robot based on Arduino Uno.</em>
</p>

## 👩‍💻 Developer

**Salsabil Rais**

Embedded Systems Student  

## 📌 Project Status

Prototype developed and tested.
