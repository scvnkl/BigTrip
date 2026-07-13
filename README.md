# Autonomous Robot for "Big Journey" Robotics Competition

An autonomous mobile robot developed for the **Big Journey** robotics competition.

The robot is capable of autonomous navigation using line following, obstacle avoidance, maze traversal, object transportation with a robotic gripper, and several competition-specific tasks.

The project was developed from scratch, including mechanical design, electronics integration, and software.

---

## Gallery
| ![](Images/robot.jpg) |


# Features

- Black and white line following using PD control
- Gyroscope-assisted straight movement
- Encoder-based precise positioning
- Autonomous obstacle detection
- Dynamic obstacle avoidance
- Wall following inside a maze
- Maze exploration using the right-hand rule
- Path recording for future shortest-path optimization
- Object pickup and transportation using a two-servo gripper
- Modular software architecture with reusable movement primitives

---

# Hardware

## Controller

- Arduino Mega 2560 pro

## Sensors

- Octoliner 8-channel infrared line sensor
- 3× VL53L0X Time-of-Flight distance sensors
  - Left
  - Front
  - Right
- MPU6050 IMU
- Quadrature wheel encoders

## Actuators

- 2 DC geared motors
- Dual H-Bridge motor driver
- Two servo motors for the gripper

---

# Mechanical Design

The robot chassis was designed in **SolidWorks** and manufactured using **3D printing**.

Main goals of the design:

- lightweight construction
- high rigidity
- easy maintenance
- modular sensor placement
- low center of gravity

The front of the robot carries three ToF sensors while the gripper allows autonomous transportation of objects through the competition field.

---

# Software Architecture

The software consists of independent modules responsible for:

- motor control
- encoder processing
- IMU processing
- ToF sensor interface
- Octoliner interface
- OLED display
- line following algorithms
- wall following algorithms
- autonomous task execution

Movement primitives include:

- encoder-based movement
- gyro-assisted straight driving
- angle turns
- PD line following
- PD wall following

These primitives are combined into higher-level autonomous routines.

---

# Navigation Algorithms

## Line Following

The robot follows both black and white lines using an 8-channel Octoliner sensor.

Control is implemented with a custom PD controller.

---

## Obstacle Avoidance

The front VL53L0X sensor detects obstacles.

Depending on the task, the robot can:

- bypass static obstacles
- wait until a dynamic obstacle leaves the path
- return back to the line

---

## Maze Navigation

Maze traversal is implemented using:

- right-hand rule
- wall following
- encoder-based movements
- gyroscope stabilization

The robot records every decision inside an array, allowing future implementation of shortest-path optimization.

---

## Object Transportation

The robot includes a two-axis servo gripper capable of:

- picking up an object
- transporting it through the maze
- placing it at the destination

---

# Technologies

- Arduino C++
- SolidWorks
- PID / PD Control
- Sensor Fusion
- Embedded Systems
- Robotics
- Autonomous Navigation

---

# Future Improvements

- Shortest path optimization in maze solving
- Graph-based maze mapping
- SLAM integration
- Vision-based navigation
- Automatic path planning (A* / Dijkstra)
- ROS2 migration
- Brushless drive platform

---

# Competition

This robot was developed for the **Big Journey** robotics competition, where it performed autonomous navigation, maze traversal, line following, obstacle avoidance, and object transportation.

---

# Author

**Nikolay Uskov**

Mechanical Design • Robotics • Embedded Systems • Autonomous Navigation
