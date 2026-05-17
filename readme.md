# car_model_pkg 🚗🤖

ROS 2 autonomous car navigation package using the **Nav2 Stack**.  
This project demonstrates end-to-end navigation including localization, mapping, path planning, and control in simulation.

##for demo
https://www.youtube.com/watch?v=NfQHtF_1y_s&t=3s

---

## ✨ Features
- URDF-based car robot model
- Gazebo simulation support
- AMCL localization
- Nav2 path planning and control
- Local & Global costmaps
- Regulated Pure Pursuit controller
- Forward & reverse motion support
- RViz visualization

---

## 🛠️ Tech Stack
- **OS:** Ubuntu 22.04
- **ROS 2:** Humble
- **Navigation:** Nav2
- **Simulation:** Gazebo
- **Localization:** AMCL
- **Planner:** NavFn
- **Controller:** Regulated Pure Pursuit

---

## 📁 Package Structure
car_model_pkg/
├── launch/
├── config/
├── urdf/
├── maps/
├── src/
├── CMakeLists.txt
├── package.xml
└── README.md

## ⚙️ Build Instructions
```bash
cd ~/ros2_ws
colcon build
source install/setup.bash

## for slamtool box
ros2 launch car_model_pkg gazebo.launch.py

##for navigation
ros2 launch car_model_pkg navigation.launch.py
