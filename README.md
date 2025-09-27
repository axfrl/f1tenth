# ROS Projects – Learning Path  

This repository gathers my main projects developed with **ROS (Robot Operating System)**.  
They illustrate my **progression from beginner-level nodes to advanced control strategies**, especially in the context of autonomous driving and robotic perception.  

---

## 1. 🟢 Getting Started – `reactive_gap_follow`  
- First steps with ROS publishers and subscribers  
- Implemented simple communication between nodes  
- Hands-on with `rospy`, message types, and the ROS computation graph  

> **Goal**: understand the ROS ecosystem and master the basics of node writing.  

---

## 2. 🟡 Intermediate – `pure_pursuit`  
- Subscribed to **LiDAR scans** and **odometry**  
- Preprocessed sensor data for obstacle distance estimation  
- Developed logic for dynamic parameters based on perception  

> **Goal**: learn how to combine perception data with control strategies in real time.  

---

## 3. 🔴 Advanced – `pure_pursuit_Hamilton` (Autonomous Racing)  
- Full implementation of the **Pure Pursuit algorithm** for path tracking  
- Used **waypoint CSV files** to define race tracks  
- Adaptive lookahead distance computed from LiDAR  
- Published steering and speed commands with AckermannDrive  
- **Achieved record lap speed on a standardized circuit during a class competition** 🎉  
  - A video demo of this achievement is available in the repository  

> **Goal**: build a functional autonomous driving controller, tested in the **F1TENTH racing context**.  

---

## 📌 Takeaways  

- Progressed from **basic ROS concepts** → **sensor integration** → **control algorithms**  
- Gained experience with:  
  - `rospy` programming  
  - `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `ackermann_msgs`  
  - Combining **perception** and **control** in robotic systems  

---

👉 This progression reflects my growing expertise in **robotics, autonomous navigation, and ROS software engineering**.  
