# vc_ros:Collaborative Visual Control System of Object Detection and Line Following for ROS Mobile Robot Towards Urban Roads
This work presents a practical and lightweight navigation system that addresses the critical challenge of robust autonomous operation in dynamic, semi-structured urban roads. The core innovation is a novel decision-level multi-modal fusion architecture​ that intelligently integrates geometric lane perception​ with semantic object detection​ to enable a ROS-based mobile robot to perform stable lane tracking while simultaneously complying with traffic semantics (e.g., stopping at signs, avoiding obstacles). Unlike complex sensor-fusion approaches, our method leverages a finite state machine to achieve dynamic arbitration between perception streams, allowing for real-time cross-modal compensation when one modality degrades (e.g., lane occlusion, lighting changes).
Key contributions and findings include:
- A lightweight hierarchical fusion framework​ implemented on a resource-constrained ROS platform, demonstrating real-time performance without expensive sensors.
- A state-aware decision engine​ that enables semantic commands to override or assist geometric tracking, significantly enhancing system robustness in real-world disturbances.
- Comprehensive experimental validation in a competition-proven urban road arena​ (3.5m×4.0m), showing a 96% task completion rate​ and a mean lateral error of 2.8 cm, outperforming single-modality baselines.
- Ablation studies confirming the necessity of both the recovery mechanism​ and semantic-geometric interaction​ for reliable navigation.
## Project Structure
~~~
your_project/
├── cfg/
├── launch/
│   └── Alcar_move.launch  <-- ROS Robot Movement Source Files
│   └── detect_line.launch  <-- ROS Robot Line Following Source Files
│   └── get_yolo_rst.launch  <-- Surrounding environment sensing module
├── scripts/
│   └── result              <-- Partial Result Processing Diagram
│   └── detect_line.py               <-- Main Source Files for Line Following
│   └── velpub.py               <-- Dynamic Message Management Source Files
├──CMakeList.txt           
├── package.xml             
~~~
## Run & Evaluation
To **run** the model, run this command:
   ```bash
   roslaunch  detect_line.launch
   roslaunch  get_yolo_rst.launch
   roslaunch  Alcar_move.launch
   ```
