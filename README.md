# AI Guide Robot
AI Guide Robot can help users navigate any environment.

AI Guide Robot makes use of a VLM to identify distinct objects in any environment. A camera on the mobile robot feeds the VLM images to reason over, and the positions of these objects get stored in a JSON file.

A user can then ask the robot what they are looking for, and the robot will infer, using an LLM, the most relevant object it found in the environment and will guide the user to the objects position.

## System Diagram

![System Diagram](system_diagram.jpg)

## Demos
**Mapping demo**

![Mapping demo video](demo_videos/mapping_preview.gif)

**Query demo**

![Query demo video](demo_videos/query_preview.gif)

## Mobile Robot


The mobile robot uses:
- [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) + 2D-LiDAR for SLAM 
- [Nav2](https://docs.nav2.org/rolling/) for autonomous navigation
- 2D-LiDAR + depth camera for obstacle detection


## Setup

This project was built on [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) and [Ubuntu 24.04](https://ubuntu.com/blog/tag/ubuntu-24-04-lts) and simulated on [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/install_ubuntu/).

Build tools:
```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep
```

Clone the repo and install ROS dependencies:

```bash
git clone https://github.com/Sach-P/ai-guide-robot.git
cd ai-guide-robot

source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
```

Install Python dependecies:

```bash
pip install -r requirements.txt
```
Build the project:
```bash
colcon build
source install/setup.bash
```
Install Ollama and download the LLM:
```bash
curl -fsSL https://ollama.com/install.sh | sh
ollama pull qwen2.5:7b
```
You may change the VLM and LLM based on your hardware constraints. The mapper currently uses Qwen3-VL-2B-Instruct.

## Usage
Full robot bringup with NAV2 and slam_toolbox stack + Gazebo environment
```bash
ros2 launch robot_bringup auto_nav.launch.py
```

To navigate using a previously generated map instead of SLAM, first save the
map while SLAM is running:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/my_map
```

Stop the SLAM launch, then start AMCL with the saved YAML file (keep its
accompanying image file in the same location):

```bash
ros2 launch robot_bringup auto_nav.launch.py use_amcl:=true map:=$HOME/my_map.yaml
```

In RViz, enable the `/map` display and set its durability policy to
**Transient Local** so it receives the saved map. Use **2D Pose Estimate** to
set the robot's initial position and heading.

**Semantic Mapping**

Run the semantic mapper to build object database:
```bash
ros2 run semantic_mapping semantic_mapper
```

Run teleoperated control (useful for the mapping portion):
```bash
python3 src/scripts/keyboard_teleop_pynput.py
```

**Semantic Querying**

Run the semantic querier to find object positions based on a given prompt:
```bash
ros2 run semantic_querying semantic_querier
```
Run the chat UIL:
```bash
streamlit run src/semantic_querying/semantic_querying/chat_client.py
```


## Future Work
### Sim-to-real transfer
Currently the project is in simulation, but a real world robot will be built.
### Object segmentation model
To get the objects position from the bounding box provided by the VLM, the depth camera’s point cloud is matched to the bounding box and the median is calculated.

But this can cause issues when the median lands on a point behind the object of interest. A segmentation model is the more accurate approach but requires better hardware.
