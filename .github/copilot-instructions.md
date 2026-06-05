# AutoCampusPost Project Guidelines

## Code Style
- **Python Conventions:**
  - Follow ROS 2 Humble standard practices for Python nodes (e.g., inheriting from `Node`, using `create_timer`, proper parameter declarations).
  - Code tested against `ament_flake8` and `ament_pep257`.
  - Use asynchronous subprocess calls (`subprocess.Popen`) for blocking operations like text-to-speech to avoid stalling Nav2 actions.

## Architecture
- **Framework:** ROS 2 Humble on Ubuntu 22.04.
- **Simulation:** Gazebo with TurtleBot3 (`TURTLEBOT3_MODEL=burger`).
- **Core Stacks:** 
  - SLAM: `slam_toolbox` (sync mode) for 2D occupancy grid generation.
  - Navigation: `nav2_bringup` (AMCL localization + Behavior Trees via BT Navigator).
- **Custom Supervisor (`mission_supervisor.py`):** Acts as the central task orchestrator listening to `/scan`, `/map`, and Nav2 action statuses to handle TTS announcements, risk-assessment, rendering semantic map snapshots, and calculating virtual odometer/battery. 

## Build and Test
- **Compile workspace:** 
  ```bash
  colcon build --symlink-install
  ```
- **Source environment:** 
  ```bash
  source install/setup.bash
  export TURTLEBOT3_MODEL=burger
  ```

## Conventions
- **Action Execution:** Avoid blocking ROS 2 callbacks with external tools. e.g., TTS (`espeak-ng`) uses asynchronous threads/subprocess to prevent RViz or Nav2 node timeouts.
- **Map Saving:** Use `nav2_map_server`'s `map_saver_cli`, saving to `my_map.yaml`/`my_map.pgm`.
- **Snapshot Generation:** Custom semantic snapshots rendered synchronously from `OccupancyGrid` messages into lightweight `.ppm` file format representing Free/Occupied/Unknown spaces alongside laser scanner obstacles.
- **Launch Files:** Instead of invoking features piecemeal, strongly prefer the integrated single-launch entry points stored in `src/slam_nav2_demo/src/my_slam_launch/launch/`:
  - `auto_mapping.launch.py` (Building Map)
  - `auto_delivery.launch.py` (Navigation + Mission Supervisor)