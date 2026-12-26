#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
source ~/guide_robot_ws/install/setup.bash

cleanup() {
  echo "Stopping all nodes..."
  kill 0 2>/dev/null || true
}
trap cleanup INT TERM EXIT

echo "[1/6] Launching Gazebo (world_corridor_crowd.sdf)..."
ros2 launch guide_bot_description sim_robot.launch.py world:=world_corridor_crowd.sdf &
sleep 5

echo "[2/6] Launching simulated CCTV localization (Gazebo GT -> /cctv_pose + map->odom)..."
python3 ~/guide_robot_ws/benchmarks/sim_cctv_loc.py --ros-args -p use_sim_time:=true &

echo "[3/6] Launching 195-deg sensor fusion (ring_to_scan.py)..."
python3 ~/guide_robot_ws/benchmarks/ring_to_scan.py --ros-args -p use_sim_time:=true &

echo "[4/6] Launching YOLO26n vision detector (vision_detector.py)..."
python3 ~/guide_robot_ws/benchmarks/vision_detector.py --ros-args -p use_sim_time:=true &

echo "[5/6] Launching 4-state corridor controller (guide_fsm.py)..."
python3 ~/guide_robot_ws/benchmarks/guide_fsm.py --ros-args -p use_sim_time:=true &

echo "[6/6] Launching RViz-only stencil + RViz2..."
python3 ~/guide_robot_ws/benchmarks/world_stencil.py &
rviz2 -d ~/guide_robot_ws/src/guide_bot_description/config/sim_view.rviz --ros-args -p use_sim_time:=true
