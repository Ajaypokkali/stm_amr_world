#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
source ~/guide_robot_ws/install/setup.bash

cleanup() {
    trap - INT TERM EXIT; echo "Stopping all nodes..."
    kill 0 2>/dev/null || true
}
trap cleanup INT TERM EXIT

echo "[1/6] Launching Gazebo (world_university.sdf + your guide_bot at -20, 2)..."
ros2 launch ~/guide_robot_ws/benchmarks/sim_university.launch.py &
sleep 7

echo "[2/6] Launching Stage 1 CCTV Server (Lazy Theta* + 18 lazy cams + /map)..."
python3 ~/guide_robot_ws/benchmarks/cctv_server_v2.py \
    --ros-args -p use_sim_time:=true -p spawn_x:=-20.0 -p spawn_y:=2.0 -p spawn_yaw:=0.0 &

echo "[3/6] Launching 195-deg sensor fusion (ring_to_scan.py)..."
python3 ~/guide_robot_ws/benchmarks/ring_to_scan.py --ros-args -p use_sim_time:=true &

echo "[4/6] Launching YOLO26n vision detector (vision_detector.py)..."
python3 ~/guide_robot_ws/benchmarks/vision_detector.py --ros-args -p use_sim_time:=true &

echo "[5/6] Launching Stage 2 Regulated Pure Pursuit controller (guide_fsm_v2.py)..."
python3 ~/guide_robot_ws/benchmarks/guide_fsm_v2.py --ros-args -p use_sim_time:=true &

echo "[6/6] Launching RViz2..."
rviz2 -d ~/guide_robot_ws/src/guide_bot_description/config/sim_view.rviz --ros-args -p use_sim_time:=true
