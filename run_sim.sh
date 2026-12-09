#!/bin/bash
source /opt/ros/humble/setup.bash
source ~/sim_ws/install/setup.bash
trap 'kill 0' EXIT

# 1. simulator (Sao Paulo map, no browser)
ros2 launch f1tenth_gym_ros gym_bridge_launch.py open_foxglove:=false &
sleep 8

# 2. RViz
rviz2 &
sleep 4

# 3. drive the car (your follow-the-gap script)
python3 ~/sim_ws/follow_the_gap_saopaulo.py
