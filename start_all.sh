#!/bin/bash

WORKSPACE_DIR="$HOME/ros2_autonomous_pusher"
ROS_SETUP="source /opt/ros/jazzy/setup.bash && source $WORKSPACE_DIR/install/setup.bash"

gnome-terminal --tab --title="1-Simulation" -- bash -c "
cd $WORKSPACE_DIR
LIBGL_ALWAYS_SOFTWARE=1 ./run_simulation.sh
exec bash"

sleep 5

gnome-terminal --tab --title="2-Mapping" -- bash -c "
cd $WORKSPACE_DIR
./run_mapping.sh
exec bash"

sleep 5

gnome-terminal --tab --title="3-TF_Check" -- bash -c "
$ROS_SETUP
echo '--- /scan kontrol ediliyor ---'
ros2 topic echo /scan --once
echo '--- /odom kontrol ediliyor ---'
ros2 topic echo /odom --once
echo '--- TF odom -> base_link dinleniyor ---'
ros2 run tf2_ros tf2_echo odom base_link
exec bash"

sleep 12

gnome-terminal --tab --title="4-SLAM_Check" -- bash -c "
$ROS_SETUP
echo '--- SLAM node kontrolü ---'
ros2 node list | grep slam
echo '--- /slam_toolbox node bilgisi ---'
ros2 node info /slam_toolbox
echo '--- map topic kontrolü ---'
ros2 topic list | grep map
exec bash"

sleep 3

gnome-terminal --tab --title="5=Diagnose" -- bash -c "
$ROS_SETUP
echo 'gz topic -l | grep -i scan'
gz topic -l | grep -i scan
echo 'ros2 topic list'
ros2 topic list
echo 'ros2 node list'
ros2 node list
echo 'sleep 10'
sleep 10
echo 'ros2 node list | grep slam'
ros2 node list | grep slam
echo 'gz topic -l | grep -E scan|lidar'
gz topic -l | grep -E 'scan|lidar'
exec bash"
