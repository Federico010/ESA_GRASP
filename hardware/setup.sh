#!/bin/bash

# Configures ROS 2 environment on the device
echo "Configuring ROS 2 environment..."

# 1. ROS base
source /opt/ros/humble/setup.bash

# 2. micro-ROS
source ../microros_ws/install/setup.bash

# 3. Build the workspace
colcon build

# 4. GRASP workspace
source ./install/setup.bash

#export ROS_DOMAIN_ID=7
#export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
#export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "ROS 2 environment configured successfully!"