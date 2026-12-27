# source env.sh [workspace]   Keeps the ROS 2 traffic on this computer.
source /opt/ros/jazzy/setup.bash
source "${1:-$HOME/ws}/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=70
export LD_LIBRARY_PATH=/opt/wmx3/lib:${LD_LIBRARY_PATH:-}
