#!/bin/bash

# Function to open new terminal and run command
launch_terminal() {
    gnome-terminal -- bash -c "$1; exec bash"
}

echo "Starting nodes..."

# Launch first roslaunch
launch_terminal "roslaunch geoff comb.launch "
sleep 5   # wait before next

# Launch second roslaunch
#launch_terminal "roslaunch ur5_moveit planning_execution.launch"
#sleep 5

# Run first python node
launch_terminal "rosrun geoff live_stream.py"
sleep 5

# Run second python node
#launch_terminal "rviz"

echo "All nodes launched!"
