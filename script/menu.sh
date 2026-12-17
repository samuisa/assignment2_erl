#!/usr/bin/env bash

echo ""
echo "PROJECT MENU:"
echo "--------------------------------"
echo "1. Compile and launch (2nd assignment)"
echo "2. Compile and launch rosbot (2nd assignment)"
echo "3. Compile and launch mapping node"
echo "4. Check the active topics list"
echo "5. Display an active topic"
echo "6. Launch teleop mode"
echo "--------------------------------"

read -p "Enter your choice (1-6): " choice

case $choice in

    1)
        echo "Building workspace and launching Gazebo..."

        # rm -rf build/ log/ install/

        rm src/assignment2_erl/marker_images_robot/*

        source /opt/ros/jazzy/setup.bash
        colcon build
        source install/local_setup.bash

        cd src/ 
        ros2 launch assignment2_erl spawn_assignment2.launch.py first_waypoint:=a > assignment2_erl/log/simulation.log 2>&1

        # ros2 launch assignment2_erl spawn_assignment2.launch.py first_waypoint:=a 
        ;;

    2)

        echo "Building workspace and launching Gazebo..."

        # rm -rf build/ log/ install/

        rm src/assignment2_erl/marker_images_robot/*

        source /opt/ros/jazzy/setup.bash
        colcon build
        source install/local_setup.bash

        cd src/ 
        ros2 launch assignment2_erl spawn_assignment_robot.launch.py first_waypoint:=a robot_number:=2
        ;;

    3)

        # rm -rf build/ log/ install/

        source /opt/ros/jazzy/setup.bash
        colcon build
        source install/local_setup.bash


        cd src/ 
        ros2 launch assignment2_erl spawn_mapping.launch.py
        ;;
    4)
        
        source /opt/ros/jazzy/setup.bash
        source install/local_setup.bash

        echo "--------------------------------"
        echo "Looking for the active topics..."
        echo "--------------------------------"
        echo ""

        ros2 topic list
        ;;

    5)

        source /opt/ros/jazzy/setup.bash
        source install/local_setup.bash

        echo "--------------------------------"
        echo "Enter the name of the topic you want to display from the list:"
        echo ""
        ros2 topic list
        echo "--------------------------------"

        read -p "Enter your choice: " topic_name
        
        echo ""
        echo "Starting to listen to the topic: $topic_name"
        echo "Press Ctrl+C to stop viewing and return to the menu (if handled)."
        echo "--------------------------------"
        
        # Executes the ros2 command to print the topic output
        ros2 topic echo "$topic_name"
        ;;

    6)

        source /opt/ros/jazzy/setup.bash
        source install/local_setup.bash

        ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/rosbot_2/cmd_vel
        # ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/rosbot_2/cmd_vel
        ;;
        
    *)
        echo "Invalid option."
        read -p "Press Enter to exit..."
        exit 1
        ;;

esac