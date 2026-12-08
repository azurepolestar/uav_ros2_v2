#!/bin/bash
source install/setup.bash

if [ "$#" -ne 1 ]; then
    exit 1
fi

case $1 in
    1)
        ros2 run simulation simulation_rrt_node
        ;;
    2)
        ros2 run simulation simulation_prm_node
        ;;
    3)
        ros2 run simulation simulation_astar_node
        ;;
    4)
        ros2 run simulation simulation_thetastar_node
        ;;
    5)
        ros2 run simulation simulation_jps_node
        ;;

    11)
    	gnome-terminal -t "Rviz2" -x bash -c "rviz2 -d ./src/simulation/include/simulation.rviz;exec bash;"
    	gnome-terminal -t "SIM" -x bash -c "ros2 run simulation simulation_vis_node 1;exec bash;"
        ;;
    12)
    	gnome-terminal -t "Rviz2" -x bash -c "rviz2 -d ./src/simulation/include/simulation.rviz;exec bash;"
        gnome-terminal -t "SIM" -x bash -c "ros2 run simulation simulation_vis_node 2;exec bash;"
        ;;
    13)
    	gnome-terminal -t "Rviz2" -x bash -c "rviz2 -d ./src/simulation/include/simulation.rviz;exec bash;"
        gnome-terminal -t "SIM" -x bash -c "ros2 run simulation simulation_vis_node 3;exec bash;"
        ;;
    14)
    	gnome-terminal -t "Rviz2" -x bash -c "rviz2 -d ./src/simulation/include/simulation.rviz;exec bash;"
        gnome-terminal -t "SIM" -x bash -c "ros2 run simulation simulation_vis_node 4;exec bash;"
        ;;
    15)
    	gnome-terminal -t "Rviz2" -x bash -c "rviz2 -d ./src/simulation/include/simulation.rviz;exec bash;"
        gnome-terminal -t "SIM" -x bash -c "ros2 run simulation simulation_vis_node 5;exec bash;"
        ;;
    *)
        exit 1
        ;;
esac
