#!/bin/bash

BASE_DIR="/home/fly/uav_ros2_v3_ws/show"

DIRS=(
    "basic_info"
    "env_files"
    "depth_files"
    "img_files"
    "path_files"
)

for dir in "${DIRS[@]}"; do
    TARGET="$BASE_DIR/$dir"
    
    if [ -d "$TARGET" ]; then
        echo "Clearing $TARGET ..."
        rm -rf "$TARGET"/*
        echo "Done."
    else
        echo "Directory $TARGET does not exist."
    fi
done

echo "All specified directories have been processed."
