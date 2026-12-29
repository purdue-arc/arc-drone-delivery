# gazebo_scan_bridge

Gazebo Classic lidar -> `/livox/points` (`sensor_msgs/PointCloud2`), standing
in for the Livox Mid-360 driver in simulation. The code comment at the top of
`src/gazebo_scan_bridge.cpp` explains why a bridge is needed at all.

It is built and run on the **host**, against ROS 2 **Humble**, because that is
where the gazebo11 development headers are. The rest of the stack runs Jazzy
in the container; `PointCloud2` is wire-compatible between the two.

```bash
# on the host, in a workspace OUTSIDE the repo (a host build/ or install/
# inside the repo is what once broke the container build; see
# flight_software/docker/entrypoint.sh)
source /opt/ros/humble/setup.bash
mkdir -p ~/scan_bridge_ws && cd ~/scan_bridge_ws
colcon build --base-paths <repo>/simulation/gazebo_scan_bridge
source install/setup.bash
ros2 run gazebo_scan_bridge gazebo_scan_bridge
```

The container never builds it: it sits outside `simulation/packages/`, the
only simulation folder the container is told about.

Gazebo Harmonic does not need it; there, the `gz_lidar` service does the same
job inside the container.
