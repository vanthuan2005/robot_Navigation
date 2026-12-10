#!/usr/bin/env bash
set -eo pipefail
cd /workspace
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=87 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cat > /tmp/rn-test-dds.xml <<'XML'
<CycloneDDS><Domain id="any"><General><Interfaces><NetworkInterface name="lo" multicast="true"/></Interfaces><AllowMulticast>true</AllowMulticast></General></Domain></CycloneDDS>
XML
export CYCLONEDDS_URI=file:///tmp/rn-test-dds.xml
python3 -m unittest discover -s tests -p 'test_*.py'
ctest --test-dir ros2_ws/build/rn_odometry --output-on-failure
if [[ -d ros2_ws/build/rn_navigation ]]; then ctest --test-dir ros2_ws/build/rn_navigation --output-on-failure; fi
if [[ -d ros2_ws/build/rn_rviz ]]; then ctest --test-dir ros2_ws/build/rn_rviz --output-on-failure; fi
python3 tests/integration.py
