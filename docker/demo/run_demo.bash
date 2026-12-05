#!/bin/bash
# Headless FSM replication demo (runs as user fsm_lidar_odometry inside the image).
#  1. colcon test: upstream gtests (incl. golden cross-version comparison of the
#     matcher on bundled scan fixtures) and launch tests of the node.
#  2. End-to-end ROS 2 run: launch the node, feed simulated panoramic scans along
#     a known trajectory (noise-free and with 1 cm range noise), compare the
#     published pose estimates with ground truth.
# Prints '[demo] RESULT: PASS|FAIL'.
# (no set -u: ROS setup scripts reference unset variables)
source /opt/ros/lyrical/setup.bash
source "$HOME/ros2_ws/install/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-51}"
export RCUTILS_COLORIZED_OUTPUT=0
SKIP_TESTS="${SKIP_TESTS:-0}"
rc_tests=0

if [ "$SKIP_TESTS" != "1" ]; then
  echo "[demo] === 1/2 colcon test (upstream unit, golden and launch tests) ==="
  cd "$HOME/ros2_ws"
  colcon test --packages-select fsm_lidar_odometry --event-handlers console_direct- \
      --return-code-on-test-failure > /tmp/colcon_test.log 2>&1
  rc_tests=$?
  colcon test-result --all --verbose 2>&1 | tail -n 40
  echo "[demo] colcon test exit code: $rc_tests"
fi

echo "[demo] === 2/2 end-to-end lidar odometry (ROS_DOMAIN_ID=$ROS_DOMAIN_ID) ==="
rc_odom=0
for sigma in 0.0 0.01; do
  ros2 launch fsm_lidar_odometry fsm_lidar_odometry.launch.xml > /tmp/node_${sigma}.log 2>&1 &
  LPID=$!
  python3 /opt/fsm_demo/odometry_demo.py --scans 80 --sigma "$sigma" || rc_odom=1
  # background jobs ignore SIGINT in non-interactive bash: use SIGTERM, then SIGKILL
  kill -TERM $LPID 2>/dev/null
  for _ in $(seq 20); do kill -0 $LPID 2>/dev/null || break; sleep 0.5; done
  kill -KILL $LPID 2>/dev/null; pkill -KILL -f fsm_lidar_odometry_interface_node 2>/dev/null
  wait $LPID 2>/dev/null
  grep -E "WARN|ERROR" /tmp/node_${sigma}.log | head -5
done

if [ $rc_tests -eq 0 ] && [ $rc_odom -eq 0 ]; then
  echo "[demo] RESULT: PASS"; exit 0
else
  echo "[demo] RESULT: FAIL (tests rc=$rc_tests, odometry rc=$rc_odom)"; exit 1
fi
