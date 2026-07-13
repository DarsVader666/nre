# Orin Xingying Flight Runbook

This note covers the current real-flight path:

```text
VRPN pose/twist -> XingyingReceiver -> ENU state -> NmpcNode -> MAVROS attitude target
```

Coordinate conversion is performed internally by `XingyingReceiver`. There is
no intermediate `/xingying/pose_ned` topic or standalone transform node.

## 1. Copy Current Flight Files To Orin

Run on the host:

```bash
cd /home/d1c/ros2_ws

rsync -avR \
  src/trajectory_generator/CMakeLists.txt \
  src/trajectory_generator/package.xml \
  src/trajectory_generator/src/main_real.cpp \
  src/trajectory_generator/src/nmpc_node.cpp \
  src/trajectory_generator/src/communication_module.cpp \
  src/trajectory_generator/src/xingying_receiver.cpp \
  src/trajectory_generator/src/coordinate_transform.cpp \
  src/trajectory_generator/src/model_predictive_control.cpp \
  src/trajectory_generator/src/planner.cpp \
  src/trajectory_generator/src/trajectory_generator.cpp \
  src/trajectory_generator/include/trajectory_generator/ \
  src/trajectory_generator/c_generated_code/ \
  src/trajectory_generator/config/config.yaml \
  src/trajectory_generator/launch/planner.launch.py \
  src/trajectory_generator/launch/mavros_px4_no_home.launch.xml \
  orin:/home/d1c/ros2_ws/
```

If the `orin` SSH alias is unavailable, replace `orin:` with
`d1c@192.168.1.118:`.

## 2. Build On Orin

```bash
ssh orin
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select trajectory_generator --symlink-install
source install/setup.bash
```

If acados libraries are not found:

```bash
export LD_LIBRARY_PATH="$HOME/acados/lib:/usr/local/lib:$LD_LIBRARY_PATH"
ldd ~/ros2_ws/install/trajectory_generator/lib/trajectory_generator/nmpc_real_node \
  | grep -E 'not found|acados|blasfeo|hpipm'
```

## 3. Start Real-Flight Stack

The launch file starts MAVROS, the VRPN client, and `nmpc_real_node`. OFFBOARD
mode remains controlled by the external transmitter.

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export LD_LIBRARY_PATH="$HOME/acados/lib:/usr/local/lib:$LD_LIBRARY_PATH"

ros2 launch trajectory_generator planner.launch.py \
  xingying_server:=192.168.1.106 \
  xingying_port:=3883 \
  start_vrpn:=true \
  use_sitl:=false
```

The default rigid body is `yeshouxianbei`. Before OFFBOARD, the controller
continuously publishes a setpoint that holds the first received position.
The planned trajectory clock starts when MAVROS reports `OFFBOARD`.

## 4. Preflight Checks

Verify the nodes and raw Xingying inputs:

```bash
ros2 node list | grep -E 'nmpc|offboard_control|vrpn|mavros'
ros2 topic hz /vrpn_mocap/yeshouxianbei/pose
ros2 topic hz /vrpn_mocap/yeshouxianbei/twist
ros2 topic echo --once /vrpn_mocap/yeshouxianbei/pose
ros2 topic echo --once /vrpn_mocap/yeshouxianbei/twist
ros2 topic echo --once /mavros/state
ros2 topic echo --once /mavros/setpoint_raw/attitude
```

Do not enter OFFBOARD unless pose and twist are updating continuously, MAVROS
is connected, the pose quaternion is valid, and the attitude setpoint topic is
being published.

The converted ENU state is deliberately internal and therefore cannot be
echoed as a separate ROS topic. Use the raw VRPN topics for input checks and a
debug publisher or rosbag instrumentation when converted-state inspection is
needed.

## 5. Record A Flight Bag

Recording is enabled by default in `planner.launch.py`. Disable it with
`record:=false`. Bags are written under `/home/d1c/ros2_ws/logs`.

The configured bag includes the raw VRPN pose/twist, MAVROS odometry and
attitude setpoints, plus any available NMPC diagnostic topics.

## 6. Start Only The VRPN Client

Use this when checking Xingying without starting the controller:

```bash
ros2 run vrpn_mocap client_node \
  --ros-args \
  -r __ns:=/vrpn_mocap \
  -p server:=192.168.1.106 \
  -p port:=3883 \
  -p frame_id:=world \
  -p update_freq:=100.0 \
  -p refresh_freq:=1.0 \
  -p use_vrpn_timestamps:=false
```

Alternatively, use the recording launch:

```bash
ros2 launch trajectory_generator xingying_bag.launch.py \
  xingying_server:=192.168.1.106 \
  xingying_port:=3883 \
  rigid_body:=yeshouxianbei \
  record:=false
```

## 7. Common Checks

No raw Xingying data:

```bash
ros2 node list | grep vrpn
ros2 topic list | grep vrpn_mocap
ss -tn | grep 3883
```

No MAVROS data:

```bash
ros2 node list | grep mavros
ros2 topic echo --once /mavros/state
```

Controller exits because an acados library is missing:

```bash
export LD_LIBRARY_PATH="$HOME/acados/lib:/usr/local/lib:$LD_LIBRARY_PATH"
ldd ~/ros2_ws/install/trajectory_generator/lib/trajectory_generator/nmpc_real_node \
  | grep -E 'not found|acados|blasfeo|hpipm'
```
