# Orin Xingying Flight Runbook

This note collects the commands used to copy the latest host-side code to the
Orin, build it, launch the Xingying/VRPN feedback pipeline, and echo the key
topics.

Assumptions:

- Host workspace: `/home/d1c/ros2_ws`
- Orin workspace: `/home/d1c/ros2_ws`
- Orin SSH alias: `orin`
- Orin user/IP fallback: `d1c@192.168.1.118`
- Xingying VRPN server: `192.168.1.106:3883`
- Rigid body name: `yeshouxianbei`
- Host ROS: Jazzy
- Orin ROS: Humble

## 1. Copy Files From Host To Orin

Run on the host computer, not inside SSH.

Required for flight:

```bash
cd /home/d1c/ros2_ws

rsync -avR \
  src/trajectory_generator/src/control.cpp \
  src/trajectory_generator/include/trajectory_generator/control.h \
  src/trajectory_generator/launch/planner.launch.py \
  orin:/home/d1c/ros2_ws/
```

If the `orin` alias does not work:

```bash
rsync -avR \
  src/trajectory_generator/src/control.cpp \
  src/trajectory_generator/include/trajectory_generator/control.h \
  src/trajectory_generator/launch/planner.launch.py \
  d1c@192.168.1.118:/home/d1c/ros2_ws/
```

Optional test/recording utilities:

```bash
cd /home/d1c/ros2_ws

rsync -avR \
  src/trajectory_generator/CMakeLists.txt \
  src/trajectory_generator/src/xingying_transform_node.cpp \
  src/trajectory_generator/launch/xingying_bag.launch.py \
  src/trajectory_generator/scripts/plot_xingying_bag.py \
  orin:/home/d1c/ros2_ws/
```

## 2. Build On Orin

Run on the Orin.

```bash
ssh orin
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select trajectory_generator
source install/setup.bash
```

If `offboard_node` reports missing acados libraries, set:

```bash
export LD_LIBRARY_PATH=/usr/local/lib:$LD_LIBRARY_PATH
```

Check dynamic libraries:

```bash
ldd ~/ros2_ws/install/trajectory_generator/lib/trajectory_generator/offboard_node \
  | grep -E 'not found|acados|blasfeo|hpipm'
```

Expected output should resolve libraries, for example:

```text
libacados.so => /usr/local/lib/libacados.so
libhpipm.so => /usr/local/lib/libhpipm.so
libblasfeo.so.0 => /usr/local/lib/libblasfeo.so.0
```

## 3. Launch On Orin

Run on the Orin.

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export LD_LIBRARY_PATH=/usr/local/lib:$LD_LIBRARY_PATH

ros2 launch trajectory_generator planner.launch.py \
  xingying_server:=192.168.1.106 \
  xingying_port:=3883 \
  start_vrpn:=true \
  use_sitl:=false
```

The launch should print lines like:

```text
Xingying VRPN server: 192.168.1.106:3883
Xingying pose topic: /vrpn_mocap/yeshouxianbei/pose
Control node initialized (strict Xingying state feedback)
PX4 local position / attitude feedback is disabled
```

Do not fly unless `/offboard_control`, `/xingying/pose_ned`, and
`/real_trajectory` are visible.

```bash
ros2 node list | grep offboard
ros2 topic list | grep -E 'xingying|real|vrpn|fmu'
```

## 4. Echo Raw Xingying VRPN Topics

Run on the Orin, or on the host if the host is directly connected to the
Xingying VRPN server.

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

Raw Xingying position:

```bash
ros2 topic echo /vrpn_mocap/yeshouxianbei/pose --field pose.position
```

Raw Xingying quaternion:

```bash
ros2 topic echo /vrpn_mocap/yeshouxianbei/pose --field pose.orientation
```

Raw full pose:

```bash
ros2 topic echo /vrpn_mocap/yeshouxianbei/pose
```

If ROS cannot determine the type:

```bash
ros2 topic echo /vrpn_mocap/yeshouxianbei/pose \
  geometry_msgs/msg/PoseStamped \
  --field pose.orientation
```

## 5. Echo Converted Topics

PX4 NED position:

```bash
ros2 topic echo /xingying/pose_ned --field pose.position
```

PX4 NED quaternion:

```bash
ros2 topic echo /xingying/pose_ned --field pose.orientation
```

PX4 NED full pose:

```bash
ros2 topic echo /xingying/pose_ned --field pose
```

ROS ENU/map position:

```bash
ros2 topic echo /real_trajectory --field pose.position
```

ROS ENU/map quaternion:

```bash
ros2 topic echo /real_trajectory --field pose.orientation
```

Slow echo, once every 0.5 seconds:

```bash
while true; do
  printf '[%s] /xingying/pose_ned.pose\n' "$(date +%H:%M:%S)"
  ros2 topic echo --once /xingying/pose_ned --field pose
  sleep 0.5
done
```

## 6. Start Only VRPN Client

Use this when you only want raw Xingying data and do not want to start
`offboard_node`.

On Orin:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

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

On host with Jazzy:

```bash
cd /home/d1c/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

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

## 7. Optional Transform-Only Launch

Use this to test the Xingying conversion without starting offboard control.

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch trajectory_generator xingying_bag.launch.py \
  xingying_server:=192.168.1.106 \
  xingying_port:=3883 \
  rigid_body:=yeshouxianbei \
  record:=false
```

Then echo:

```bash
ros2 topic echo /xingying/pose_ned --field pose.position
ros2 topic echo /xingying/pose_ned --field pose.orientation
ros2 topic echo /real_trajectory --field pose.position
```

## 8. XRCE Agent Checks

PX4 must communicate with ROS 2 through XRCE Agent for `/fmu/*` topics.

Check if an agent is running:

```bash
ss -lunp | grep 8888
ps -ef | grep -i xrce | grep -v grep
```

Start manually if needed:

```bash
micro-xrce-dds-agent udp4 -p 8888
```

Or snap path:

```bash
/snap/bin/micro-xrce-dds-agent udp4 -p 8888
```

If launch prints `bind error | port: 8888, errno: 98`, another agent is already
using the port. Check `/fmu` topics:

```bash
ros2 topic list | grep /fmu
```

## 9. Common Problems

No `/xingying/pose_ned`:

```bash
ros2 node list | grep offboard
ros2 topic list | grep -E 'vrpn|xingying|real'
```

If `/vrpn_mocap/yeshouxianbei/pose` exists but `/xingying/pose_ned` does not,
`offboard_node` is not running or has exited.

`offboard_node` exits with `libacados.so` missing:

```bash
export LD_LIBRARY_PATH=/usr/local/lib:$LD_LIBRARY_PATH
ldd ~/ros2_ws/install/trajectory_generator/lib/trajectory_generator/offboard_node \
  | grep -E 'not found|acados|blasfeo|hpipm'
```

Launch waits forever with `Still waiting...`:

```bash
ros2 topic list | grep /fmu
ros2 topic echo --once /fmu/out/timesync_status
```

If no `/fmu/out/timesync_status` exists, PX4 and XRCE Agent are not connected.

Need to SSH to Orin:

```bash
ssh orin
```

Fallback:

```bash
ssh d1c@192.168.1.118
```

If SSH host key changed:

```bash
ssh-keygen -R 192.168.1.118
ssh d1c@192.168.1.118
```

