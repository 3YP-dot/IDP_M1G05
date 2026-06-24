# SAR UDP Odometry

Receives:

`ODOM,sequence,esp32_ms,motor_a_count,motor_b_count,heading_deg,imu_ready`

Publishes:

- `/odom`
- TF `odom -> base_link`

Build:

```bash
cd ~/robot_pi_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select sar_odometry
source install/setup.bash
```

Run:

```bash
ros2 launch sar_odometry udp_odometry.launch.py
```
