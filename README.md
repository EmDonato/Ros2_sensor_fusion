# Local odometry from wheels and IMU

A wheel can spin while the robot barely moves. A gyro can report a small
turn while the robot is stationary. This six-state extended Kalman filter
uses both measurements and the accepted drive command to estimate motion
between map updates.

## Follow one prediction

1. `/cmd_vel/accepted` sets the target forward speed and yaw rate. A
   first-order model predicts how quickly the base responds.
2. `/enc/twist_meas` corrects both speeds. The z-axis gyro on `/imu` helps
   separate body rotation from gyro bias.
3. The node publishes `/odom` and, by default, `odom → base_link`. SLAM
   independently adjusts `map → odom`.

The state contains x, y, heading, forward speed, yaw rate and gyro bias.
The filter cannot recover absolute position from these inputs alone.

## Inspect the estimate

From the Open-PiRobot root, with the STM32 connected, run

```bash
./Open-PiRobot.sh create stm32 fusion
docker exec open-pi-sensor-fusion bash -lc 'source /opt/ros/jazzy/setup.bash && ros2 topic echo /odom --once --field twist.twist'
./Open-PiRobot.sh stop fusion stm32
```

Compare `/odom` with `/odom/solo` over the same interval. Expect the pose
origins to differ after a restart. Compare changes in heading and distance.

## Tune with a recorded run

Start with [ekf.yaml](config/ekf.yaml). Verify wheel geometry, signs and
timestamps before changing variances. The default uses body velocities.
Joint-state mode requires wheel names and the correct rotation signs.
See the [worked example](https://github.com/EmDonato/Open-PiRobot/blob/main/docs/motion-and-fusion.md)
and [filter implementation](src/ekf/src/ekf_node.cpp).

[Technical reference](docs/reference.md) · [Open-PiRobot](https://github.com/EmDonato/Open-PiRobot) · [System architecture](https://github.com/EmDonato/Open-PiRobot/blob/main/docs/architecture.md)
