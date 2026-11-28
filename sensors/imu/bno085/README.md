# BNO085 body IMU

ATLAS calibration identifies a BNO085 9-DOF breakout. The breakout vendor,
firmware configuration and selected SH-2 reports still need confirmation on
the rover. This component approximates the calibrated gyroscope (report 0x02)
and gravity-inclusive accelerometer (0x01). SH-2 represents their axis values
in fixed point, Q9 in rad/s and Q8 in m/s². Native SDF gaussian_quantized
noise rounds each axis to the corresponding step after applying Gaussian noise.
The physical mounting, simulated motion, 100 Hz target and bridge settings
follow the existing body IMU configuration.

The inherited gyro and accelerometer standard deviations are 0.0002 rad/s
and 0.017 m/s² per axis before rounding. These are simulation assumptions.
Half a gyro step is about 4.9 gyro standard deviations, so a perfectly still
simulated gyro should usually report zero. A physical unit may show a residual
bias or vibration. The BNO085 offers multiple fused orientation reports.
Gazebo supplies the existing orientation estimate directly. Firmware fusion,
temperature-dependent drift, saturation, transport loss and covariance accuracy
need driver settings or measurements before they can be calibrated.

## Verification

Assemble the ATLAS profile with scripts/assemble.py and run the portable
registry tests. In a live Harmonic/Jazzy run, record /rover/imu/data with the
body level at rest, then rotate slowly about each axis. Check acquisition
stamps, frame imu_frame, a stationary acceleration magnitude near local g
and integer multiples of the report steps on all six axes. Compare with a
hardware bag at the same report rate before fitting bias or drift.

The ATLAS road-world assembly completed on macOS. All 16 portable registry
tests passed, including the new six-axis precision check and the existing
legacy model, bridge and topic checks. The ROS-dependent tests could not
load nav_msgs and sensor_msgs on this host. A subsequent headless Gazebo run in the Ubuntu VM verified the body IMU
through the generated ROS 2 bridge on /rover/imu/data. Other sensor instances
were disabled for this run.

| Road-world condition | Mean acceleration Z (m/s²) | Mean gyro Z (rad/s) | Rate from message stamps (Hz) |
| --- | ---: | ---: | ---: |
| Stationary | 9.8005 | 0.0000 | 100.00 |
| Turn command +0.4 rad/s | 9.8026 | +0.1918 | 100.00 |

Each row summarizes the last 200 of 350 received samples. Every analyzed
message carried imu_frame. All six acceleration and gyro channels landed
exactly on their specified report increments. The turning result confirms
direction of response. Measuring gyro accuracy would require comparing it
with the rover's actual simulated yaw rate during the same interval.

## References

- [CEVA BNO08X datasheet, sections 2.1 and 2.2](https://www.ceva-ip.com/wp-content/uploads/BNO080_085-Datasheet.pdf)
- [Hillcrest SH-2 reference manual, reports 0x01 and 0x02](https://www.roger-tech.com/pdf-50/BNO080.pdf)
