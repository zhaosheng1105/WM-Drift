# Tianbot figure-eight trial data

These files cover the completed `session_20261204_212348` trial reported in the manuscript. Follow mode starts at `t_s = 0` and ends at 20.011 s. The virtual leader slows from 2.40 to 1.85 m/s between 6 and 7.5 s, holds until 9.5 s, and returns to 2.40 m/s by 11 s. The target center distance is 1.35 m.

| File | Contents and timestamps |
| --- | --- |
| [Trajectory](trajectory.csv) | All 200 time-matched localization samples. Ego center pose, heading, body velocities, and sideslip come from the log. The virtual-leader trajectory, gap, cross-track distance, and reference sideslip were reconstructed offline. |
| [Reference path](reference-path.csv) | Reconstructed figure-eight path in the same planar coordinates as the trajectory. |
| [IMU](imu.csv) | All 1,001 onboard IMU samples in the follow period, with gyroscope and accelerometer channels on the message clock. |
| [Motor feedback](motor-feedback.csv) | All 1,001 feedback samples of four-wheel output torque, shaft speed, and feedback age on the message clock. Signed shaft power is the product of output torque and shaft speed. |
| [Wheel torque commands](wheel-torque-commands.csv) | All 2,000 feedforward torque commands in the follow period, timed by bag receipt. Wheel order is front left, front right, rear left, rear right. |
| [Events](events.csv) | Controller log times for entry into follow mode and successful completion. |

The original camera recording has its own clock. The synchronized replay aligns the footage to the logged ego trajectory by matching visible chassis positions to the recorded planar positions after compensating for camera pan. Follow-mode entry aligns to about 0.37 s in the original clip, rounded to the nearest 30 fps camera frame. The replay interpolates position and heading between logged samples for display.
