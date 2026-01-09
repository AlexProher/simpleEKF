## Simple EKF python implementation

The python3 implementation of Extended Kalman Filter.

The filter consider prediction model with:
 - 6 states (x, y, v, yaw, biass_imu_acc_x, biass_imu_gyro_z);
 - 2 inputs (acc, steer_angle).

The filter uses sensors model for correction:
 - imu acceleration;
 - imu gyroscope;
 - wheel odometry;
 - gps.

The project includes notebook with synth data generation for performance verification

The next step is wrapping the project to the ROS2 in order to operate with real data.
