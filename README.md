## Simple EKF python implementation

The python3 implementation of Extended Kalman Filter.

This project implements a 2D localization system for a real-scale car using
an Extended Kalman Filter (EKF). The vehicle state is estimated by fusing data
from multiple sensors:

- GNSS (GPS)
- IMU (gyroscope and accelerometer)
- Wheel odometry
- Steering angle

The system assumes:
- Flat terrain (no roll/pitch)
- Ackermann steering geometry
- Local ENU reference frame
- Bias-aware IMU modeling

The estimator is designed with modularity in mind:
- Motion model and EKF core are sensor-agnostic
- Each sensor implements its own measurement model
- Synthetic datasets are provided for validation

## Usage example

launch pkg:
```bash
ros2 launch simpleekf ekf.launch.py
```

perform unit-tests:
```bash
colcon test
```

review results of test
```bash
colcon test-result --all --verbose
```

## Documentatio

This documentation describes the mathematical formulation,
software architecture, and usage examples.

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

### Prediction Model

## Descrete-time

For time step $\Delta t$:

$x_{k+1} = x_k + v_k \cos\psi_k \Delta t$

$y_{k+1} = y_k + v_k \sin\psi_k \Delta t$

$\psi_{k+1} = \psi_k + \left(\frac{v_k}{L}\tan\delta_k - b_{\omega,k}\right)\Delta t$

$v_{k+1} = v_k + (a_{x,k}^{imu} - b_{a,k})\Delta t$

All sensors inherit from a common abstract base class and implement:
- Measurement function $h(x,u)$
- Sensor Lever Arm $r$
	- $r_x$ - forward
	- $r_y$ - left
- Jacobian $H = \partial h / \partial x$

### Sensors models 

## GPS Sensor

GPS measure position \
$z = \begin{bmatrix} x \\ y \end{bmatrix}$

GPS sensor position wrt to vehicle origin \
$r = \begin{bmatrix} r_x \\ r_y \end{bmatrix}$

Rotation matrix \
$R(\psi) = \begin{bmatrix} cos(\psi) & -sin(\psi) \\ sin(\psi) & cos(\psi)  \end{bmatrix}$

GPS positions with translation and rotation to the vehicle origin \
$\hat{z} = z + R(\psi)r$

Jacobian \
$H = \begin{bmatrix} 1 & 0 & -r_x sin(\psi) - r_y cos(\psi) & 0 & 0 & 0 \\ 0 & 1 & r_x cos(\psi) - r_y sin(\psi) & 0 & 0 & 0  \end{bmatrix}$
## Wheel Speed Sensor

$z = v + \nu$
## Gyroscope Sensor

Yaw-rate measurement: \
$z = \frac{v}{L}\tan(\delta) + b_\omega + \nu$ \
Steering angle is treated as a known input.

## Accelerometer Sensor

Longitudinal accelerometer: \
$z_{acc} ​=(a_x​−b_a​)−(\frac{v}{L}tan({\delta}))^2r_y​+\dot{\omega}r_y​+\nu$

$a_x^{sensor}​=a_x^ref​−\omega^2r_y​+\dot{\omega}r_y​$,\
where: \
	$\omega = \dot{\psi}$ \
	$r_y$ - lateral offset \

Jacobian \
$H_{acc}​=\begin{bmatrix}0 & ​0 & ​0 & ​\frac{2v}{L^2}​tan^2(\delta)r_y​​ & 0​ & −1​\end{bmatrix}$ \
Used primarily to improve accelerometer bias observability,
especially during standstill.
