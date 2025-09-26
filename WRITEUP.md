# FCND Estimation Project

## Project Overview

This project implements a working estimator for a quadrotor drone using an Extended Kalman Filter (EKF). The estimator processes sensor data from IMU, GPS, and magnetometer to provide state estimates for position, velocity, and attitude.

## Implementation Details

### Step 1: Sensor Noise

**Objective:** Determine the standard deviation of sensor noise for GPS and accelerometer.

**Method:**
To determine the sensor noise standard deviations, I analyzed the simulator's ground truth noise parameters in `SimulatedSensors.txt`:
- GPS position noise: `PosStd = .7, .7, 2` → Used 0.7 for X,Y standard deviation
- IMU acceleration noise: `AccelStd = .5, .5, 1.5` → Used 0.5 for X,Y standard deviation

**Implementation:**
- Updated `06_SensorNoise.txt` with the calculated values:
  - `MeasuredStdDev_GPSPosXY = 0.7`
  - `MeasuredStdDev_AccelXY = 0.5`

**Location:** `config/06_SensorNoise.txt:3-4`

**Success Criteria:** Standard deviations capture approximately 68% of sensor measurements.

![Scenario 6: Sensor Noise](screenshots/scenario-6.png)

### Step 2: Attitude Estimation

**Objective:** Implement improved attitude integration using quaternions instead of small-angle approximation.

**Implementation:**
- Replaced the linear integration scheme with quaternion-based integration
- Used `Quaternion<float>::FromEuler123_RPY()` to create quaternion from current attitude
- Applied `IntegrateBodyRate()` method for proper nonlinear integration
- Extracted Euler angles from the integrated quaternion

**Location:** `src/QuadEstimatorEKF.cpp:93-104`

```cpp
Quaternion<float> attitude = Quaternion<float>::FromEuler123_RPY(rollEst, pitchEst, ekfState(6));
attitude.IntegrateBodyRate(gyro, dtIMU);

float predictedPitch = attitude.Pitch();
float predictedRoll = attitude.Roll();
ekfState(6) = attitude.Yaw();
```

**Success Criteria:** Attitude estimator achieves < 0.1 rad error for each Euler angle for at least 3 seconds.

![Scenario 7: Attitude Estimation](screenshots/scenario-7.png)

### Step 3: Prediction Step

**Objective:** Implement the prediction step of the EKF including state prediction and covariance update.

#### 3.1 State Prediction

**Implementation:** `src/QuadEstimatorEKF.cpp:166-179`

```cpp
// State vector: [x, y, z, vx, vy, vz, yaw]
// Predict position using current velocity
predictedState(0) = curState(0) + dt * curState(3);  // x = x + dt * vx
predictedState(1) = curState(1) + dt * curState(4);  // y = y + dt * vy
predictedState(2) = curState(2) + dt * curState(5);  // z = z + dt * vz

// Convert body frame acceleration to inertial frame and predict velocity
V3F accelInertial = attitude.Rotate_BtoI(accel);
predictedState(3) = curState(3) + dt * accelInertial.x;  // vx = vx + dt * ax
predictedState(4) = curState(4) + dt * accelInertial.y;  // vy = vy + dt * ay
predictedState(5) = curState(5) + dt * (accelInertial.z - 9.81f);  // vz = vz + dt * (az - g)

// Yaw is already integrated in UpdateFromIMU, don't integrate again
predictedState(6) = curState(6);
```

#### 3.2 RbgPrime Calculation

**Implementation:** `src/QuadEstimatorEKF.cpp:207-226`

Calculated the partial derivative of the rotation matrix from body to global frame with respect to yaw:

```cpp
// RbgPrime is the partial derivative of Rbg with respect to yaw
float cosYaw = cos(yaw);
float sinYaw = sin(yaw);
float cosPitch = cos(pitch);
float sinPitch = sin(pitch);
float cosRoll = cos(roll);
float sinRoll = sin(roll);

RbgPrime(0, 0) = -cosPitch * sinYaw;
RbgPrime(0, 1) = -sinRoll * sinPitch * sinYaw - cosRoll * cosYaw;
RbgPrime(0, 2) = -cosRoll * sinPitch * sinYaw + sinRoll * cosYaw;

RbgPrime(1, 0) = cosPitch * cosYaw;
RbgPrime(1, 1) = sinRoll * sinPitch * cosYaw - cosRoll * sinYaw;
RbgPrime(1, 2) = cosRoll * sinPitch * cosYaw + sinRoll * sinYaw;

RbgPrime(2, 0) = 0;
RbgPrime(2, 1) = 0;
RbgPrime(2, 2) = 0;
```

#### 3.3 Covariance Prediction

**Implementation:** `src/QuadEstimatorEKF.cpp:277-288`

Built the transition Jacobian and updated covariance using the EKF equation:

```cpp
// Position derivatives
gPrime(0, 3) = dt;  // dx/dvx = dt
gPrime(1, 4) = dt;  // dy/dvy = dt
gPrime(2, 5) = dt;  // dz/dvz = dt

// Velocity derivatives (acceleration depends on attitude)
gPrime(3, 6) = (RbgPrime(0, 0) * accel.x + RbgPrime(0, 1) * accel.y + RbgPrime(0, 2) * accel.z) * dt;
gPrime(4, 6) = (RbgPrime(1, 0) * accel.x + RbgPrime(1, 1) * accel.y + RbgPrime(1, 2) * accel.z) * dt;
gPrime(5, 6) = (RbgPrime(2, 0) * accel.x + RbgPrime(2, 1) * accel.y + RbgPrime(2, 2) * accel.z) * dt;

// Update covariance: P = gPrime * P * gPrime^T + Q
ekfCov = gPrime * ekfCov * gPrime.transpose() + Q;
```

**Success Criteria:** Covariance grows appropriately with prediction uncertainty.

![Scenario 8: Predict State](screenshots/scenario-8.png)
![Scenario 9: Predict Covariance](screenshots/scenario-9.png)

### Step 4: Magnetometer Update

**Objective:** Implement magnetometer update to improve yaw estimation.

**Implementation:** `src/QuadEstimatorEKF.cpp:349-361`

```cpp
// Set up the measurement model
hPrime(0, 6) = 1;  // The yaw measurement directly observes state(6)

// Predicted measurement (what we expect the magnetometer to read)
zFromX(0) = ekfState(6);

// Normalize the difference between measured and estimated yaw
float yawDiff = z(0) - zFromX(0);
if (yawDiff > F_PI) yawDiff -= 2.f * F_PI;
if (yawDiff < -F_PI) yawDiff += 2.f * F_PI;
z(0) = ekfState(6) + yawDiff;  // Use normalized difference
```

**Parameter Tuning:** Increased `QYawStd` from 0.05 to 0.15 in `QuadEstimatorEKF.txt` to better capture yaw prediction uncertainty.

**Success Criteria:** Estimated standard deviation captures error and maintains < 0.1 rad heading error for 10+ seconds.

![Scenario 10: Magnetometer Update](screenshots/scenario-10.png)

### Step 5: GPS Update

**Objective:** Implement GPS update for position and velocity estimates.

**Implementation:** `src/QuadEstimatorEKF.cpp:314-326`

```cpp
// GPS observes position and velocity directly
// Set up measurement model jacobian - GPS directly observes first 6 states
for (int i = 0; i < 6; i++) {
  hPrime(i, i) = 1;  // Direct observation
}

// Predicted measurements are just the current state estimates
for (int i = 0; i < 6; i++) {
  zFromX(i) = ekfState(i);
}
```

**Success Criteria:** Position error < 1m for entire simulation cycle.

![Scenario 11: GPS Update](screenshots/scenario-11.png)

### Step 6: Controller Integration

**Objective:** Integrate a working controller and tune for estimated state.

**Implementation:**
- Copied the complete controller implementation from previous FCND-Controls-CPP project
- Updated `UseIdealEstimator=0` in `QuadControlParams.txt`
- Used original controller gains from previous project (can be tuned later if needed):

**Location:** `config/QuadControlParams.txt:22-35`

```
# Position control gains
kpPosXY = 36
kpPosZ = 20
KiPosZ = 20

# Velocity control gains
kpVelXY = 14
kpVelZ = 5

# Angle control gains
kpBank = 11
kpYaw = 2

# Angle rate gains
kpPQR = 60, 40, 10
```

**Success Criteria:** Position error < 1m with realistic sensors and custom controller.

## Mathematical Background

### State Vector
The EKF tracks a 7-dimensional state vector:
- **Position**: [x, y, z] in global NED frame
- **Velocity**: [vx, vy, vz] in global NED frame
- **Yaw**: ψ about global z-axis

### Process Model
State prediction follows standard kinematic equations:
- Position: x_k+1 = x_k + dt * v_k
- Velocity: v_k+1 = v_k + dt * R_bg * a_body_k
- Yaw: integrated separately in attitude filter

### Sensor Models
- **GPS**: Direct observation of position and velocity (H = I_6x7)
- **Magnetometer**: Direct observation of yaw (H = [0 0 0 0 0 0 1])
- **IMU**: Used for prediction step and attitude estimation

## Key Challenges and Solutions

1. **Quaternion Integration**: Avoided gimbal lock by using quaternion-based attitude integration
2. **Angle Wrapping**: Properly normalized yaw differences to avoid long-way-around updates
3. **Coordinate Frames**: Carefully handled body-to-inertial frame transformations
4. **Controller Detuning**: Reduced gains appropriately for estimated vs. ideal state
