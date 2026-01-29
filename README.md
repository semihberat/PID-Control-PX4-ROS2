# Go-To-Position with ROS2 and PX4

<img width="603" height="422" alt="image" src="https://github.com/user-attachments/assets/73bb3876-7e5f-450e-a82b-06d9c6fe777d" />

## 📋 About This Project

This project implements an **autonomous offboard control system** for PX4-powered drones using ROS2. The system enables the drone to autonomously navigate to specified GPS coordinates using GPS and attitude sensor data for trajectory control and waypoint navigation.

**Key Features:**
- 🎯 GPS waypoint navigation with PID control
- 📐 Real-time distance and bearing calculations using Haversine formula
- 🔄 Quaternion to Euler angle conversion for attitude control
- 🚁 Smooth velocity transitions and altitude control
- ⚡ 10 Hz control loop for responsive flight

---

## 🏗️ System Architecture

The project consists of **three core calculation modules** and a **main control node**:

### 1. PID Controller (`calculations/pid.hpp`)

The **PID (Proportional-Integral-Derivative)** controller is a classic control algorithm that brings system output closer to a desired reference value.

**Mathematical Model:**
```
P_out = Kp × error
I_out = Ki × ∫(error × dt)
D_out = Kd × (error - previous_error) / dt
output = P_out + I_out + D_out
```

**How It Works:**
- `error = setpoint - pv` (target value - measured value)
- **Setpoint**: Target value you want to reach (e.g., 0 m/s velocity)
- **PV (Process Variable)**: Current measured value (e.g., 2 m/s velocity)
- **Example**: To decrease velocity from 2 m/s to 0 m/s → `setpoint=0`, `pv=2`, `error=-2`

**Usage in the Project:**

| Controller | Purpose | Gains (Kp, Ki, Kd) | Notes |
|-----------|---------|-------------------|-------|
| **yaw_pd_controller_** | Heading control | 1.0, 0.0, 0.25 | PD only (no integral) |
| **vel_pid_controller_** | Horizontal velocity | 0.85, 0.001, 0.025 | Smooth approach to target |
| **alt_pid_controller_** | Altitude control | 0.85, 0.08, 0.25 | Integral fights gravity |

---

### 2. Geographic Calculations (`calculations/geographic.hpp`)

Calculates distance and bearing between two GPS coordinates using the **Haversine Formula**.

**Haversine Formula:**
```
a = sin²(Δlat/2) + cos(lat1) × cos(lat2) × sin²(Δlon/2)
c = 2 × atan2(√a, √(1-a))
d = R × c  (R = 6371 km = Earth radius)
```

**Functions:**

**`distanceEarth(lat1, lon1, lat2, lon2)`**
- Returns: `(x, y, d)` tuple
  - `x`: East-West distance (meters)
  - `y`: North-South distance (meters)
  - `d`: Total distance (meters)
- Calculates distance between two GPS coordinates on spherical Earth
- Used to determine how far the drone is from target

**`theta(lat1, lon1, lat2, lon2)`**
- Returns: Bearing angle in radians
- Formula: `θ = atan2(x, y)`
- Determines which direction (heading) the drone should face
- Example: 0 rad = North, π/2 rad = East, π rad = South

---

### 3. Quaternion to Euler Conversion (`calculations/quaternion_to_euler.hpp`)

Converts orientation data from PX4's **quaternion format** to **Euler angles** (roll, pitch, yaw).

**Why It's Needed:**
- PX4 publishes attitude data in **quaternion** format (w, x, y, z) to avoid gimbal lock
- Control algorithms are more intuitive with **Euler angles** (roll, pitch, yaw)

**Conversion Formulas (3-2-1 Sequence):**
```
roll  = atan2(2(w×x + y×z), 1 - 2(x² + y²))
pitch = asin(2(w×y - z×x))
yaw   = atan2(2(w×z + x×y), 1 - 2(y² + z²))
```

**Euler Angles Explained:**
- **Roll**: Lateral tilt (left/right) - wings dipping
- **Pitch**: Forward/backward tilt - nose up/down
- **Yaw**: Compass direction (azimuth, heading) - which way drone faces

---

### 4. Main Control Node (`offboard_control.cpp`)

The main program running on ROS2 that orchestrates all control logic.

**Control Flow:**
```
1. Receive GPS + Attitude data (via callbacks)
2. Every 100ms (dt = 0.1s):
   a. Calculate distance and angle to target (Geographic module)
   b. Correct yaw error (yaw PID controller)
   c. Calculate velocity commands (velocity PID controller)
   d. Calculate altitude command (altitude PID controller)
   e. Send commands to drone (trajectory setpoint message)
3. First 10 cycles: Switch to offboard mode and arm
```

**Key Parameters:**
```cpp
MAX_VELOCITY = 15.0 m/s           // Maximum horizontal velocity
MAX_ALTITUDE_VELOCITY = 2.0 m/s   // Maximum vertical velocity
dt = 0.1 s                        // Control loop period (10 Hz)
desired_xy_vel = 5.0 m/s          // Cruising velocity
```

**`goto_setpoint()` Function Logic:**

1. **GPS Check**: Verify GPS and attitude data is available
2. **Angle Calculation**: Calculate bearing from current position to target
   ```cpp
   goal_theta = Geographic::theta(current_lat, current_lon, target_lat, target_lon)
   ```
3. **Yaw Control**: Rotate drone to face target direction
   ```cpp
   rotation_speed = yaw_pd_controller.calculate(goal_theta, current_yaw, dt)
   ```
4. **Distance Calculation**: Find x, y components and total distance to target
   ```cpp
   (dx, dy, d) = Geographic::distanceEarth(current_pos, target_pos)
   ```
5. **Velocity Vector Strategy**: 
   - **Far away** (d > 5m): Move at constant velocity
     ```cpp
     vx = desired_xy_vel × (dx / d)  // Normalize and scale
     vy = desired_xy_vel × (dy / d)
     ```
   - **Close to target** (d < 5m): Use PID for precision
     ```cpp
     vx = vel_pid_controller.calculate(dx, 0.0, dt)
     vy = vel_pid_controller.calculate(dy, 0.0, dt)
     ```
6. **Altitude Control**:
   - Large difference: Max velocity (2 m/s)
   - Small difference: Smooth transition (0.85 proportional gain)

**Coordinate System - NED (North-East-Down):**
- **X**: North (+), South (-)
- **Y**: East (+), West (-)
- **Z**: Down (+), Up (-)
- Commands published as `vy, vx, -alt_speed` (body frame transformation)

**ROS2 Topics:**

| Topic | Type | Direction | Purpose |
|-------|------|-----------|---------|
| `/fmu/out/vehicle_gps_position` | SensorGps | Subscribe | Current GPS coordinates |
| `/fmu/out/vehicle_attitude` | VehicleAttitude | Subscribe | Quaternion orientation |
| `/fmu/in/offboard_control_mode` | OffboardControlMode | Publish | Set velocity control mode |
| `/fmu/in/trajectory_setpoint` | TrajectorySetpoint | Publish | Velocity & yaw rate commands |
| `/fmu/in/vehicle_command` | VehicleCommand | Publish | Arm/Disarm, mode changes |

---

## 🚀 How It Works

### Startup Sequence
1. **Initialization**: Node starts and waits for GPS and attitude data
2. **Offboard Mode**: After 10 setpoints sent (~1 second), switches to offboard mode
3. **Arming**: Vehicle arms automatically after mode switch
4. **Control Loop**: 10 Hz timer begins sending velocity commands

### Flight Control Strategy

**Horizontal Movement:**
- **Phase 1 - Cruising** (distance > 5m): 
  - Move at constant velocity (5 m/s) towards target
  - Velocity vector points directly at target
- **Phase 2 - Approach** (distance < 5m):
  - Switch to PID position control
  - Velocity decreases as distance reduces
  - Smooth deceleration for precision landing

**Vertical Movement:**
- **Large altitude difference**: Climb/descend at max rate (2 m/s)
- **Small altitude difference** (< 2m): Proportional slowing (0.85 gain)
- Smooth altitude transitions prevent oscillations

**Heading Control:**
- Continuous PD correction towards target bearing
- Derivative term prevents overshoot
- Drone always faces direction of travel

---

## 📊 Control Strategy Summary

```
┌─────────────────────────────────────────────────┐
│           AUTONOMOUS FLIGHT CONTROL             │
├─────────────────────────────────────────────────┤
│                                                 │
│  GPS Position ──┐                               │
│                 ├─> Distance & Bearing          │
│  Target Coords ─┘         │                     │
│                           ▼                     │
│                    ┌──────────────┐             │
│   Current Yaw ────>│  Yaw PID     │──> Rotation │
│   Target Bearing ─>│  Controller  │    Rate     │
│                    └──────────────┘             │
│                           │                     │
│                           ▼                     │
│  Far from target?                               │
│   YES ──> Constant Velocity (5 m/s)             │
│   NO  ──> PID Velocity Control                  │
│                           │                     │
│                           ▼                     │
│                 Trajectory Setpoint             │
│                  (vx, vy, vz, yaw_rate)         │
│                           │                     │
│                           ▼                     │
│                      PX4 Autopilot              │
│                                                 │
└─────────────────────────────────────────────────┘
```

---

## 💻 Usage

### Build the Workspace
```bash
cd /home/semih/ws_remote_control
colcon build --packages-select px4_ros_com
source install/setup.bash
```

### Run the Node
```bash
ros2 run px4_ros_com offboard_control
```

### Change Target Coordinates
Edit [offboard_control.cpp](px4_ros_com/src/offboard_control.cpp) line ~67:
```cpp
this->goto_setpoint(47.396519, 8.546884, -10.0);  // lat, lon, altitude(NED)
//                  ^^^^^^^^  ^^^^^^^^  ^^^^^
//                  latitude  longitude altitude (negative = up)
```

### Monitor Flight
```bash
# Watch GPS position
ros2 topic echo /fmu/out/vehicle_gps_position

# Watch attitude
ros2 topic echo /fmu/out/vehicle_attitude

# Watch setpoints being sent
ros2 topic echo /fmu/in/trajectory_setpoint
```

---

## 🔧 Development Notes

### PID Tuning Tips
- **Increase Kp**: Faster response, but may overshoot
- **Increase Ki**: Eliminates steady-state error, but may cause oscillation
- **Increase Kd**: Dampens oscillations, but sensitive to noise
- Test in simulation before real flight!

### Safety Considerations
- Maximum velocities are capped for safety
- Always test new waypoints in SITL first
- GPS accuracy is ~2-5m (RTK needed for precision)
- Monitor battery level during autonomous flights

### Coordinate System Gotchas
- Altitude in NED: **negative values = up**, positive = down
- Always double-check lat/lon coordinates before flight
- Body frame vs NED frame: code handles transformation

### Common Issues
1. **"Waiting for GPS and Attitude data"**: 
   - Check PX4 is running and publishing topics
   - Verify QoS settings match PX4
2. **Drone doesn't arm**:
   - Ensure offboard mode prerequisites met (10 setpoints)
   - Check PX4 arming checks pass
3. **Oscillations near target**:
   - Reduce PID gains (especially Kp and Kd)
   - Increase transition threshold

---

## 📦 Requirements

- **ROS2**: Humble or Foxy
- **PX4 Autopilot**: v1.13+
- **px4_msgs**: ROS2 interface package
- **C++ Compiler**: C++17 or higher
- **Gazebo** (optional): For SITL simulation

---

## 📄 License

This project is shared as open source.

---

## 🤝 Contributing

Feel free to open issues or submit pull requests for improvements!

---

## 📚 References

- [PX4 Offboard Control](https://docs.px4.io/main/en/flight_modes/offboard.html)
- [ROS2 PX4 Interface](https://docs.px4.io/main/en/ros/ros2_comm.html)
- [Haversine Formula](https://en.wikipedia.org/wiki/Haversine_formula)
- [PID Control Theory](https://en.wikipedia.org/wiki/PID_controller)
