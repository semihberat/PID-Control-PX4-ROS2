#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_control_mode.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <rclcpp/rclcpp.hpp>
#include <stdint.h>
#include <atomic>

#include <chrono>
#include <iostream>

#include "calculations/pid.hpp"
#include "calculations/geographic.hpp"
#include "calculations/quaternion_to_euler.hpp"

#define MAX_VELOCITY 15.0		  // m/s - Maximum horizontal velocity
#define MAX_ALTITUDE_VELOCITY 2.0 // m/s - Maximum vertical velocity
#define DECREASE_FACTOR 0.0025	  // Velocity reduction factor near target

using namespace std::chrono;
using namespace std::chrono_literals;
using namespace px4_msgs::msg;

/**
 * @brief Main offboard control node for autonomous GPS waypoint navigation
 *
 * This node:
 * 1. Subscribes to GPS position and vehicle attitude
 * 2. Calculates distance/bearing to target coordinates
 * 3. Uses PID controllers to generate velocity commands
 * 4. Publishes trajectory setpoints to PX4
 */
class OffboardControl : public rclcpp::Node
{
public:
	OffboardControl() : Node("offboard_control")
	{
		// Setup QoS profile for sensor data (best effort)
		rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
		auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);

		// Subscribe to GPS position
		gps_subscription_ = this->create_subscription<SensorGps>(
			"/fmu/out/vehicle_gps_position",
			qos,
			std::bind(&OffboardControl::gps_callback, this, std::placeholders::_1));

		attitude_subscription_ = this->create_subscription<VehicleAttitude>(
			"/fmu/out/vehicle_attitude",
			qos,
			std::bind(&OffboardControl::attitude_callback, this, std::placeholders::_1));

		offboard_control_mode_publisher_ = this->create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
		trajectory_setpoint_publisher_ = this->create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", 10);
		vehicle_command_publisher_ = this->create_publisher<VehicleCommand>("/fmu/in/vehicle_command", 10);

		offboard_setpoint_counter_ = 0;

		// Control loop at 10 Hz (dt = 0.1s)
		auto timer_callback = [this]() -> void
		{
			if (offboard_setpoint_counter_ == 10)
			{
				// After 10 setpoints, switch to offboard mode and arm
				this->publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);

				// Arm the vehicle
				this->arm();
			}

			// offboard_control_mode needs to be paired with trajectory_setpoint
			publish_offboard_control_mode();
			// Send velocity commands to reach target GPS coordinates
			this->goto_setpoint(47.396519, 8.546884, -10.0); // Example coordinates
			// stop the counter after reaching 11
			if (offboard_setpoint_counter_ < 11)
			{
				offboard_setpoint_counter_++;
			}
		};
		timer_ = this->create_wall_timer(duration<double>(dt), timer_callback);
	}

	void
	arm();
	void disarm();

private:
	rclcpp::TimerBase::SharedPtr timer_;

	rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
	rclcpp::Publisher<TrajectorySetpoint>::SharedPtr trajectory_setpoint_publisher_;
	rclcpp::Publisher<VehicleCommand>::SharedPtr vehicle_command_publisher_;
	rclcpp::Subscription<SensorGps>::SharedPtr gps_subscription_;
	rclcpp::Subscription<VehicleAttitude>::SharedPtr attitude_subscription_;

	std::atomic<uint64_t> timestamp_; //!< common synced timestamped

	uint64_t offboard_setpoint_counter_; //!< counter for the number of setpoints sent
	struct VehicleGlobalPosition
	{
		double lat_deg;
		double lon_deg;
		double alt_msl_m;
	};

	struct NavigationWaypoints
	{
		VehicleGlobalPosition loc1;
		VehicleGlobalPosition loc2;
	};
	double goal_theta_;
	double q_y;

	double desired_xy_vel = std::min(MAX_VELOCITY, 5.0);

	bool first_gps_received_ = false;
	bool first_attitude_received_ = false;
	float dt = 0.1; // Control loop period: 10 Hz

	// PID Controllers with tuned gains
	// Yaw PD: aggressive enough to track heading, derivative filtered
	PIDController yaw_pd_controller_{1.0, 0.0, 0.25};

	// Position-to-velocity PID (horizontal): outputs body-frame desired velocity
	PIDController vel_pid_controller_{0.85, 0.001, 0.025};

	// Altitude PID: includes integral to fight gravity; vertical speed limited
	PIDController alt_pid_controller_{0.85, 0.08, 0.25};

	EulerAngles euler_angles_;

	NavigationWaypoints navigation_waypoints_;

	void attitude_callback(const VehicleAttitude::SharedPtr msg);
	void publish_offboard_control_mode();
	void publish_trajectory_setpoint(float vx, float vy, float vz, float yaw_speed);
	void publish_vehicle_command(uint16_t command, float param1 = 0.0, float param2 = 0.0);
	void goto_setpoint(double lat, double lon, double alt);
	void gps_callback(const SensorGps::SharedPtr msg);
};

void OffboardControl::gps_callback(const SensorGps::SharedPtr msg)
{
	navigation_waypoints_.loc1.lat_deg = msg->latitude_deg;
	navigation_waypoints_.loc1.lon_deg = msg->longitude_deg;
	navigation_waypoints_.loc1.alt_msl_m = msg->altitude_msl_m;
	first_gps_received_ = true;
}

void OffboardControl::attitude_callback(const VehicleAttitude::SharedPtr msg)
{
	euler_angles_ = ToEulerAngles(Quaternion{
		msg->q[0],
		msg->q[1],
		msg->q[2],
		msg->q[3]});
	first_attitude_received_ = true;
}

/**
 * @brief Navigate to target GPS coordinates using velocity control
 * @param target_lat Target latitude (degrees)
 * @param target_lon Target longitude (degrees)
 * @param alt Target altitude MSL (meters, negative for NED)
 *
 * Strategy:
 * 1. Calculate distance and bearing to target
 * 2. Use PID to control yaw towards target
 * 3. Move at constant velocity when far, PID control when close
 * 4. Altitude control with smooth transitions
 */
void OffboardControl::goto_setpoint(double target_lat, double target_lon, double alt)
{
	// Wait for sensor data before controlling
	if (!first_gps_received_ || !first_attitude_received_)
	{
		RCLCPP_WARN(this->get_logger(), "Waiting for GPS and Attitude data...");
		return;
	}
	navigation_waypoints_.loc2.lat_deg = target_lat;
	navigation_waypoints_.loc2.lon_deg = target_lon;

	// Calculate bearing angle to target (yaw setpoint)
	goal_theta_ = Geographic::theta(
		navigation_waypoints_.loc1.lat_deg,
		navigation_waypoints_.loc1.lon_deg,
		navigation_waypoints_.loc2.lat_deg,
		navigation_waypoints_.loc2.lon_deg);

	// PD control for yaw: rotate drone to face target
	double rotation_speed_ = yaw_pd_controller_.calculate(
		goal_theta_,
		euler_angles_.yaw, dt); // Assuming a time delta of 0.1 seconds

	// Calculate x, y distance and total distance to target
	double dx, dy, d;
	std::tie(dx, dy, d) = Geographic::distanceEarth(
		navigation_waypoints_.loc1.lat_deg,
		navigation_waypoints_.loc1.lon_deg,
		navigation_waypoints_.loc2.lat_deg,
		navigation_waypoints_.loc2.lon_deg);

	// Altitude control: smooth transition when close
	double alt_speed = MAX_ALTITUDE_VELOCITY;
	double alt_distance = -alt - navigation_waypoints_.loc1.alt_msl_m;

	if (abs(alt_distance) < MAX_ALTITUDE_VELOCITY)
	{
		alt_speed = alt_distance * 0.85; // Proportional slowing
	}

	// Velocity control: constant when far, PID when close
	double vx = desired_xy_vel * (dx / d); // Project velocity towards target
	double vy = desired_xy_vel * (dy / d);

	if (d < desired_xy_vel) // If close to target, use PID for precision
	{
		vx = vel_pid_controller_.calculate(dx, 0.0, dt);
		vy = vel_pid_controller_.calculate(dy, 0.0, dt);
	}

	RCLCPP_INFO(this->get_logger(), "Distance to target: %f m", d);

	publish_trajectory_setpoint(vy, vx, -alt_speed, rotation_speed_);
}
/**
 * @brief Send a command to Arm the vehicle
 */
void OffboardControl::arm()
{
	publish_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0);

	RCLCPP_INFO(this->get_logger(), "Arm command send");
}

/**
 * @brief Send a command to Disarm the vehicle
 */
void OffboardControl::disarm()
{
	publish_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0);

	RCLCPP_INFO(this->get_logger(), "Disarm command send");
}

/**
 * @brief Publish the offboard control mode.
 *        For this example, only position and altitude controls are active.
 */
void OffboardControl::publish_offboard_control_mode()
{
	OffboardControlMode msg{};
	msg.position = false;
	msg.velocity = true;
	msg.acceleration = false;
	msg.attitude = false;
	msg.body_rate = false;
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	offboard_control_mode_publisher_->publish(msg);
}

/**
 * @brief Publish a trajectory setpoint
 *        For this example, it sends a trajectory setpoint to make the
 *        vehicle hover at 5 meters with a yaw angle of 180 degrees.
 */
void OffboardControl::publish_trajectory_setpoint(float vx, float vy, float vz, float yaw_speed)
{
	TrajectorySetpoint msg{};

	msg.velocity = {vx, vy, vz};
	msg.position = {NAN, NAN, NAN};
	msg.yaw = NAN;
	msg.yawspeed = yaw_speed; // [-PI:PI]
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	trajectory_setpoint_publisher_->publish(msg);
}

/**
 * @brief Publish vehicle commands
 * @param command   Command code (matches VehicleCommand and MAVLink MAV_CMD codes)
 * @param param1    Command parameter 1
 * @param param2    Command parameter 2
 */
void OffboardControl::publish_vehicle_command(uint16_t command, float param1, float param2)
{
	VehicleCommand msg{};
	msg.param1 = param1;
	msg.param2 = param2;
	msg.command = command;
	msg.target_system = 1;
	msg.target_component = 1;
	msg.source_system = 1;
	msg.source_component = 1;
	msg.from_external = true;
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	vehicle_command_publisher_->publish(msg);
}

int main(int argc, char *argv[])
{
	std::cout << "Starting offboard control node..." << std::endl;
	setvbuf(stdout, NULL, _IONBF, BUFSIZ);
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<OffboardControl>());

	rclcpp::shutdown();
	return 0;
}

/*
subscriber tanimlarini unutma
qosprofile ayarlari yapilaacak
quaternion -> y aks pozisyonu lazim olacak

*/