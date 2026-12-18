#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "chr_msgs/msg/chr_reference.hpp"
#include "chr_msgs/msg/chr_state.hpp"
#include "chr_msgs/msg/flight_diagnostics.hpp"
#include "chr_msgs/msg/palletrone_command.hpp"
#include "palletrone_flight_controller/allocation.hpp"
#include "palletrone_flight_controller/thrust_model.hpp"
#include "rclcpp/rclcpp.hpp"

namespace {
using Vec3 = std::array<double, 3>;

// Controller estimates include sub-percent uncertainty relative to the measured
// MuJoCo plant (5.874 kg, 0.230 m, 0.018 N m/N). The plant remains unchanged.
constexpr double kEstimatedMassKg = 5.90;
constexpr double kEstimatedRotorRadiusM = 0.229;
constexpr double kEstimatedReactionTorqueCoefficient = 0.0181;

Vec3 add(const Vec3 &a, const Vec3 &b) {
  return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}

Vec3 subtract(const Vec3 &a, const Vec3 &b) {
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

Vec3 multiply(const Vec3 &a, const Vec3 &b) {
  return {a[0] * b[0], a[1] * b[1], a[2] * b[2]};
}

Vec3 scale(const Vec3 &a, double value) {
  return {a[0] * value, a[1] * value, a[2] * value};
}

struct Quaternion {
  double w{1.0};
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

Quaternion normalized(Quaternion q) {
  const double norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (norm < 1e-12) return {};
  q.w /= norm;
  q.x /= norm;
  q.y /= norm;
  q.z /= norm;
  return q;
}

Quaternion conjugate(const Quaternion &q) { return {q.w, -q.x, -q.y, -q.z}; }

Quaternion product(const Quaternion &a, const Quaternion &b) {
  return {
    a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
  };
}

Vec3 world_to_body(const Quaternion &input, const Vec3 &v) {
  const auto q = normalized(input);
  return {
    (1 - 2 * (q.y * q.y + q.z * q.z)) * v[0] +
      2 * (q.x * q.y + q.w * q.z) * v[1] +
      2 * (q.x * q.z - q.w * q.y) * v[2],
    2 * (q.x * q.y - q.w * q.z) * v[0] +
      (1 - 2 * (q.x * q.x + q.z * q.z)) * v[1] +
      2 * (q.y * q.z + q.w * q.x) * v[2],
    2 * (q.x * q.z + q.w * q.y) * v[0] +
      2 * (q.y * q.z - q.w * q.x) * v[1] +
      (1 - 2 * (q.x * q.x + q.y * q.y)) * v[2],
  };
}

Vec3 orientation_error(const Quaternion &current_input, const Quaternion &desired_input) {
  const auto current = normalized(current_input);
  const auto desired = normalized(desired_input);
  auto error = product(conjugate(current), desired);
  const double sign = error.w >= 0.0 ? 1.0 : -1.0;
  return {2.0 * sign * error.x, 2.0 * sign * error.y, 2.0 * sign * error.z};
}

}  // namespace

class PalletroneFlightController final : public rclcpp::Node {
 public:
  PalletroneFlightController() : Node("palletrone_flight_controller") {
    control_hz_ = declare_parameter("control_hz", 250.0);
    mass_kg_ = declare_parameter("mass_kg", kEstimatedMassKg);
    gravity_ = declare_parameter("gravity", 9.81);
    position_kp_ = vector_parameter("position_kp", {4.0, 4.0, 7.0});
    position_ki_ = vector_parameter("position_ki", {0.05, 0.05, 0.2});
    position_kd_ = vector_parameter("position_kd", {4.0, 4.0, 5.0});
    position_integral_limit_ = vector_parameter("position_integral_limit", {1.0, 1.0, 1.0});
    attitude_kp_ = vector_parameter("attitude_kp", {8.0, 8.0, 4.0});
    attitude_ki_ = vector_parameter("attitude_ki", {3.0, 3.0, 1.0});
    attitude_kd_ = vector_parameter("attitude_kd", {2.0, 2.0, 1.2});
    attitude_integral_limit_ = vector_parameter(
      "attitude_integral_limit", {0.5, 0.5, 0.5});
    inertia_ = vector_parameter("inertia_diagonal_kg_m2", {0.18, 0.18, 0.20});
    dob_gain_ = vector_parameter("dob_gain", {0.0, 0.0, 0.0});
    dob_enabled_ = declare_parameter("dob_enabled", false);
    dob_cutoff_hz_ = declare_parameter("dob_cutoff_hz", 8.0);
    rotor_radius_m_ = declare_parameter("rotor_radius_m", kEstimatedRotorRadiusM);
    reaction_coefficient_ = declare_parameter(
      "reaction_torque_coefficient", kEstimatedReactionTorqueCoefficient);
    minimum_thrust_n_ = declare_parameter("minimum_thrust_n", 0.5);
    maximum_thrust_n_ = declare_parameter("maximum_thrust_n", 38.52);
    maximum_servo_angle_rad_ = declare_parameter("maximum_servo_angle_rad", 0.7);
    pwm_quadratic_n_per_us2_ = declare_parameter(
      "pwm_quadratic_n_per_us2", 4.045973e-5);
    pwm_linear_n_per_us_ = declare_parameter("pwm_linear_n_per_us", -0.048579);
    pwm_constant_n_ = declare_parameter("pwm_constant_n", 1.0186);
    pwm_min_us_ = declare_parameter("pwm_min_us", 1100.0);
    pwm_max_us_ = declare_parameter("pwm_max_us", 1900.0);
    pwm_normalized_limit_ = declare_parameter("pwm_normalized_limit", 0.8);
    reference_timeout_s_ = declare_parameter("reference_timeout_s", 0.5);
    const auto layout = declare_parameter<std::string>("rotor_layout", "chr");
    if (layout != "chr" && layout != "palletrone_380") {
      throw std::runtime_error("unknown rotor_layout: " + layout);
    }
    const double pivot_height = declare_parameter("tilt_axis_above_com_m", 0.);
    const double com_x = declare_parameter("com_x_m", 0.);
    const double com_y = declare_parameter("com_y_m", 0.);
    if (!std::isfinite(com_x) || !std::isfinite(com_y)) {
      throw std::runtime_error("invalid horizontal COM offset");
    }
    if (!std::isfinite(pivot_height)) throw std::runtime_error("invalid tilt pivot height");
    validate_parameters();
    geometry_ = {layout == "palletrone_380", rotor_radius_m_, reaction_coefficient_,
                 pivot_height, minimum_thrust_n_, maximum_thrust_n_, maximum_servo_angle_rad_,
                 com_x, com_y};
    RCLCPP_INFO(get_logger(), "Flight layout=%s mass=%.5f kg radius=%.3f m DOB=%s (%.3f Hz)",
                layout.c_str(), mass_kg_, rotor_radius_m_, dob_enabled_ ? "on" : "off",
                dob_cutoff_hz_);

    state_subscriber_ = create_subscription<chr_msgs::msg::ChrState>(
      "/chr/state", 1, [this](const chr_msgs::msg::ChrState::SharedPtr message) {
        state_ = message;
      });
    reference_subscriber_ = create_subscription<chr_msgs::msg::ChrReference>(
      "/chr/reference", 1, [this](const chr_msgs::msg::ChrReference::SharedPtr message) {
        reference_ = message;
        last_reference_time_ = now();
      });
    command_publisher_ = create_publisher<chr_msgs::msg::PalletroneCommand>(
      "/chr/actuator/palletrone", 1);
    diagnostics_publisher_ = create_publisher<chr_msgs::msg::FlightDiagnostics>(
      "/chr/diagnostics/flight", 1);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / control_hz_),
      std::bind(&PalletroneFlightController::update, this));
  }

 private:
  Vec3 vector_parameter(const std::string &name, const Vec3 &defaults) {
    const auto values = declare_parameter<std::vector<double>>(
      name, {defaults[0], defaults[1], defaults[2]});
    if (values.size() != 3) {
      throw std::runtime_error(name + " must contain exactly three values");
    }
    if (!std::all_of(values.begin(), values.end(), [](double value) {
        return std::isfinite(value);
      })) {
      throw std::runtime_error(name + " must contain only finite values");
    }
    return {values[0], values[1], values[2]};
  }

  void validate_parameters() const {
    if (control_hz_ <= 0.0 || mass_kg_ <= 0.0 || gravity_ <= 0.0 ||
        dob_cutoff_hz_ <= 0.0 || rotor_radius_m_ <= 0.0 ||
        reaction_coefficient_ <= 0.0 || maximum_servo_angle_rad_ <= 0.0 ||
        reference_timeout_s_ <= 0.0 || minimum_thrust_n_ < 0.0 ||
        maximum_thrust_n_ <= minimum_thrust_n_ ||
        pwm_quadratic_n_per_us2_ <= 0.0 || pwm_max_us_ <= pwm_min_us_ ||
        pwm_normalized_limit_ <= 0.0 || pwm_normalized_limit_ > 1.0) {
      throw std::runtime_error("invalid physical, rate, timeout, or actuator-limit parameter");
    }
  }

  void update() {
    if (!state_ || !reference_) return;
    if ((now() - last_reference_time_).seconds() > reference_timeout_s_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "CHR reference is stale; suppressing flight command");
      return;
    }

    const Vec3 position{
      state_->base_pose.position.x, state_->base_pose.position.y, state_->base_pose.position.z};
    const Vec3 velocity{
      state_->base_twist.linear.x, state_->base_twist.linear.y, state_->base_twist.linear.z};
    const Vec3 desired_position{
      reference_->base_pose.position.x, reference_->base_pose.position.y,
      reference_->base_pose.position.z};
    const Vec3 desired_velocity{
      reference_->base_twist.linear.x, reference_->base_twist.linear.y,
      reference_->base_twist.linear.z};
    const Vec3 position_error = subtract(desired_position, position);
    for (std::size_t i = 0; i < position_integral_.size(); ++i) {
      position_integral_[i] = std::clamp(
        position_integral_[i] + position_error[i] / control_hz_,
        -position_integral_limit_[i], position_integral_limit_[i]);
    }

    Vec3 world_force = scale(add(
      add(multiply(position_kp_, position_error), multiply(position_ki_, position_integral_)),
      multiply(position_kd_, subtract(desired_velocity, velocity))), mass_kg_);
    world_force[2] += mass_kg_ * gravity_;

    const Quaternion current{
      state_->base_pose.orientation.w, state_->base_pose.orientation.x,
      state_->base_pose.orientation.y, state_->base_pose.orientation.z};
    const Quaternion desired{
      reference_->base_pose.orientation.w, reference_->base_pose.orientation.x,
      reference_->base_pose.orientation.y, reference_->base_pose.orientation.z};
    const Vec3 omega{
      state_->base_twist.angular.x, state_->base_twist.angular.y,
      state_->base_twist.angular.z};
    const Vec3 desired_omega{
      reference_->base_twist.angular.x, reference_->base_twist.angular.y,
      reference_->base_twist.angular.z};
    const Vec3 attitude_error = orientation_error(current, desired);
    // Remove steady attitude errors from persistent external moments.
    for (std::size_t i = 0; i < attitude_integral_.size(); ++i) {
      attitude_integral_[i] = std::clamp(
        attitude_integral_[i] + attitude_error[i] / control_hz_,
        -attitude_integral_limit_[i], attitude_integral_limit_[i]);
    }
    Vec3 body_torque = add(
      add(multiply(attitude_kp_, attitude_error),
        multiply(attitude_ki_, attitude_integral_)),
      multiply(attitude_kd_, subtract(desired_omega, omega)));

    constexpr double pi = 3.14159265358979323846;
    const double alpha = 1.0 - std::exp(-2.0 * pi * dob_cutoff_hz_ / control_hz_);
    const Vec3 nominal_torque = body_torque;
    for (std::size_t i = 0; i < disturbance_estimate_.size(); ++i) {
      const double acceleration = (omega[i] - previous_omega_[i]) * control_hz_;
      const double raw_disturbance = inertia_[i] * acceleration - previous_torque_[i];
      disturbance_estimate_[i] += alpha * (raw_disturbance - disturbance_estimate_[i]);
      if (dob_enabled_) {
        body_torque[i] -= dob_gain_[i] * disturbance_estimate_[i];
      }
      previous_omega_[i] = omega[i];
      previous_torque_[i] = nominal_torque[i];
    }

    const Vec3 body_force = world_to_body(current, world_force);
    const auto allocation = palletrone_flight_controller::allocate_x(
      body_force, body_torque, geometry_);
    chr_msgs::msg::PalletroneCommand command;
    command.header.stamp = now();
    command.header.frame_id = "base";
    command.rotor_thrust = allocation.thrust;
    command.servo_angle = allocation.servo;
    command_publisher_->publish(command);

    chr_msgs::msg::FlightDiagnostics diagnostics;
    diagnostics.header = command.header;
    diagnostics.desired_wrench.force.x = body_force[0];
    diagnostics.desired_wrench.force.y = body_force[1];
    diagnostics.desired_wrench.force.z = body_force[2];
    diagnostics.desired_wrench.torque.x = body_torque[0];
    diagnostics.desired_wrench.torque.y = body_torque[1];
    diagnostics.desired_wrench.torque.z = body_torque[2];
    diagnostics.nominal_torque.x = nominal_torque[0];
    diagnostics.nominal_torque.y = nominal_torque[1];
    diagnostics.nominal_torque.z = nominal_torque[2];
    diagnostics.dob_torque.x = disturbance_estimate_[0];
    diagnostics.dob_torque.y = disturbance_estimate_[1];
    diagnostics.dob_torque.z = disturbance_estimate_[2];
    diagnostics.allocated_thrust = allocation.thrust;
    const palletrone_flight_controller::PwmCalibration pwm_calibration{
      pwm_quadratic_n_per_us2_, pwm_linear_n_per_us_, pwm_constant_n_,
      pwm_min_us_, pwm_max_us_, pwm_normalized_limit_};
    for (std::size_t i = 0; i < allocation.thrust.size(); ++i) {
      diagnostics.allocated_pwm_us[i] =
        palletrone_flight_controller::thrust_to_pwm_us(
        allocation.thrust[i], pwm_calibration);
    }
    diagnostics.allocated_servo_angle = allocation.servo;
    diagnostics.allocation_residual_norm = allocation.residual;
    diagnostics.saturated = allocation.saturated;
    diagnostics_publisher_->publish(diagnostics);
  }

  palletrone_flight_controller::RotorGeometry geometry_{};
  double control_hz_{250.0};
  double mass_kg_{kEstimatedMassKg};
  double gravity_{9.81};
  double dob_cutoff_hz_{8.0};
  double rotor_radius_m_{kEstimatedRotorRadiusM};
  double reaction_coefficient_{kEstimatedReactionTorqueCoefficient};
  double minimum_thrust_n_{0.5};
  double maximum_thrust_n_{38.52};
  double maximum_servo_angle_rad_{0.7};
  double pwm_quadratic_n_per_us2_{4.045973e-5};
  double pwm_linear_n_per_us_{-0.048579};
  double pwm_constant_n_{1.0186};
  double pwm_min_us_{1100.0};
  double pwm_max_us_{1900.0};
  double pwm_normalized_limit_{0.8};
  double reference_timeout_s_{0.5};
  bool dob_enabled_{false};
  Vec3 position_kp_{};
  Vec3 position_ki_{};
  Vec3 position_kd_{};
  Vec3 position_integral_limit_{};
  Vec3 position_integral_{};
  Vec3 attitude_kp_{};
  Vec3 attitude_ki_{};
  Vec3 attitude_kd_{};
  Vec3 attitude_integral_limit_{};
  Vec3 attitude_integral_{};
  Vec3 inertia_{};
  Vec3 dob_gain_{};
  Vec3 disturbance_estimate_{};
  Vec3 previous_omega_{};
  Vec3 previous_torque_{};
  rclcpp::Time last_reference_time_{0, 0, RCL_ROS_TIME};
  chr_msgs::msg::ChrState::SharedPtr state_;
  chr_msgs::msg::ChrReference::SharedPtr reference_;
  rclcpp::Subscription<chr_msgs::msg::ChrState>::SharedPtr state_subscriber_;
  rclcpp::Subscription<chr_msgs::msg::ChrReference>::SharedPtr reference_subscriber_;
  rclcpp::Publisher<chr_msgs::msg::PalletroneCommand>::SharedPtr command_publisher_;
  rclcpp::Publisher<chr_msgs::msg::FlightDiagnostics>::SharedPtr diagnostics_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PalletroneFlightController>());
  rclcpp::shutdown();
  return 0;
}
