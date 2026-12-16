#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "actuator_msgs/msg/actuators.hpp"
#include "mars_quadrotor_msgs/msg/position_command.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace super_gz_sim {

class Se3ControllerNode : public rclcpp::Node {
public:
  Se3ControllerNode() : Node("se3_controller_node") {
    mass_ = this->declare_parameter<double>("mass", 1.64);
    gravity_ = this->declare_parameter<double>("gravity", 9.8);
    arm_xy_ = this->declare_parameter<double>("arm_xy", 0.099);
    motor_constant_ = this->declare_parameter<double>("motor_constant", 8.54858e-6);
    moment_constant_ = this->declare_parameter<double>("moment_constant", 0.016);
    max_rot_velocity_ = this->declare_parameter<double>("max_rot_velocity", 1660.0);
    max_tilt_deg_ = this->declare_parameter<double>("max_tilt_deg", 45.0);
    hover_height_ = this->declare_parameter<double>("hover_height", 1.5);
    takeoff_speed_ = this->declare_parameter<double>("takeoff_speed", 0.8);
    control_rate_hz_ = this->declare_parameter<double>("control_rate_hz", 200.0);
    ki_z_ = this->declare_parameter<double>("ki_z", 0.5);
    rotor_drag_coeff_ = this->declare_parameter<double>("rotor_drag_coeff", 8.06428e-5);
    max_omega_ff_ = this->declare_parameter<double>("max_omega_ff", 6.0);

    auto inertia_vec = this->declare_parameter<std::vector<double>>(
        "inertia_diag", {0.0067, 0.0067, 0.0096});
    auto kp_vec = this->declare_parameter<std::vector<double>>("kp", {7.0, 7.0, 5.2});
    auto kv_vec = this->declare_parameter<std::vector<double>>("kv", {4.4, 4.4, 3.6});
    auto kr_vec = this->declare_parameter<std::vector<double>>("kr", {225.0, 225.0, 64.0});
    auto kw_vec = this->declare_parameter<std::vector<double>>("kw", {27.0, 27.0, 14.4});

    inertia_ = Eigen::Vector3d(inertia_vec[0], inertia_vec[1], inertia_vec[2]).asDiagonal();
    kp_ = Eigen::Vector3d(kp_vec[0], kp_vec[1], kp_vec[2]);
    kv_ = Eigen::Vector3d(kv_vec[0], kv_vec[1], kv_vec[2]);
    kr_ = Eigen::Vector3d(kr_vec[0], kr_vec[1], kr_vec[2]);
    kw_ = Eigen::Vector3d(kw_vec[0], kw_vec[1], kw_vec[2]);

    odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/model/super_uav/odometry");
    cmd_topic_ = this->declare_parameter<std::string>("cmd_topic", "/planning/pos_cmd");
    motor_topic_ =
        this->declare_parameter<std::string>("motor_topic", "/super_uav/command/motor_speed");

    const auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort().durability_volatile();
    const auto motor_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, sub_qos,
        std::bind(&Se3ControllerNode::odomCallback, this, std::placeholders::_1));

    pos_cmd_sub_ = this->create_subscription<mars_quadrotor_msgs::msg::PositionCommand>(
        cmd_topic_, sub_qos,
        std::bind(&Se3ControllerNode::posCmdCallback, this, std::placeholders::_1));

    motor_pub_ = this->create_publisher<actuator_msgs::msg::Actuators>(motor_topic_, motor_qos);

    const auto period = std::chrono::duration<double>(1.0 / std::max(control_rate_hz_, 20.0));
    control_timer_ = rclcpp::create_timer(
        this, this->get_clock(), std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&Se3ControllerNode::controlLoop, this));

    RCLCPP_INFO(this->get_logger(),
                "SE3 controller started (mass=%.2f kg, arm_xy=%.3f m, hover_z=%.2f m)",
                mass_, arm_xy_, hover_height_);
  }

private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    pos_w_ = Eigen::Vector3d(msg->pose.pose.position.x, msg->pose.pose.position.y,
                             msg->pose.pose.position.z);
    Eigen::Quaterniond q(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                         msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
    q.normalize();
    rot_wb_ = q.toRotationMatrix();

    // Gazebo OdometryPublisher reports linear & angular twist in body frame.
    const Eigen::Vector3d vel_b(msg->twist.twist.linear.x, msg->twist.twist.linear.y,
                                msg->twist.twist.linear.z);
    vel_w_ = rot_wb_ * vel_b;
    omega_b_ = Eigen::Vector3d(msg->twist.twist.angular.x, msg->twist.twist.angular.y,
                               msg->twist.twist.angular.z);

    if (!has_odom_) {
      has_odom_ = true;
      hold_pos_ = pos_w_;
      des_z_ramp_ = pos_w_.z();
      hold_yaw_ = extractYaw(rot_wb_);
      last_ctrl_time_ = this->get_clock()->now();
      RCLCPP_INFO(this->get_logger(), "First odometry received at (%.2f, %.2f, %.2f), taking off to %.2f m",
                  pos_w_.x(), pos_w_.y(), pos_w_.z(), hover_height_);
    }
  }

  void posCmdCallback(const mars_quadrotor_msgs::msg::PositionCommand::SharedPtr msg) {
    if (msg->trajectory_flag == mars_quadrotor_msgs::msg::PositionCommand::TRAJECTORY_STATUS_EMPTY) {
      return;
    }
    has_cmd_ = true;
    last_cmd_time_ = this->get_clock()->now();
    cmd_pos_ = Eigen::Vector3d(msg->position.x, msg->position.y, msg->position.z);
    cmd_vel_ = Eigen::Vector3d(msg->velocity.x, msg->velocity.y, msg->velocity.z);
    cmd_acc_ = Eigen::Vector3d(msg->acceleration.x, msg->acceleration.y, msg->acceleration.z);
    cmd_jerk_ = Eigen::Vector3d(msg->jerk.x, msg->jerk.y, msg->jerk.z);
    if (!cmd_jerk_.allFinite()) {
      cmd_jerk_.setZero();
    }
    cmd_yaw_ = msg->yaw;
    cmd_yaw_dot_ = msg->yaw_dot;
    hold_pos_ = cmd_pos_;
    hold_yaw_ = cmd_yaw_;
  }

  static double extractYaw(const Eigen::Matrix3d &rot) {
    return std::atan2(rot(1, 0), rot(0, 0));
  }

  void controlLoop() {
    if (!has_odom_) {
      return;
    }

    const rclcpp::Time now = this->get_clock()->now();
    double dt = (now - last_ctrl_time_).seconds();
    last_ctrl_time_ = now;
    if (dt <= 0.0 || dt > 0.1) {
      dt = 1.0 / control_rate_hz_;
    }

    Eigen::Vector3d des_pos;
    Eigen::Vector3d des_vel = Eigen::Vector3d::Zero();
    Eigen::Vector3d des_acc = Eigen::Vector3d::Zero();
    Eigen::Vector3d des_jerk = Eigen::Vector3d::Zero();
    double des_yaw = hold_yaw_;
    double des_yaw_dot = 0.0;

    if (has_cmd_) {
      const double cmd_age = (now - last_cmd_time_).seconds();
      if (cmd_age <= 0.25) {
        const double dt_p = std::clamp(cmd_age, 0.0, 0.02);
        des_pos = cmd_pos_ + cmd_vel_ * dt_p + 0.5 * cmd_acc_ * dt_p * dt_p;
        des_vel = cmd_vel_ + cmd_acc_ * dt_p;
        des_acc = cmd_acc_;
        des_jerk = cmd_jerk_;
        des_yaw = cmd_yaw_ + cmd_yaw_dot_ * dt_p;
        des_yaw_dot = cmd_yaw_dot_;
      } else {
        // SUPER finished trajectory and transitioned to WAIT_GOAL: hold final setpoint.
        des_pos = hold_pos_;
        des_yaw = hold_yaw_;
      }
    } else {
      const double dz = hover_height_ - des_z_ramp_;
      const double step = takeoff_speed_ * dt;
      if (std::abs(dz) <= step) {
        des_z_ramp_ = hover_height_;
      } else {
        des_z_ramp_ += std::copysign(step, dz);
      }
      des_pos = Eigen::Vector3d(hold_pos_.x(), hold_pos_.y(), des_z_ramp_);
      des_vel = Eigen::Vector3d(0.0, 0.0, (std::abs(dz) <= step) ? 0.0 : std::copysign(takeoff_speed_, dz));
    }

    const Eigen::Vector3d pos_err = des_pos - pos_w_;
    const Eigen::Vector3d vel_err = des_vel - vel_w_;

    z_integral_ = std::clamp(z_integral_ + pos_err.z() * dt, -1.5, 1.5);

    Eigen::Vector3d acc_des = des_acc + kp_.cwiseProduct(pos_err) + kv_.cwiseProduct(vel_err);
    acc_des.z() += ki_z_ * z_integral_ + gravity_;

    // Feedforward rotor-plane drag compensation matching Gazebo MulticopterMotorModel:
    // F_drag = -4 * omega_avg * c_drag * v_perp
    const Eigen::Vector3d b3_cur = rot_wb_.col(2);
    double drag_acc_gain = 0.0;
    if (rotor_drag_coeff_ > 0.0) {
      const Eigen::Vector3d vel_perp = vel_w_ - vel_w_.dot(b3_cur) * b3_cur;
      const double thrust_est = std::max(mass_ * acc_des.norm(), 0.1 * mass_ * gravity_);
      const double omega_rotor_est =
          std::min(std::sqrt(thrust_est / (4.0 * motor_constant_)), max_rot_velocity_);
      drag_acc_gain = (4.0 * omega_rotor_est * rotor_drag_coeff_) / mass_;
      acc_des += drag_acc_gain * vel_perp;
    }

    acc_des.z() = std::max(acc_des.z(), 0.5);

    // Clamp tilt angle to prevent inversion under aggressive transients.
    const double max_tilt_rad = max_tilt_deg_ * M_PI / 180.0;
    const double max_lat_acc = acc_des.z() * std::tan(max_tilt_rad);
    const double lat_norm = std::hypot(acc_des.x(), acc_des.y());
    bool tilt_clamped = false;
    if (lat_norm > max_lat_acc && lat_norm > 1e-6) {
      const double scale = max_lat_acc / lat_norm;
      acc_des.x() *= scale;
      acc_des.y() *= scale;
      tilt_clamped = true;
    }

    const double max_motor_force = motor_constant_ * max_rot_velocity_ * max_rot_velocity_;
    const double max_total_thrust = 0.90 * 4.0 * max_motor_force;
    const double thrust = std::clamp(mass_ * acc_des.dot(b3_cur), 0.25 * mass_ * gravity_, max_total_thrust);

    const Eigen::Vector3d b3_des = acc_des.normalized();
    const Eigen::Vector3d b1_c(std::cos(des_yaw), std::sin(des_yaw), 0.0);
    Eigen::Vector3d b2_des = b3_des.cross(b1_c);
    if (b2_des.norm() < 1e-6) {
      b2_des = Eigen::Vector3d(-std::sin(des_yaw), std::cos(des_yaw), 0.0);
    } else {
      b2_des.normalize();
    }
    const Eigen::Vector3d b1_des = b2_des.cross(b3_des);

    Eigen::Matrix3d rot_des;
    rot_des.col(0) = b1_des;
    rot_des.col(1) = b2_des;
    rot_des.col(2) = b3_des;

    const Eigen::Matrix3d e_r_mat = 0.5 * (rot_des.transpose() * rot_wb_ - rot_wb_.transpose() * rot_des);
    const Eigen::Vector3d e_r(e_r_mat(2, 1), e_r_mat(0, 2), e_r_mat(1, 0));

    // Differential-flatness angular-rate feedforward from reference jerk & yaw rate.
    const double a_norm = std::max(acc_des.norm(), 1.0);
    const Eigen::Vector3d j_eff = des_jerk + drag_acc_gain * des_acc;
    Eigen::Vector3d b3_des_dot = (j_eff - b3_des.dot(j_eff) * b3_des) / a_norm;
    if ((tilt_clamped || b3_cur.z() <= std::cos(max_tilt_rad - 0.05)) && b3_des_dot.z() < 0.0) {
      b3_des_dot.setZero();
    }
    const double wx_des = std::clamp(-b2_des.dot(b3_des_dot), -max_omega_ff_, max_omega_ff_);
    const double wy_des = std::clamp(b1_des.dot(b3_des_dot), -max_omega_ff_, max_omega_ff_);
    const Eigen::Vector3d b1_c_dot_unit(-std::sin(des_yaw), std::cos(des_yaw), 0.0);
    const double b1_dot_b1c = b1_des.dot(b1_c);
    double wz_des = des_yaw_dot * b3_des.z();
    if (std::abs(b1_dot_b1c) > 0.1) {
      wz_des = (des_yaw_dot * b2_des.dot(b1_c_dot_unit) + wx_des * b3_des.dot(b1_c)) / b1_dot_b1c;
    }
    wz_des = std::clamp(wz_des, -max_omega_ff_, max_omega_ff_);
    const Eigen::Vector3d omega_des_in_des(wx_des, wy_des, wz_des);
    const Eigen::Vector3d omega_des = rot_wb_.transpose() * rot_des * omega_des_in_des;
    const Eigen::Vector3d e_omega = omega_b_ - omega_des;

    const Eigen::Vector3d body_acc_ang = -kr_.cwiseProduct(e_r) - kw_.cwiseProduct(e_omega);
    const Eigen::Vector3d torque = inertia_ * body_acc_ang + omega_b_.cross(inertia_ * omega_b_);

    // X-frame mixer matching super_uav_base rotor coordinates & spin directions:
    // rotor_0: (+L,-L) CCW | rotor_1: (-L,+L) CCW | rotor_2: (+L,+L) CW | rotor_3: (-L,-L) CW
    const double t4 = 0.25 * thrust;
    const double tx = torque.x() / (4.0 * arm_xy_);
    const double ty = torque.y() / (4.0 * arm_xy_);
    const double tz = torque.z() / (4.0 * moment_constant_);

    const std::array<double, 4> forces = {
        t4 - tx - ty - tz,
        t4 + tx + ty - tz,
        t4 + tx - ty + tz,
        t4 - tx + ty + tz,
    };

    actuator_msgs::msg::Actuators motor_msg;
    motor_msg.header.stamp = now;
    motor_msg.velocity.resize(4);
    for (size_t i = 0; i < 4; ++i) {
      const double f_clamped = std::clamp(forces[i], 0.0, max_motor_force);
      motor_msg.velocity[i] = std::sqrt(f_clamped / motor_constant_);
    }
    motor_pub_->publish(motor_msg);
  }

  double mass_{1.64};
  double gravity_{9.8};
  double arm_xy_{0.099};
  double motor_constant_{8.54858e-6};
  double moment_constant_{0.016};
  double max_rot_velocity_{1660.0};
  double max_tilt_deg_{45.0};
  double hover_height_{1.5};
  double takeoff_speed_{0.8};
  double control_rate_hz_{200.0};
  double ki_z_{0.5};
  double rotor_drag_coeff_{8.06428e-5};
  double max_omega_ff_{6.0};

  Eigen::Matrix3d inertia_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d kp_{7.0, 7.0, 5.2};
  Eigen::Vector3d kv_{4.4, 4.4, 3.6};
  Eigen::Vector3d kr_{225.0, 225.0, 64.0};
  Eigen::Vector3d kw_{27.0, 27.0, 14.4};

  std::string odom_topic_;
  std::string cmd_topic_;
  std::string motor_topic_;

  bool has_odom_{false};
  bool has_cmd_{false};
  double des_z_ramp_{0.14};
  double z_integral_{0.0};

  Eigen::Vector3d pos_w_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d vel_w_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d omega_b_{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d rot_wb_{Eigen::Matrix3d::Identity()};

  Eigen::Vector3d hold_pos_{Eigen::Vector3d::Zero()};
  double hold_yaw_{0.0};

  Eigen::Vector3d cmd_pos_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d cmd_vel_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d cmd_acc_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d cmd_jerk_{Eigen::Vector3d::Zero()};
  double cmd_yaw_{0.0};
  double cmd_yaw_dot_{0.0};

  rclcpp::Time last_ctrl_time_;
  rclcpp::Time last_cmd_time_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<mars_quadrotor_msgs::msg::PositionCommand>::SharedPtr pos_cmd_sub_;
  rclcpp::Publisher<actuator_msgs::msg::Actuators>::SharedPtr motor_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace super_gz_sim

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<super_gz_sim::Se3ControllerNode>());
  rclcpp::shutdown();
  return 0;
}
