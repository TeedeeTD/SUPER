#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "actuator_msgs/msg/actuators.hpp"
#include "mars_quadrotor_msgs/msg/polynomial_trajectory.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ommpc_core/controller_core.hpp"
#include "rclcpp/rclcpp.hpp"

namespace super_gz_sim {

namespace {

bool allFinite(const std::vector<double> &values, std::size_t count) {
  if (values.size() < count) {
    return false;
  }
  for (std::size_t i = 0; i < count; ++i) {
    if (!std::isfinite(values[i])) {
      return false;
    }
  }
  return true;
}

}  // namespace

class OmmpcControllerNode : public rclcpp::Node {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  OmmpcControllerNode() : Node("ommpc_controller_node") {
    mass_ = this->declare_parameter<double>("mass", 1.64);
    gravity_ = this->declare_parameter<double>("gravity", 9.8);
    arm_xy_ = this->declare_parameter<double>("arm_xy", 0.099);
    motor_constant_ = this->declare_parameter<double>("motor_constant", 8.54858e-6);
    moment_constant_ = this->declare_parameter<double>("moment_constant", 0.016);
    max_rot_velocity_ = this->declare_parameter<double>("max_rot_velocity", 1660.0);
    max_tilt_deg_ = this->declare_parameter<double>("max_tilt_deg", 72.0);
    hover_height_ = this->declare_parameter<double>("hover_height", 1.5);
    takeoff_speed_ = this->declare_parameter<double>("takeoff_speed", 0.8);
    control_rate_hz_ = this->declare_parameter<double>("control_rate_hz", 200.0);
    mpc_rate_hz_ = this->declare_parameter<double>("mpc_rate_hz", 100.0);

    auto inertia_vec = this->declare_parameter<std::vector<double>>(
        "inertia_diag", {0.0067, 0.0067, 0.0096});
    auto k_omega_vec = this->declare_parameter<std::vector<double>>(
        "k_omega", {28.0, 28.0, 16.0});
    inertia_ = Eigen::Vector3d(inertia_vec[0], inertia_vec[1], inertia_vec[2]).asDiagonal();
    k_omega_ = Eigen::Vector3d(k_omega_vec[0], k_omega_vec[1], k_omega_vec[2]);

    ommpc_core::ParameterSet param;
    param.controller.gravity = gravity_;
    param.controller.max_ref_tilt_deg = this->declare_parameter<double>("max_ref_tilt_deg", 62.0);
    param.controller.world_frame = ommpc_core::WorldFrame::kEnu;
    param.controller.velocity_frame = ommpc_core::VelocityFrame::kWorld;
    param.controller.use_fix_yaw = this->declare_parameter<bool>("use_fix_yaw", false);
    param.controller.use_trajectory_ending_pos =
        this->declare_parameter<bool>("use_trajectory_ending_pos", true);
    param.controller.takeoff_height = hover_height_;
    param.controller.takeoff_land_speed = takeoff_speed_;
    param.controller.thrust_normalization.enable_estimation = false;
    param.controller.thrust_normalization.hover_percentage =
        this->declare_parameter<double>("hover_percentage", 0.171);
    param.controller.yaw_reference.max_rate =
        this->declare_parameter<double>("yaw_max_rate", 3.0);
    param.controller.yaw_reference.max_acceleration =
        this->declare_parameter<double>("yaw_max_acceleration", 6.0);

    param.drag_compensation.enable =
        this->declare_parameter<bool>("drag_compensation.enable", true);
    param.drag_compensation.mass = mass_;
    param.drag_compensation.horizontal_coefficient =
        this->declare_parameter<double>("drag_compensation.horizontal_coefficient", 0.22);
    param.drag_compensation.vertical_coefficient =
        this->declare_parameter<double>("drag_compensation.vertical_coefficient", 0.0);
    param.drag_compensation.speed_coefficient =
        this->declare_parameter<double>("drag_compensation.speed_coefficient", 0.025);

    param.mpc.horizon_steps = ommpc_core::kDefaultHorizonSteps;
    param.mpc.step_T = this->declare_parameter<double>("mpc.step_T", 0.01);
    param.mpc.Q_pos_xy = this->declare_parameter<double>("mpc.Q_pos_xy", 3200.0);
    param.mpc.Q_pos_z = this->declare_parameter<double>("mpc.Q_pos_z", 1400.0);
    param.mpc.Q_velocity = this->declare_parameter<double>("mpc.Q_velocity", 40.0);
    param.mpc.Q_attitude_rp = this->declare_parameter<double>("mpc.Q_attitude_rp", 120.0);
    param.mpc.Q_attitude_yaw = this->declare_parameter<double>("mpc.Q_attitude_yaw", 40.0);
    param.mpc.R_thrust = this->declare_parameter<double>("mpc.R_thrust", 0.5);
    param.mpc.R_pitchroll = this->declare_parameter<double>("mpc.R_pitchroll", 3.5);
    param.mpc.R_yaw = this->declare_parameter<double>("mpc.R_yaw", 1.5);
    param.mpc.state_cost_exponential =
        this->declare_parameter<double>("mpc.state_cost_exponential", 0.8);
    param.mpc.input_cost_exponential =
        this->declare_parameter<double>("mpc.input_cost_exponential", 0.5);
    param.mpc.max_bodyrate_xy = this->declare_parameter<double>("mpc.max_bodyrate_xy", 6.0);
    param.mpc.max_bodyrate_z = this->declare_parameter<double>("mpc.max_bodyrate_z", 4.0);
    param.mpc.min_thrust = this->declare_parameter<double>("mpc.min_thrust", 2.5);
    param.mpc.max_thrust = this->declare_parameter<double>("mpc.max_thrust", 42.0);
    max_bodyrate_xy_ = param.mpc.max_bodyrate_xy;
    max_bodyrate_z_ = param.mpc.max_bodyrate_z;

    core_.init(param);

    odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/model/super_uav/odometry");
    poly_traj_topic_ =
        this->declare_parameter<std::string>("poly_traj_topic", "/planning_cmd/poly_traj");
    motor_topic_ =
        this->declare_parameter<std::string>("motor_topic", "/super_uav/command/motor_speed");

    const auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort().durability_volatile();
    const auto motor_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, sub_qos,
        std::bind(&OmmpcControllerNode::odomCallback, this, std::placeholders::_1));

    poly_traj_sub_ = this->create_subscription<mars_quadrotor_msgs::msg::PolynomialTrajectory>(
        poly_traj_topic_, sub_qos,
        std::bind(&OmmpcControllerNode::polyTrajCallback, this, std::placeholders::_1));

    motor_pub_ = this->create_publisher<actuator_msgs::msg::Actuators>(motor_topic_, motor_qos);

    const auto period = std::chrono::duration<double>(1.0 / std::max(control_rate_hz_, 20.0));
    control_timer_ = rclcpp::create_timer(
        this, this->get_clock(), std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this]() {
          if (has_odom_ && (this->get_clock()->now() - last_odom_time_).seconds() > 0.025) {
            controlLoop();
          }
        });

    RCLCPP_INFO(this->get_logger(),
                "OMMPC controller started (mass=%.2f kg, mpc_rate=%.0f Hz, ctrl_rate=%.0f Hz, max_tilt=%.1f deg)",
                mass_, mpc_rate_hz_, control_rate_hz_, max_tilt_deg_);
  }

private:
  using PolynomialTrajectoryMsg = mars_quadrotor_msgs::msg::PolynomialTrajectory;

  static double extractYaw(const Eigen::Matrix3d &rot) {
    return std::atan2(rot(1, 0), rot(0, 0));
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    pos_w_ = Eigen::Vector3d(msg->pose.pose.position.x, msg->pose.pose.position.y,
                             msg->pose.pose.position.z);
    Eigen::Quaterniond q(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                         msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
    q.normalize();
    q_wb_ = q;
    rot_wb_ = q.toRotationMatrix();

    // Gazebo OdometryPublisher reports linear & angular twist in body frame.
    const Eigen::Vector3d vel_b(msg->twist.twist.linear.x, msg->twist.twist.linear.y,
                                msg->twist.twist.linear.z);
    vel_w_ = rot_wb_ * vel_b;
    omega_b_ = Eigen::Vector3d(msg->twist.twist.angular.x, msg->twist.twist.angular.y,
                               msg->twist.twist.angular.z);

    const rclcpp::Time now = this->get_clock()->now();
    last_odom_time_ = now;
    if (!has_odom_) {
      has_odom_ = true;
      hold_pos_ = pos_w_;
      des_z_ramp_ = pos_w_.z();
      hold_yaw_ = extractYaw(rot_wb_);
      last_ctrl_time_ = now;
      last_mpc_time_ = now;
      last_hb_time_ = now;
      RCLCPP_INFO(this->get_logger(),
                  "First odometry received at (%.2f, %.2f, %.2f), taking off to %.2f m",
                  pos_w_.x(), pos_w_.y(), pos_w_.z(), hover_height_);
    }
    controlLoop();
  }

  void polyTrajCallback(const PolynomialTrajectoryMsg::SharedPtr msg) {
    const rclcpp::Time now = this->get_clock()->now();

    if ((msg->type & PolynomialTrajectoryMsg::EMER_STOP) != 0U) {
      traj_active_ = false;
      if (has_odom_) {
        hold_pos_ = pos_w_;
        hold_yaw_ = extractYaw(rot_wb_);
      }
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "Received EMER_STOP on %s; holding pose.", poly_traj_topic_.c_str());
      return;
    }

    if ((msg->type & PolynomialTrajectoryMsg::POSITION_TRAJ) != 0U && msg->piece_num_pos > 0U) {
      const std::size_t n_pieces = msg->piece_num_pos;
      const std::size_t col_size = static_cast<std::size_t>(msg->order_pos) + 1U;
      const std::size_t coef_count = n_pieces * col_size;
      if (col_size < 1U || msg->time_pos.size() != n_pieces ||
          !allFinite(msg->time_pos, n_pieces) ||
          !allFinite(msg->coef_pos_x, coef_count) ||
          !allFinite(msg->coef_pos_y, coef_count) ||
          !allFinite(msg->coef_pos_z, coef_count)) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "Rejected invalid POSITION_TRAJ message.");
        return;
      }

      std::vector<double> durs;
      std::vector<Piece::CoefficientMat> c_mats;
      durs.reserve(n_pieces);
      c_mats.reserve(n_pieces);
      for (std::size_t i = 0; i < n_pieces; ++i) {
        if (msg->time_pos[i] < 0.0) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                               "Rejected POSITION_TRAJ with negative piece duration.");
          return;
        }
        if (msg->time_pos[i] <= 1.0e-6) {
          continue;
        }
        durs.push_back(msg->time_pos[i]);
        Eigen::MatrixXd mat(3, col_size);
        const std::size_t offset = i * col_size;
        for (std::size_t j = 0; j < col_size; ++j) {
          mat(0, static_cast<Eigen::Index>(j)) = msg->coef_pos_x[offset + j];
          mat(1, static_cast<Eigen::Index>(j)) = msg->coef_pos_y[offset + j];
          mat(2, static_cast<Eigen::Index>(j)) = msg->coef_pos_z[offset + j];
        }
        c_mats.push_back(std::move(mat));
      }
      if (durs.empty()) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "Rejected POSITION_TRAJ with non-positive total duration.");
        return;
      }

      Trajectory new_pos_traj(durs, c_mats);
      Trajectory new_yaw_traj;
      if ((msg->type & PolynomialTrajectoryMsg::YAW_TRAJ) != 0U && msg->piece_num_yaw > 0U) {
        const std::size_t n_yaw = msg->piece_num_yaw;
        const std::size_t yaw_cols = static_cast<std::size_t>(msg->order_yaw) + 1U;
        const std::size_t yaw_coefs = n_yaw * yaw_cols;
        if (yaw_cols >= 1U && msg->time_yaw.size() == n_yaw &&
            allFinite(msg->time_yaw, n_yaw) && allFinite(msg->coef_yaw, yaw_coefs)) {
          bool yaw_valid = true;
          std::vector<double> yaw_durs;
          std::vector<Piece::CoefficientMat> yaw_mats;
          yaw_durs.reserve(n_yaw);
          yaw_mats.reserve(n_yaw);
          for (std::size_t i = 0; i < n_yaw; ++i) {
            if (msg->time_yaw[i] < 0.0) {
              yaw_valid = false;
              break;
            }
            if (msg->time_yaw[i] <= 1.0e-6) {
              continue;
            }
            yaw_durs.push_back(msg->time_yaw[i]);
            Eigen::MatrixXd mat(1, yaw_cols);
            const std::size_t offset = i * yaw_cols;
            for (std::size_t j = 0; j < yaw_cols; ++j) {
              mat(0, static_cast<Eigen::Index>(j)) = msg->coef_yaw[offset + j];
            }
            yaw_mats.push_back(std::move(mat));
          }
          if (yaw_valid && !yaw_durs.empty()) {
            new_yaw_traj = Trajectory(yaw_durs, yaw_mats);
          }
        }
      }

      pos_traj_ = std::move(new_pos_traj);
      yaw_traj_ = std::move(new_yaw_traj);
      start_wt_pos_ = msg->start_wt_pos;
      start_wt_yaw_ = msg->start_wt_yaw;
      has_poly_traj_ = true;
      traj_active_ = true;
      last_hb_time_ = now;

      const double total_dur = pos_traj_.getTotalDuration();
      hold_pos_ = pos_traj_.getPos(total_dur);
      if (yaw_traj_.getPieceNum() > 0) {
        hold_yaw_ = yaw_traj_.getPos(yaw_traj_.getTotalDuration())(0);
      }
      return;
    }

    if ((msg->type & PolynomialTrajectoryMsg::HEART_BEAT) != 0U) {
      last_hb_time_ = now;
    }
  }

  void computeUprightFallback(double &thrust_acc, Eigen::Vector3d &omega_cmd) const {
    const double cur_yaw = extractYaw(rot_wb_);
    const Eigen::Matrix3d rot_level =
        Eigen::AngleAxisd(cur_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Matrix3d e_r_mat =
        0.5 * (rot_level.transpose() * rot_wb_ - rot_wb_.transpose() * rot_level);
    const Eigen::Vector3d e_r(e_r_mat(2, 1), e_r_mat(0, 2), e_r_mat(1, 0));
    thrust_acc = gravity_;
    omega_cmd = -3.0 * e_r;
    omega_cmd(0) = std::clamp(omega_cmd(0), -max_bodyrate_xy_, max_bodyrate_xy_);
    omega_cmd(1) = std::clamp(omega_cmd(1), -max_bodyrate_xy_, max_bodyrate_xy_);
    omega_cmd(2) = std::clamp(omega_cmd(2), -max_bodyrate_z_, max_bodyrate_z_);
  }

  void controlLoop() {
    if (!has_odom_) {
      return;
    }

    const rclcpp::Time now = this->get_clock()->now();
    double dt = (now - last_ctrl_time_).seconds();
    last_ctrl_time_ = now;
    if (dt <= 0.0 || dt > 0.1) {
      dt = 1.0 / std::max(control_rate_hz_, 20.0);
    }

    if (!traj_active_ && !has_poly_traj_) {
      const double dz = hover_height_ - des_z_ramp_;
      const double step = takeoff_speed_ * dt;
      if (std::abs(dz) <= step) {
        des_z_ramp_ = hover_height_;
      } else {
        des_z_ramp_ += std::copysign(step, dz);
      }
    }

    if ((now - last_mpc_time_).seconds() < -0.1) {
      last_mpc_time_ = now;
    }
    const double mpc_period = 1.0 / std::max(mpc_rate_hz_, 10.0);
    if (!has_mpc_cmd_ || (now - last_mpc_time_).seconds() >= 0.6 * mpc_period) {
      last_mpc_time_ = now;
      const double now_s = now.seconds();

      ommpc_core::ControllerState state;
      state.p = pos_w_;
      state.v = vel_w_;
      state.q = q_wb_;
      state.w = omega_b_;
      state.timestamp_s = now_s;

      bool ref_ok = false;
      if (traj_active_ && pos_traj_.getPieceNum() > 0) {
        const double t_pos = now_s - start_wt_pos_;
        const double t_yaw = now_s - start_wt_yaw_;
        const double total_dur = pos_traj_.getTotalDuration();
        if (((now - last_hb_time_).seconds() > 0.35 && t_pos > total_dur) ||
            t_pos > total_dur + 0.25) {
          traj_active_ = false;
          ref_ok = core_.setHoverReference(
              Eigen::Vector4d(hold_pos_.x(), hold_pos_.y(), hold_pos_.z(), hold_yaw_));
        } else {
          ref_ok = core_.setTrajectoryReference(
              pos_traj_, t_pos, hold_yaw_, yaw_traj_, state, t_yaw);
        }
      } else if (!has_poly_traj_) {
        ref_ok = core_.setHoverReference(
            Eigen::Vector4d(hold_pos_.x(), hold_pos_.y(), des_z_ramp_, hold_yaw_));
      } else {
        ref_ok = core_.setHoverReference(
            Eigen::Vector4d(hold_pos_.x(), hold_pos_.y(), hold_pos_.z(), hold_yaw_));
      }

      ommpc_core::ControlCommand mpc_cmd;
      if (ref_ok && core_.execMPC(state, now_s, mpc_cmd) &&
          std::isfinite(mpc_cmd.collective_acceleration) && mpc_cmd.bodyrates.allFinite()) {
        cmd_a_t_ = mpc_cmd.collective_acceleration;
        cmd_omega_ = mpc_cmd.bodyrates;
        has_mpc_cmd_ = true;
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "OMMPC active (solve_avg=%.3f ms, a_T=%.2f m/s^2)",
                             core_.getTimingMs(), cmd_a_t_);
      } else {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "OMMPC solve fallback (%s)", core_.getLastError().c_str());
        computeUprightFallback(cmd_a_t_, cmd_omega_);
      }
    }

    Eigen::Vector3d omega_cmd = cmd_omega_;
    const Eigen::Vector3d b3_cur = rot_wb_.col(2);
    const double max_tilt_rad = max_tilt_deg_ * M_PI / 180.0;
    if (b3_cur.z() < std::cos(max_tilt_rad)) {
      const double cur_yaw = extractYaw(rot_wb_);
      const Eigen::Matrix3d rot_level =
          Eigen::AngleAxisd(cur_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      const Eigen::Matrix3d e_r_mat =
          0.5 * (rot_level.transpose() * rot_wb_ - rot_wb_.transpose() * rot_level);
      const Eigen::Vector3d e_r(e_r_mat(2, 1), e_r_mat(0, 2), e_r_mat(1, 0));
      if (omega_cmd.head<2>().dot(e_r.head<2>()) > 0.0 ||
          omega_b_.head<2>().dot(e_r.head<2>()) > 0.0) {
        omega_cmd.head<2>() = -5.0 * e_r.head<2>();
        omega_cmd(0) = std::clamp(omega_cmd(0), -max_bodyrate_xy_, max_bodyrate_xy_);
        omega_cmd(1) = std::clamp(omega_cmd(1), -max_bodyrate_xy_, max_bodyrate_xy_);
      }
    }

    const double max_motor_force = motor_constant_ * max_rot_velocity_ * max_rot_velocity_;
    const double max_total_thrust = 0.90 * 4.0 * max_motor_force;
    const double thrust =
        std::clamp(mass_ * cmd_a_t_, 0.20 * mass_ * gravity_, max_total_thrust);

    const Eigen::Vector3d body_acc_ang = k_omega_.cwiseProduct(omega_cmd - omega_b_);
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
    for (std::size_t i = 0; i < 4; ++i) {
      const double f_clamped = std::clamp(forces[i], 0.0, max_motor_force);
      motor_msg.velocity[i] = std::sqrt(f_clamped / motor_constant_);
    }
    motor_pub_->publish(motor_msg);
  }

  ommpc_core::OMMPCControllerCore core_;

  double mass_{1.64};
  double gravity_{9.8};
  double arm_xy_{0.099};
  double motor_constant_{8.54858e-6};
  double moment_constant_{0.016};
  double max_rot_velocity_{1660.0};
  double max_tilt_deg_{72.0};
  double hover_height_{1.5};
  double takeoff_speed_{0.8};
  double control_rate_hz_{200.0};
  double mpc_rate_hz_{100.0};
  double max_bodyrate_xy_{6.0};
  double max_bodyrate_z_{4.0};

  Eigen::Matrix3d inertia_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d k_omega_{28.0, 28.0, 16.0};

  std::string odom_topic_;
  std::string poly_traj_topic_;
  std::string motor_topic_;

  bool has_odom_{false};
  bool has_poly_traj_{false};
  bool traj_active_{false};
  bool has_mpc_cmd_{false};

  double des_z_ramp_{0.14};
  double start_wt_pos_{0.0};
  double start_wt_yaw_{0.0};

  Eigen::Vector3d pos_w_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d vel_w_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d omega_b_{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond q_wb_{Eigen::Quaterniond::Identity()};
  Eigen::Matrix3d rot_wb_{Eigen::Matrix3d::Identity()};

  Eigen::Vector3d hold_pos_{Eigen::Vector3d::Zero()};
  double hold_yaw_{0.0};

  Trajectory pos_traj_;
  Trajectory yaw_traj_;

  double cmd_a_t_{9.8};
  Eigen::Vector3d cmd_omega_{Eigen::Vector3d::Zero()};

  rclcpp::Time last_ctrl_time_;
  rclcpp::Time last_mpc_time_;
  rclcpp::Time last_hb_time_;
  rclcpp::Time last_odom_time_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<PolynomialTrajectoryMsg>::SharedPtr poly_traj_sub_;
  rclcpp::Publisher<actuator_msgs::msg::Actuators>::SharedPtr motor_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace super_gz_sim

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<super_gz_sim::OmmpcControllerNode>());
  rclcpp::shutdown();
  return 0;
}
