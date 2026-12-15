#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_broadcaster.h"

namespace super_gz_sim {

class LidarToWorldNode : public rclcpp::Node {
public:
  LidarToWorldNode() : Node("lidar_to_world_node") {
    gz_odom_topic_ =
        this->declare_parameter<std::string>("gz_odom_topic", "/model/super_uav/odometry");
    gz_cloud_topic_ = this->declare_parameter<std::string>("gz_cloud_topic", "/lidar_3d/points");
    super_odom_topic_ =
        this->declare_parameter<std::string>("super_odom_topic", "/lidar_slam/odom");
    super_cloud_topic_ =
        this->declare_parameter<std::string>("super_cloud_topic", "/cloud_registered");
    world_frame_ = this->declare_parameter<std::string>("world_frame", "world");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
    lidar_frame_ = this->declare_parameter<std::string>("lidar_frame", "lidar_3d_link");
    broadcast_tf_ = this->declare_parameter<bool>("broadcast_tf", true);
    default_intensity_ = static_cast<float>(this->declare_parameter<double>("default_intensity", 100.0));

    auto offset_xyz = this->declare_parameter<std::vector<double>>(
        "lidar_offset_xyz", {0.0, 0.0, 0.080});
    lidar_t_bl_ = Eigen::Vector3d(offset_xyz[0], offset_xyz[1], offset_xyz[2]);

    if (broadcast_tf_) {
      tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
      static_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

      geometry_msgs::msg::TransformStamped static_tf;
      static_tf.header.stamp = this->get_clock()->now();
      static_tf.header.frame_id = base_frame_;
      static_tf.child_frame_id = lidar_frame_;
      static_tf.transform.translation.x = lidar_t_bl_.x();
      static_tf.transform.translation.y = lidar_t_bl_.y();
      static_tf.transform.translation.z = lidar_t_bl_.z();
      static_tf.transform.rotation.w = 1.0;
      static_tf_broadcaster_->sendTransform(static_tf);
    }

    const auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort().durability_volatile();
    const auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort().durability_volatile();

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        gz_odom_topic_, sub_qos,
        std::bind(&LidarToWorldNode::odomCallback, this, std::placeholders::_1));

    cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        gz_cloud_topic_, sub_qos,
        std::bind(&LidarToWorldNode::cloudCallback, this, std::placeholders::_1));

    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(super_odom_topic_, pub_qos);
    cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(super_cloud_topic_, pub_qos);

    RCLCPP_INFO(this->get_logger(),
                "LidarToWorldNode started: %s + %s -> %s + %s (offset z=%.3f m)",
                gz_odom_topic_.c_str(), gz_cloud_topic_.c_str(),
                super_odom_topic_.c_str(), super_cloud_topic_.c_str(), lidar_t_bl_.z());
  }

private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    pos_w_ = Eigen::Vector3d(msg->pose.pose.position.x, msg->pose.pose.position.y,
                             msg->pose.pose.position.z);
    Eigen::Quaterniond q(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                         msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
    q.normalize();
    rot_wb_ = q.toRotationMatrix();
    has_odom_ = true;

    nav_msgs::msg::Odometry out_odom = *msg;
    out_odom.header.frame_id = world_frame_;
    out_odom.child_frame_id = base_frame_;
    odom_pub_->publish(out_odom);

    if (tf_broadcaster_) {
      geometry_msgs::msg::TransformStamped tf_msg;
      tf_msg.header.stamp = msg->header.stamp;
      tf_msg.header.frame_id = world_frame_;
      tf_msg.child_frame_id = base_frame_;
      tf_msg.transform.translation.x = pos_w_.x();
      tf_msg.transform.translation.y = pos_w_.y();
      tf_msg.transform.translation.z = pos_w_.z();
      tf_msg.transform.rotation = msg->pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf_msg);
    }
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    if (!has_odom_) {
      return;
    }

    pcl::PointCloud<pcl::PointXYZ> raw_cloud;
    pcl::fromROSMsg(*msg, raw_cloud);

    pcl::PointCloud<pcl::PointXYZI> world_cloud;
    world_cloud.points.reserve(raw_cloud.points.size());

    for (const auto &pt : raw_cloud.points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
        continue;
      }
      const Eigen::Vector3d p_l(pt.x, pt.y, pt.z);
      const Eigen::Vector3d p_w = pos_w_ + rot_wb_ * (p_l + lidar_t_bl_);

      pcl::PointXYZI pt_w;
      pt_w.x = static_cast<float>(p_w.x());
      pt_w.y = static_cast<float>(p_w.y());
      pt_w.z = static_cast<float>(p_w.z());
      pt_w.intensity = default_intensity_;
      world_cloud.points.push_back(pt_w);
    }

    world_cloud.width = static_cast<uint32_t>(world_cloud.points.size());
    world_cloud.height = 1;
    world_cloud.is_dense = true;

    sensor_msgs::msg::PointCloud2 out_msg;
    pcl::toROSMsg(world_cloud, out_msg);
    out_msg.header.stamp = msg->header.stamp;
    out_msg.header.frame_id = world_frame_;
    cloud_pub_->publish(out_msg);
  }

  std::string gz_odom_topic_;
  std::string gz_cloud_topic_;
  std::string super_odom_topic_;
  std::string super_cloud_topic_;
  std::string world_frame_;
  std::string base_frame_;
  std::string lidar_frame_;
  bool broadcast_tf_{true};
  float default_intensity_{100.0f};

  Eigen::Vector3d lidar_t_bl_{0.0, 0.0, 0.080};
  Eigen::Vector3d pos_w_{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d rot_wb_{Eigen::Matrix3d::Identity()};
  bool has_odom_{false};

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
};

}  // namespace super_gz_sim

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<super_gz_sim::LidarToWorldNode>());
  rclcpp::shutdown();
  return 0;
}
