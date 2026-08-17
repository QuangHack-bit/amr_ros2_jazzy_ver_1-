#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"

using namespace std::chrono_literals;

class ForwardKinematicsNode : public rclcpp::Node {
public:
  ForwardKinematicsNode() : Node("fk_node"), x_(0.0), y_(0.0), theta_(0.0) {
    this->declare_parameter<int>("cpr", 1320);
    this->declare_parameter<double>("wheel_radius", 0.05);
    this->declare_parameter<double>("wheel_separation", 0.34);
    this->declare_parameter<bool>("publish_tf", false); 

    cpr_ = this->get_parameter("cpr").as_int();
    wheel_radius_ = this->get_parameter("wheel_radius").as_double();
    wheel_separation_ = this->get_parameter("wheel_separation").as_double();
    publish_tf_ = this->get_parameter("publish_tf").as_bool();

    last_left_ticks_ = 0; last_right_ticks_ = 0;
    current_left_ticks_ = 0; current_right_ticks_ = 0;
    initialized_ = false;

    
    left_sub_ = this->create_subscription<std_msgs::msg::Int32>(
      "/wheel/left_ticks", 10, [this](const std_msgs::msg::Int32::SharedPtr msg) { current_left_ticks_ = static_cast<int64_t>(msg->data); });
    right_sub_ = this->create_subscription<std_msgs::msg::Int32>(
      "/wheel/right_ticks", 10, [this](const std_msgs::msg::Int32::SharedPtr msg) { current_right_ticks_ = static_cast<int64_t>(msg->data); });

    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom/unfiltered", 10);
    
    // Ngăn chặn hoàn toàn việc ROS 2 đăng ký Node này vào danh sách Publisher của topic /tf
    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    last_time_ = this->now();
    timer_ = this->create_wall_timer(20ms, std::bind(&ForwardKinematicsNode::update_odom, this)); // 50Hz

    RCLCPP_INFO(this->get_logger(), "[FK NODE C++] Đã khởi chạy tối ưu! Publish TF = %s", publish_tf_ ? "TRUE" : "FALSE");
  }

private:
  void update_odom() {
    rclcpp::Time current_time = this->now();
    double dt = (current_time - last_time_).seconds();
    if (dt <= 0.0) return;

    if (!initialized_) {
      last_left_ticks_ = current_left_ticks_;
      last_right_ticks_ = current_right_ticks_;
      last_time_ = current_time;
      initialized_ = true;
      return;
    }

    // Dùng int64_t để tính bước nhảy, chống tràn số integer
    int64_t delta_ticks_l = -(current_left_ticks_ - last_left_ticks_);
    int64_t delta_ticks_r = -(current_right_ticks_ - last_right_ticks_);

    // BỘ LỌC BẢO VỆ (Safety Gate): Nếu ticks nhảy vượt quá 50% số xung 1 vòng trong 20ms -> Dữ liệu rác do trượt Gazebo, bỏ qua!
    if (std::abs(delta_ticks_l) > (cpr_ / 2) || std::abs(delta_ticks_r) > (cpr_ / 2)) {
      RCLCPP_WARN(this->get_logger(), "[FK NODE] Phát hiện xung encoder bất thường (trượt bánh Gazebo), bỏ qua khung hình!");
      last_left_ticks_ = current_left_ticks_;
      last_right_ticks_ = current_right_ticks_;
      last_time_ = current_time;
      return;
    }

    double delta_s_l = (static_cast<double>(delta_ticks_l) / static_cast<double>(cpr_)) * (2.0 * M_PI * wheel_radius_);
    double delta_s_r = (static_cast<double>(delta_ticks_r) / static_cast<double>(cpr_)) * (2.0 * M_PI * wheel_radius_);

    double delta_s = (delta_s_r + delta_s_l) / 2.0;
    double delta_theta = (delta_s_r - delta_s_l) / wheel_separation_;

    // Tích phân Runge-Kutta bậc 2
    x_ += delta_s * cos(theta_ + (delta_theta / 2.0));
    y_ += delta_s * sin(theta_ + (delta_theta / 2.0));
    theta_ += delta_theta;
    theta_ = atan2(sin(theta_), cos(theta_)); // Chuẩn hóa về [-pi, pi]

    double v_linear = delta_s / dt;
    double v_angular = delta_theta / dt;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, theta_);

    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header.stamp = current_time;
    odom_msg.header.frame_id = "odom";
    odom_msg.child_frame_id = "base_footprint";

    odom_msg.pose.pose.position.x = x_; 
    odom_msg.pose.pose.position.y = y_; 
    odom_msg.pose.pose.position.z = 0.0;
    odom_msg.pose.pose.orientation.x = q.x(); 
    odom_msg.pose.pose.orientation.y = q.y(); 
    odom_msg.pose.pose.orientation.z = q.z(); 
    odom_msg.pose.pose.orientation.w = q.w();
    
    odom_msg.twist.twist.linear.x = v_linear; 
    odom_msg.twist.twist.angular.z = v_angular;

    // Tăng nhẹ covariance góc Yaw của Odom để nhường tuyệt đối độ tin cậy cho IMU
    odom_msg.pose.covariance[0]  = 1e-3; // X
    odom_msg.pose.covariance[7]  = 1e-3; // Y
    odom_msg.pose.covariance[35] = 1e-1; // Yaw 

    odom_msg.twist.covariance[0]  = 1e-3; // Vx
    odom_msg.twist.covariance[35] = 1e-1; // Vyaw
    
    odom_pub_->publish(odom_msg);


    if (publish_tf_ && tf_broadcaster_) {
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp = current_time;
      t.header.frame_id = "odom"; 
      t.child_frame_id = "base_footprint";
      t.transform.translation.x = x_; 
      t.transform.translation.y = y_; 
      t.transform.translation.z = 0.0;
      t.transform.rotation = odom_msg.pose.pose.orientation;
      tf_broadcaster_->sendTransform(t);
    }

    last_left_ticks_ = current_left_ticks_;
    last_right_ticks_ = current_right_ticks_;
    last_time_ = current_time;
  }

  int cpr_;
  double wheel_radius_, wheel_separation_;
  bool publish_tf_, initialized_;
  double x_, y_, theta_;
  int64_t last_left_ticks_, last_right_ticks_;
  int64_t current_left_ticks_, current_right_ticks_;
  rclcpp::Time last_time_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr left_sub_, right_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ForwardKinematicsNode>());
  rclcpp::shutdown();
  return 0;
}