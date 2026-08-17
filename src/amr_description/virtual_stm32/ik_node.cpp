#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/float32.hpp"

class InverseKinematicsNode : public rclcpp::Node {
public:
  InverseKinematicsNode() : Node("virtual_stm32_ik_node") {
    // 1. Khai báo khoảng cách giữa 2 bánh xe (Track width = 0.34m dựa theo file URDF của bạn)
    this->declare_parameter<double>("wheel_separation", 0.34);
    wheel_separation_ = this->get_parameter("wheel_separation").as_double();

    // 2. Lắng nghe lệnh /cmd_vel từ Nav2 (Local Planner) gửi xuống
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&InverseKinematicsNode::cmd_vel_callback, this, std::placeholders::_1));

    // 3. Khai báo 2 Topic phát lệnh xuống bộ PID của Động cơ (trên thực tế đây là PWM)
    left_target_pub_ = this->create_publisher<std_msgs::msg::Float32>("/stm32/left_target_vel", 10);
    right_target_pub_ = this->create_publisher<std_msgs::msg::Float32>("/stm32/right_target_vel", 10);

    RCLCPP_INFO(this->get_logger(), "[STM32 DOWNLINK] Đã bật Động học ngược! Chờ lệnh từ Nav2...");
  }

private:
  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    // Lấy vận tốc tiến (v) và vận tốc xoay (omega)
    double v = msg->linear.x;
    double omega = msg->angular.z;

    // --- CÔNG THỨC ĐỘNG HỌC NGƯỢC (INVERSE KINEMATICS) ---
    // V_L = v - (omega * L / 2)
    // V_R = v + (omega * L / 2)
    float v_left = static_cast<float>(v - (omega * wheel_separation_ / 2.0));
    float v_right = static_cast<float>(v + (omega * wheel_separation_ / 2.0));

    // Đóng gói và gửi xuống khối PID
    std_msgs::msg::Float32 left_msg, right_msg;
    left_msg.data = v_left;
    right_msg.data = v_right;

    left_target_pub_->publish(left_msg);
    right_target_pub_->publish(right_msg);
  }

  double wheel_separation_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr left_target_pub_, right_target_pub_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<InverseKinematicsNode>());
  rclcpp::shutdown();
  return 0;
}