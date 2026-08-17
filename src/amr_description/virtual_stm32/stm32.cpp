#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32.hpp"

using namespace std::chrono_literals;

class VirtualSTM32Node : public rclcpp::Node {
public:
  VirtualSTM32Node() : Node("virtual_stm32_node") {
    this->declare_parameter<int>("cpr", 1320);
    this->declare_parameter<double>("wheel_radius", 0.05);
    
    // THAM SỐ ĐẢO CHIỀU BÁNH XE (Đổi từ false sang true nếu bánh nào bị quay ngược)
    this->declare_parameter<bool>("invert_left_wheel", true);
    this->declare_parameter<bool>("invert_right_wheel", true);

    cpr_ = this->get_parameter("cpr").as_int();
    wheel_radius_ = this->get_parameter("wheel_radius").as_double();
    invert_left_ = this->get_parameter("invert_left_wheel").as_bool();
    invert_right_ = this->get_parameter("invert_right_wheel").as_bool();

    latest_left_rad_ = 0.0;
    latest_right_rad_ = 0.0;
    latest_left_omega_ = 0.0;
    latest_right_omega_ = 0.0;
    has_received_data_ = false;

    joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      std::bind(&VirtualSTM32Node::joint_callback, this, std::placeholders::_1));

    left_ticks_pub_ = this->create_publisher<std_msgs::msg::Int32>("/wheel/left_ticks", 10);
    right_ticks_pub_ = this->create_publisher<std_msgs::msg::Int32>("/wheel/right_ticks", 10);
    left_vel_pub_ = this->create_publisher<std_msgs::msg::Float32>("/wheel/left_vel", 10);
    right_vel_pub_ = this->create_publisher<std_msgs::msg::Float32>("/wheel/right_vel", 10);

    timer_ = this->create_wall_timer(
      10ms, std::bind(&VirtualSTM32Node::timer_interrupt_100hz, this));

    RCLCPP_INFO(this->get_logger(), "[VIRTUAL STM32 C++] Đã khởi chạy với Bộ lọc điểm chết! CPR = %d", cpr_);
  }

private:
  void joint_callback(const sensor_msgs::msg::JointState::SharedPtr msg) {
    int left_idx = -1;
    int right_idx = -1;

    for (size_t i = 0; i < msg->name.size(); ++i) {
      if (msg->name[i] == "left_wheel_joint") left_idx = i;
      if (msg->name[i] == "right_wheel_joint") right_idx = i;
    }

    if (left_idx != -1 && right_idx != -1) {
      double l_omega = msg->velocity[left_idx];
      double r_omega = msg->velocity[right_idx];
      double l_pos = msg->position[left_idx];
      double r_pos = msg->position[right_idx];

      // 1. XỬ LÝ ĐẢO CHIỀU (Khắc phục lỗi bánh xe quay ngược)
      if (invert_left_) { l_omega = -l_omega; l_pos = -l_pos; }
      if (invert_right_) { r_omega = -r_omega; r_pos = -r_pos; }

      // 2. BỘ LỌC ĐIỂM CHẾT (DEADBAND) - CHỐNG TRÔI TỌA ĐỘ KHI ĐỨNG YÊN
      // Nếu vận tốc góc nhỏ hơn 0.001 rad/s (~0.05 độ/s), coi như xe đứng im 100%
      const double DEADBAND = 0.001;
      if (std::abs(l_omega) < DEADBAND) {
        l_omega = 0.0;
        // KHÔNG cập nhật latest_left_rad_ để khóa cứng số Ticks, ngăn sai số Gazebo cộng dồn!
      } else {
        latest_left_rad_ = l_pos;
      }

      if (std::abs(r_omega) < DEADBAND) {
        r_omega = 0.0;
      } else {
        latest_right_rad_ = r_pos;
      }

      latest_left_omega_ = l_omega;
      latest_right_omega_ = r_omega;
      has_received_data_ = true;
    }
  }

  void timer_interrupt_100hz() {
    if (!has_received_data_) return;

    int32_t left_ticks = static_cast<int32_t>(std::round((latest_left_rad_ / (2.0 * M_PI)) * cpr_));
    int32_t right_ticks = static_cast<int32_t>(std::round((latest_right_rad_ / (2.0 * M_PI)) * cpr_));

    float v_left = static_cast<float>(latest_left_omega_ * wheel_radius_);
    float v_right = static_cast<float>(latest_right_omega_ * wheel_radius_);

    std_msgs::msg::Int32 l_tick_msg, r_tick_msg;
    l_tick_msg.data = left_ticks;
    r_tick_msg.data = right_ticks;
    left_ticks_pub_->publish(l_tick_msg);
    right_ticks_pub_->publish(r_tick_msg);

    std_msgs::msg::Float32 l_vel_msg, r_vel_msg;
    l_vel_msg.data = v_left;
    r_vel_msg.data = v_right;
    left_vel_pub_->publish(l_vel_msg);
    right_vel_pub_->publish(r_vel_msg);
  }

  int cpr_;
  double wheel_radius_;
  bool invert_left_, invert_right_;
  bool has_received_data_;
  double latest_left_rad_, latest_right_rad_;
  double latest_left_omega_, latest_right_omega_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr left_ticks_pub_, right_ticks_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr left_vel_pub_, right_vel_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VirtualSTM32Node>());
  rclcpp::shutdown();
  return 0;
}