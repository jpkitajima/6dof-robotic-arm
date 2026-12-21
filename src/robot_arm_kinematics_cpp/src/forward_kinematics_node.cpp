#include <array>
#include <cmath>
#include <functional>
#include <memory>

#include "robot_arm_kinematics_cpp/kinematics_constants.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

class ForwardKinematicsNode : public rclcpp::Node
{
public:
  ForwardKinematicsNode()
  : Node("forward_kinematics_node")
  {
    publisher_ = create_publisher<std_msgs::msg::Float32MultiArray>(
      "cartesian_xyz_read", 1000);
    subscription_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      "st3215_angle_read",
      1000,
      std::bind(&ForwardKinematicsNode::angles_callback, this, std::placeholders::_1));
  }

private:
  // st3215_angle_read sends degrees; cache the first three joint angles in radians.
  void angles_callback(const std_msgs::msg::Float32MultiArray::ConstSharedPtr msg)
  {
    if (msg->data.size() < 3) {
      RCLCPP_ERROR(get_logger(), "Expected at least 3 joint angles.");
      return;
    }

    const double theta1 =
      -msg->data[0] * robot_arm_kinematics_cpp::DEGREES_TO_RADIANS;
    const double theta2 =
      -msg->data[1] * robot_arm_kinematics_cpp::DEGREES_TO_RADIANS;
    const double theta3 =
      msg->data[2] * robot_arm_kinematics_cpp::DEGREES_TO_RADIANS;

    const auto xyz = calculate_fk(theta1, theta2, theta3);
    std_msgs::msg::Float32MultiArray position_msg;
    position_msg.data = {
      static_cast<float>(xyz[0]),
      static_cast<float>(xyz[1]),
      static_cast<float>(xyz[2])};
    publisher_->publish(position_msg);
  }

  // Angles are in radians; the result is ordered as {x, y, z}.
  std::array<double, 3> calculate_fk(double theta1, double theta2, double theta3)
  {
    const double x =
      std::cos(theta1) * std::cos(theta2) * std::cos(theta3) *
      robot_arm_kinematics_cpp::L3 +
      robot_arm_kinematics_cpp::L2 * std::cos(theta1) * std::cos(theta2) -
      robot_arm_kinematics_cpp::L3 * std::cos(theta1) * std::sin(theta2) *
      std::sin(theta3);
    const double y =
      std::sin(theta1) * std::cos(theta2) * std::cos(theta3) *
      robot_arm_kinematics_cpp::L3 +
      robot_arm_kinematics_cpp::L2 * std::sin(theta1) * std::cos(theta2) -
      robot_arm_kinematics_cpp::L3 * std::sin(theta1) * std::sin(theta2) *
      std::sin(theta3);
    const double z =
      std::sin(theta2) * std::cos(theta3) * robot_arm_kinematics_cpp::L3 +
      robot_arm_kinematics_cpp::L2 * std::sin(theta2) +
      robot_arm_kinematics_cpp::L3 * std::cos(theta2) * std::sin(theta3) +
      robot_arm_kinematics_cpp::L1;

    return {x, y, z};
  }

  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr publisher_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ForwardKinematicsNode>());
  rclcpp::shutdown();
  return 0;
}
