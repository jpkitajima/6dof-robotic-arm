#include <memory>

#include "rclcpp/rclcpp.hpp"

class ForwardKinematicsNode : public rclcpp::Node
{
public:
  ForwardKinematicsNode()
  : Node("forward_kinematics_node")
  {
  }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ForwardKinematicsNode>());
  rclcpp::shutdown();
  return 0;
}
