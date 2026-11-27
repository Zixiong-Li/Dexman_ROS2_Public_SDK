#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "diana_bringup/diana_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<diana_bringup::DianaNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 8);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
