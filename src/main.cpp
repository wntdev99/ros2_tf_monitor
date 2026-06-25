// Copyright 2026
// tf_monitor - Phase 1 진입점

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "tf_monitor/tf_monitor_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tf_monitor::TfMonitorNode>());
  rclcpp::shutdown();
  return 0;
}
