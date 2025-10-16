/*
 * dalu_odom.cpp
 *
 *  Created on: Jul 15, 2025
 *      Author: Wangcy
 */

#include <dalu_odom/dalu_odom.h>
using namespace dalu;

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<dalu::Odometry>();
  rclcpp::spin(node); 
  rclcpp::shutdown();
  return 0;
}
