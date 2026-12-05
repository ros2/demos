// Copyright 2015 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "rclcpp/node.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/utilities.hpp"

#include "pendulum_msgs/msg/joint_command.hpp"

using namespace std::chrono_literals;

// Non real-time safe node for publishing a user-specified pendulum setpoint exactly once

// Publish the setpoint once. Returns true if it was received by pendulum_demo.
static bool send_setpoint(double command)
{
  auto teleop_node = rclcpp::Node::make_shared("pendulum_teleop");

  auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).transient_local().reliable();

  auto pub =
    teleop_node->create_publisher<pendulum_msgs::msg::JointCommand>("pendulum_setpoint", qos);

  // Wait for the setpoint subscription of pendulum_demo to be discovered before publishing:
  // the message is only kept for as long as this node exists.
  const auto deadline = std::chrono::steady_clock::now() + 10s;
  while (pub->get_subscription_count() == 0) {
    if (!rclcpp::ok() || std::chrono::steady_clock::now() >= deadline) {
      fprintf(stderr, "No subscription found on pendulum_setpoint, is pendulum_demo running?\n");
      return false;
    }
    rclcpp::sleep_for(10ms);
  }

  pendulum_msgs::msg::JointCommand msg;
  msg.position = command;
  pub->publish(msg);

  // Do not exit before the subscription has received the message.
  if (!pub->wait_for_all_acked(10s)) {
    fprintf(stderr, "The setpoint was not acknowledged by the subscription.\n");
    return false;
  }
  printf("Teleop message published.\n");
  return true;
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  double command = M_PI / 2;
  if (argc < 2) {
    fprintf(
      stderr,
      "Command argument not specified. Setting command to 90 degrees (PI/2 radians).\n");
  } else {
    command = atof(argv[1]);
  }

  const bool sent = send_setpoint(command);
  printf("Teleop node exited.\n");

  rclcpp::shutdown();

  return sent ? 0 : 1;
}
