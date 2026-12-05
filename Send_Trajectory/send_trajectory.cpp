// Copyright 2023 ros2_control Development Team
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

#include <kdl/frames.hpp>
#include <rclcpp/parameter_service.hpp>
#define _USE_MATH_DEFINES
#include <cmath>

#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <rclcpp/rclcpp.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <vector>

#include <rclcpp/wait_for_message.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <kdl/chainiksolverpos_lma.hpp>

// Adds a new point to the trajectory
void addPoint(trajectory_msgs::msg::JointTrajectory &trajectory_msg,
              std::vector<double> initP, int seconds) {
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = initP;
  point.velocities.assign(initP.size(), 0.0); // Arrive at this pose at rest.
  point.time_from_start.sec = seconds;
  trajectory_msg.points.push_back(point);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("send_trajectory");
  auto pub = node->create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/arm_position_controller/joint_trajectory", 10);

  // get robot description
  auto robot_param = rclcpp::Parameter();
  node->declare_parameter("robot_description",
                          rclcpp::ParameterType::PARAMETER_STRING);
  node->get_parameter("robot_description", robot_param);
  auto robot_description = robot_param.as_string();

  // create kinematic chain
  KDL::Tree robot_tree;
  KDL::Chain chain;
  kdl_parser::treeFromString(robot_description, robot_tree);
  robot_tree.getChain("base_link", "tool0", chain);

  auto joint_positions = KDL::JntArray(chain.getNrOfJoints());
  auto joint_velocities = KDL::JntArray(chain.getNrOfJoints());
  auto twist = KDL::Twist();
  // create KDL solvers
  auto ik_vel_solver_ =
      std::make_shared<KDL::ChainIkSolverVel_pinv>(chain, 0.0000001);

  trajectory_msgs::msg::JointTrajectory trajectory_msg;
  // trajectory_msg.header.stamp = node->now();
  for (unsigned int i = 0; i < chain.getNrOfSegments(); i++) {
    auto joint = chain.getSegment(i).getJoint();
    if (joint.getType() != KDL::Joint::Fixed) {
      trajectory_msg.joint_names.push_back(joint.getName());
    }
  }

  // read state from /joint_states
  sensor_msgs::msg::JointState state;

  // save the "home" of the robotic arm
  std::vector<double> firstPointTrajectory;

  if (!rclcpp::wait_for_message(state, node, "/joint_states",
                                std::chrono::seconds(5),
                                rclcpp::SensorDataQoS())) {
    RCLCPP_ERROR(node->get_logger(), "Could not receive a joint-state message");
    return -1;
  }

  // Save initial state of the robotic arm.
  // firstPointTrajectory = state.position;

  if (state.name.size() != state.position.size()) {
    RCLCPP_ERROR(node->get_logger(),
                 "Joint feedback has mismatched names and positions");
    return 1;
  }

  for (const auto &name : trajectory_msg.joint_names) {
    const auto it = std::find(state.name.begin(), state.name.end(), name);
    if (it == state.name.end()) {
      RCLCPP_ERROR(node->get_logger(), "Missing joint in feedback: %s",
                   name.c_str());
      return 1;
    }

    const auto index = it - state.name.begin();
    const double angle = state.position[index];
    if (!std::isfinite(angle)) {
      RCLCPP_ERROR(node->get_logger(), "Invalid angle for %s", name.c_str());
      return 1;
    }
    firstPointTrajectory.push_back(angle);
  }

  trajectory_msgs::msg::JointTrajectoryPoint trajectory_point_msg;
  trajectory_point_msg.positions.resize(chain.getNrOfJoints());
  trajectory_point_msg.velocities.resize(chain.getNrOfJoints());

  double total_time = 5.0;
  int trajectory_len = 200;
  double dt = total_time / static_cast<double>(trajectory_len - 1);

  // updating the joints based on the ones i get from the topic
  for (size_t j = 0; j < joint_positions.rows(); j++) {
    joint_positions(j) = firstPointTrajectory[j];
  }

  // zero the joint velocities just in case
  for (size_t j = 0; j < joint_positions.rows(); j++) {
    joint_velocities(j) = 0.0;
  }

  KDL::ChainFkSolverPos_recursive fk_solver(chain);
  KDL::Frame home_pose;
  const double seconds_to_b = 15.0;
  KDL::ChainIkSolverPos_LMA pose_solver(chain);

  // Definition of the points in relation with the frame of reference of the
  // robot base.
  int fk_status = fk_solver.JntToCart(joint_positions, home_pose);
  KDL::Frame target_b(home_pose.M, home_pose.p + KDL::Vector(-0.25, -0.25, 0.0));
  KDL::Frame target_c(target_b.M, target_b.p + KDL::Vector(0.00, 0.25, 0.00));

  KDL::Twist twist_to_b = KDL::diff(home_pose, target_b, seconds_to_b);
  KDL::Twist twist_to_c = KDL::diff(target_b, target_c, seconds_to_b);
  KDL::Twist twist_to_homeP = KDL::diff(target_c, home_pose, seconds_to_b);

  KDL::JntArray trajectory_b(chain.getNrOfJoints());
  KDL::JntArray trajectory_c(chain.getNrOfJoints());
  KDL::JntArray trajectory_to_home(chain.getNrOfJoints());

  pose_solver.CartToJnt(joint_positions, target_b, trajectory_b);
  pose_solver.CartToJnt(trajectory_b, target_c, trajectory_c);
  pose_solver.CartToJnt(trajectory_c, home_pose, trajectory_to_home);

  // trajectory_msg.points = {joint_positions, trajectory_b, trajectory_c,
  // trajectory_to_home};

  const std::vector<double> positions_b(
      trajectory_b.data.data(), trajectory_b.data.data() + trajectory_b.rows());
  const std::vector<double> positions_c(
      trajectory_c.data.data(), trajectory_c.data.data() + trajectory_c.rows());

  const std::vector<double> positions_to_home(trajectory_to_home.data.data(),
                                              trajectory_to_home.data.data() +
                                                  trajectory_to_home.rows());

  addPoint(trajectory_msg, firstPointTrajectory, seconds_to_b);
  addPoint(trajectory_msg, positions_b, 2 * seconds_to_b);
  addPoint(trajectory_msg, positions_c, 3 * seconds_to_b);
  addPoint(trajectory_msg, firstPointTrajectory, 4 * seconds_to_b);

  // int trajectory_size = 4;
  // int ts = 4;
  // for (size_t i = 1; i < trajectory_size; i++) {
  //   ik_vel_solver_->CartToJnt(joint_positions, twist, joint_velocities);
  // }

  std::vector<double> initP = firstPointTrajectory;

  // for (size_t i = 0; i < trajectory_size; i++) {

  //   ik_vel_solver_->CartToJnt(joint_positions, twist, joint_velocities);

  //   addPoint(trajectory_msg, initP, ts * i);

  //   for (size_t j = 0; j < i; j++) {
  //     initP[j] += 0.5;
  //   }
  // }

  //addPoint(trajectory_msg, firstPointTrajectory, ts * (trajectory_size + 1));

  // send zero velocities in the end
  auto &last_point_msg = trajectory_msg.points.back();
  std::fill(last_point_msg.velocities.begin(), last_point_msg.velocities.end(),
            0.0);

  auto started = node->now();
  while (pub->get_subscription_count() == 0) {
    if (node->now() - started > rclcpp::Duration(10, 0)) {
      RCLCPP_ERROR(
          node->get_logger(),
          "No subscribers connected after waiting for 10 seconds. Exiting.");
      return 1;
    }
    RCLCPP_INFO(node->get_logger(),
                "Waiting for subscribers to connect to topic %s",
                pub->get_topic_name());
    rclcpp::sleep_for(std::chrono::milliseconds(500));
  }

  RCLCPP_INFO(node->get_logger(), "Publishing trajectory with length %ld",
              trajectory_msg.points.size());

  pub->publish(trajectory_msg);

  rclcpp::spin(node);
  rclcpp::shutdown();

  return 0;
}