#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;

class MoveItCartesianStep : public rclcpp::Node
{
public:
  MoveItCartesianStep(
    const std::string & group_name,
    const std::string & base_frame,
    const std::string & ee_frame)
  : Node("moveit_cartesian_step"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_, this),
    group_name_(group_name),
    base_frame_(base_frame),
    ee_frame_(ee_frame)
  {
  }

  void init_move_group(const rclcpp::Node::SharedPtr & node)
  {
    move_group_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(
      node, group_name_);
    move_group_->setPoseReferenceFrame(base_frame_);
  }

  geometry_msgs::msg::PoseStamped get_current_ee_pose(double timeout_sec = 5.0)
  {
    const auto deadline = this->now() + rclcpp::Duration::from_seconds(timeout_sec);

    while (this->now() < deadline) {
      try {
        const auto transform = tf_buffer_.lookupTransform(
          base_frame_, ee_frame_, rclcpp::Time(0), rclcpp::Duration::from_seconds(0.1));

        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = base_frame_;
        pose.header.stamp = this->now();
        pose.pose.position.x = transform.transform.translation.x;
        pose.pose.position.y = transform.transform.translation.y;
        pose.pose.position.z = transform.transform.translation.z;
        pose.pose.orientation = transform.transform.rotation;
        return pose;
      } catch (const tf2::TransformException & exc) {
        RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s", exc.what());
        rclcpp::sleep_for(100ms);
      }
    }

    throw std::runtime_error(
      "Could not resolve TF from " + base_frame_ + " to " + ee_frame_);
  }

  void execute_cartesian_offset(double dx, double dy, double dz)
  {
    const auto current_pose = get_current_ee_pose();

    geometry_msgs::msg::PoseStamped target = current_pose;
    target.pose.position.x += dx;
    target.pose.position.y += dy;
    target.pose.position.z += dz;
    target.header.stamp = this->now();

    RCLCPP_INFO(
      this->get_logger(),
      "Current EE pose: x=%.4f, y=%.4f, z=%.4f",
      current_pose.pose.position.x,
      current_pose.pose.position.y,
      current_pose.pose.position.z);
    RCLCPP_INFO(
      this->get_logger(),
      "Target EE pose: x=%.4f, y=%.4f, z=%.4f",
      target.pose.position.x,
      target.pose.position.y,
      target.pose.position.z);

    move_group_->setStartStateToCurrentState();
    move_group_->setPoseTarget(target, ee_frame_);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    const auto success = move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS;
    if (!success) {
      throw std::runtime_error("MoveIt planning failed (empty result).");
    }

    const auto execute_result = move_group_->execute(plan);
    if (execute_result != moveit::core::MoveItErrorCode::SUCCESS) {
      throw std::runtime_error("MoveIt execution failed.");
    }

    RCLCPP_INFO(this->get_logger(), "Trajectory sent for execution.");
  }

private:
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  std::string group_name_;
  std::string base_frame_;
  std::string ee_frame_;
};

int main(int argc, char ** argv)
{
  auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);

  double dx = 0.05;
  double dy = 0.0;
  double dz = 0.0;
  std::string group = "fr3_arm";
  std::string base_frame = "fr3_link0";
  std::string ee_frame = "fr3_hand_tcp";

  for (size_t i = 1; i < args.size(); ++i) {
    const std::string arg = args[i];
    if (arg == "--dx" && i + 1 < args.size()) {
      dx = std::stod(args[++i]);
    } else if (arg == "--dy" && i + 1 < args.size()) {
      dy = std::stod(args[++i]);
    } else if (arg == "--dz" && i + 1 < args.size()) {
      dz = std::stod(args[++i]);
    } else if (arg == "--group" && i + 1 < args.size()) {
      group = args[++i];
    } else if (arg == "--base-frame" && i + 1 < args.size()) {
      base_frame = args[++i];
    } else if (arg == "--ee-frame" && i + 1 < args.size()) {
      ee_frame = args[++i];
    }
  }

  auto node = std::make_shared<MoveItCartesianStep>(group, base_frame, ee_frame);
  node->init_move_group(node);

  try {
    node->execute_cartesian_offset(dx, dy, dz);
  } catch (const std::exception & exc) {
    RCLCPP_ERROR(node->get_logger(), "%s", exc.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
