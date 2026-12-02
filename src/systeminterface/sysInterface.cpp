#include "sysInterface.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <memory>
#include <stdexcept>
#include <vector>

#include "RemoteAPIClient.h"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace sdcr {

SysInterface::SysInterface() = default;
SysInterface::~SysInterface() = default;

CallbackReturn
SysInterface::on_init(const hardware_interface::HardwareInfo &info) {
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  // Allocate before exporting pointers to these values.
  joints_.resize(info_.joints.size());
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
SysInterface::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> interfaces;
  interfaces.reserve(2 * joints_.size());

  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const auto &name = info_.joints[i].name;
    interfaces.emplace_back(name, "position", &joints_[i].position);
    interfaces.emplace_back(name, "velocity", &joints_[i].velocity);
  }
  interfaces.emplace_back("sensone", "force.x", &forceSensor_.Fx);
  interfaces.emplace_back("sensone", "force.y", &forceSensor_.Fy);

  interfaces.emplace_back("sensone", "force.z", &forceSensor_.Fz);
  interfaces.emplace_back("sensone", "torque.x", &forceSensor_.Tx);
  interfaces.emplace_back("sensone", "torque.y", &forceSensor_.Ty);

  interfaces.emplace_back("sensone", "torque.z", &forceSensor_.Tz);

  return interfaces;
}

std::vector<hardware_interface::CommandInterface>
SysInterface::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.reserve(2 * joints_.size());

  for (std::size_t i = 0; i < joints_.size(); ++i) {
    interfaces.emplace_back(info_.joints[i].name, "position",
                            &joints_[i].target_position);
  }

  for (std::size_t i = 0; i < joints_.size(); ++i) {
    interfaces.emplace_back(info_.joints[i].name, "velocity",
                            &joints_[i].target_velocity);
  }

  return interfaces;
}

CallbackReturn SysInterface::on_configure(const rclcpp_lifecycle::State &) {
  try {
    client_ = std::make_unique<RemoteAPIClient>();
    client_->require("sim");

    for (std::size_t i = 0; i < joints_.size(); ++i) {

      const auto &path = info_.joints[i].parameters.at("sim_path");
      const auto handle =
          client_->call("sim.getObject", {path}).at(0).as<std::int64_t>();

      RCLCPP_INFO(logger_, "Resolving joint '%s' at '%s'",
                  info_.joints[i].name.c_str(), path.c_str());

      if (handle < 0) {
        throw std::runtime_error("CoppeliaSim object not found at " + path);
      }

      joints_[i].handle = handle;
    }
    const auto sensor =
        std::find_if(info_.sensors.begin(), info_.sensors.end(),
                     [](const auto &entry) { return entry.name == "sensone"; });

    if (sensor == info_.sensors.end()) {
      throw std::runtime_error(
          "Missing <sensor name=\"sensone\"> in ros2_control");
    }

    const auto &sensor_path = sensor->parameters.at("sim_path");
    RCLCPP_INFO(logger_, "Resolving SensONE at '%s'", sensor_path.c_str());
    force_sensor_handle_ =
        client_->call("sim.getObject", {sensor_path}).at(0).as<std::int64_t>();

    if (force_sensor_handle_ < 0) {
      throw std::runtime_error("SensONE object not found at " + sensor_path);
    }

    return CallbackReturn::SUCCESS;
  } catch (const std::exception &error) {
    RCLCPP_ERROR(logger_, "CoppeliaSim configuration failed: %s", error.what());
    return CallbackReturn::ERROR;
  }
}

CallbackReturn SysInterface::on_activate(const rclcpp_lifecycle::State &) {
  if (read(rclcpp::Time(0), rclcpp::Duration(0, 0)) != return_type::OK) {
    return CallbackReturn::ERROR;
  }

  for (auto &joint : joints_) {
    joint.target_position = joint.position;
    joint.target_velocity = 0.0;
  }

  active_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn SysInterface::on_deactivate(const rclcpp_lifecycle::State &) {
  active_ = false;
  return CallbackReturn::SUCCESS;
}

return_type SysInterface::read(const rclcpp::Time &, const rclcpp::Duration &) {
  try {
    for (auto &joint : joints_) {
      joint.position = client_->call("sim.getJointPosition", {joint.handle})
                           .at(0)
                           .as<double>();
      joint.velocity = client_->call("sim.getJointVelocity", {joint.handle})
                           .at(0)
                           .as<double>();
    }

    const auto reply =
        client_->call("sim.readForceSensor", {force_sensor_handle_});
    const int status = reply.at(0).as<int>();

    if (status >= 0 && (status & 1) != 0) {
      const auto &force = reply.at(1);
      const auto &torque = reply.at(2);

      // Example for one axis of each vector:
      forceSensor_.Fx = force.at(0).as<double>();
      forceSensor_.Fy = force.at(1).as<double>();
      forceSensor_.Fz = force.at(2).as<double>();
      forceSensor_.Tx = torque.at(0).as<double>();
      forceSensor_.Ty = torque.at(1).as<double>();
      forceSensor_.Tz = torque.at(2).as<double>();
    }

    return return_type::OK;
  } catch (const std::exception &error) {
    active_ = false;
    RCLCPP_ERROR(logger_, "CoppeliaSim read failed: %s", error.what());
    return return_type::ERROR;
  }
}

hardware_interface::return_type SysInterface::prepare_command_mode_switch(
    const std::vector<std::string> &start_interfaces,
    const std::vector<std::string> &stop_interfaces) {

  // Inside prepare_command_mode_switch(), immediately after its opening brace
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const auto &name = info_.joints[i].name;
    const auto position_key = name + "/position";
    const auto velocity_key = name + "/velocity";

    const bool starts_position =
        std::find(start_interfaces.begin(), start_interfaces.end(),
                  position_key) != start_interfaces.end();
    const bool starts_velocity =
        std::find(start_interfaces.begin(), start_interfaces.end(),
                  velocity_key) != start_interfaces.end();
    const bool stops_position =
        std::find(stop_interfaces.begin(), stop_interfaces.end(),
                  position_key) != stop_interfaces.end();
    const bool stops_velocity =
        std::find(stop_interfaces.begin(), stop_interfaces.end(),
                  velocity_key) != stop_interfaces.end();

    const auto current = joints_[i].mode;

    const bool position_after =
        starts_position ||
        (current == integration_level_t::POSITION && !stops_position);
    const bool velocity_after =
        starts_velocity ||
        (current == integration_level_t::VELOCITY && !stops_velocity);

    if (name == "elbow_joint") {
      RCLCPP_INFO(logger_,
                  "PREPARE elbow: current=%d start_pos=%d start_vel=%d "
                  "stop_pos=%d stop_vel=%d -> pos=%d vel=%d",
                  static_cast<int>(current), starts_position, starts_velocity,
                  stops_position, stops_velocity, position_after,
                  velocity_after);
    }
    if (position_after && velocity_after) {
      RCLCPP_ERROR(
          logger_,
          "Joint '%s' cannot accept position and velocity commands together",
          name.c_str());
      return hardware_interface::return_type::ERROR;
    }

    // Still inside this loop:
    // Check starts_position, stops_position, and stops_velocity for this
    // joint. Validate those requests against joints_[i].mode.

    // Return OK here once every joint has passed validation.
    // Example criteria: All joints must be given new command mode at the same
    // time
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type SysInterface::perform_command_mode_switch(
    const std::vector<std::string> &start_interfaces,
    const std::vector<std::string> &stop_interfaces) {

  // Inside prepare_command_mode_switch(), immediately after its opening brace
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const auto &name = info_.joints[i].name;
    const auto position_key = name + "/position";
    const auto velocity_key = name + "/velocity";

    const bool starts_position =
        std::find(start_interfaces.begin(), start_interfaces.end(),
                  position_key) != start_interfaces.end();
    const bool starts_velocity =
        std::find(start_interfaces.begin(), start_interfaces.end(),
                  velocity_key) != start_interfaces.end();
    const bool stops_position =
        std::find(stop_interfaces.begin(), stop_interfaces.end(),
                  position_key) != stop_interfaces.end();
    const bool stops_velocity =
        std::find(stop_interfaces.begin(), stop_interfaces.end(),
                  velocity_key) != stop_interfaces.end();

    const auto current = joints_[i].mode;

    const bool position_after =
        starts_position ||
        (current == integration_level_t::POSITION && !stops_position);
    const bool velocity_after =
        starts_velocity ||
        (current == integration_level_t::VELOCITY && !stops_velocity);

    if (position_after && velocity_after) {
      RCLCPP_ERROR(
          logger_,
          "Joint '%s' cannot accept position and velocity commands together",
          name.c_str());
      return hardware_interface::return_type::ERROR;
    }
    if (name == "elbow_joint") {
      RCLCPP_INFO(logger_, "PERFORM elbow: mode=%d",
                  static_cast<int>(joints_[i].mode));
    }
    if (position_after)
      joints_[i].mode = POSITION;
    else if (velocity_after)
      joints_[i].mode = VELOCITY;
    else
      joints_[i].mode = UNDEFINED;

    // Still inside this loop:
    // Check starts_position, stops_position, and stops_velocity for this
    // joint. Validate those requests against joints_[i].mode.

    // Return OK here once every joint has passed validation.
    // Example criteria: All joints must be given new command mode at the same
    // time
  }
  return hardware_interface::return_type::OK;
}

return_type SysInterface::write(const rclcpp::Time &,
                                const rclcpp::Duration &) {
  if (!active_) {
    return return_type::OK;
  }

  try {

    for (const auto &joint : joints_) {
      if (joint.mode == POSITION) {
        client_->call("sim.setJointTargetPosition",
                      {joint.handle, joint.target_position});
      } else if (joint.mode == VELOCITY) {
        client_->call("sim.setJointTargetVelocity",
                      {joint.handle, joint.target_velocity});
      }
    }

    return return_type::OK;
  } catch (const std::exception &error) {
    active_ = false;
    RCLCPP_ERROR(logger_, "CoppeliaSim write failed: %s", error.what());
    return return_type::ERROR;
  }
}

} // namespace sdcr

PLUGINLIB_EXPORT_CLASS(sdcr::SysInterface, hardware_interface::SystemInterface)