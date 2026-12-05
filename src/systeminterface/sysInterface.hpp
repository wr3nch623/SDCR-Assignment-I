
#include <cstdint>
#include <memory>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

class RemoteAPIClient;

namespace sdcr {

using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using hardware_interface::return_type;

class SysInterface final : public hardware_interface::SystemInterface {
public:
  SysInterface();
  ~SysInterface() override;

  CallbackReturn on_init(const hardware_interface::HardwareInfo &info) override;

  std::vector<hardware_interface::StateInterface>
  export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface>
  export_command_interfaces() override;

  // Callback that configures 
  CallbackReturn  on_configure(const rclcpp_lifecycle::State &previous_state) override;
  CallbackReturn  on_activate(const rclcpp_lifecycle::State &previous_state) override;
  CallbackReturn  on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

  // Switch control mode functions
  hardware_interface::return_type prepare_command_mode_switch(const std::vector<std::string> &,
                              const std::vector<std::string> &) override;
  hardware_interface::return_type perform_command_mode_switch(const std::vector<std::string> &,
                              const std::vector<std::string> &) override;

  return_type read(const rclcpp::Time &time, const rclcpp::Duration &period) override;
  return_type write(const rclcpp::Time &time, const rclcpp::Duration &period) override;

private:
 // State needed in order to switch the type of control that happens to the joints. 
  enum integration_level_t : std::uint8_t {
    UNDEFINED = 0,
    POSITION = 1,
    VELOCITY = 2,
  };

  struct Joint {
    std::int64_t handle{-1};
    double position{0.0};
    double velocity{0.0};
    double target_position{0.0};
    double target_velocity{0.0};
    integration_level_t mode{UNDEFINED};
  };

  struct ForceSensor {
    double Fx{0.0};
    double Fy{0.0};
    double Fz{0.0};
    double Tx{0.0};
    double Ty{0.0};
    double Tz{0.0};
  };

  const rclcpp::Logger logger_{rclcpp::get_logger("sdcr_control")};
  std::unique_ptr<RemoteAPIClient> client_;
  std::vector<Joint> joints_;
  ForceSensor forceSensor_;
  std::int64_t force_sensor_handle_{-1};

  std::vector<double> hw_commands_positions_;
  std::vector<double> hw_commands_velocities_;
  std::vector<double> hw_states_positions_;
  std::vector<double> hw_states_velocities_;
  bool active_{false};

  // Enum defining at which control level we are
  // Dumb way of maintaining the command_interface type per joint.

  // Active control mode for each actuator
  std::vector<integration_level_t> control_level_;
};

} // namespace sdcr