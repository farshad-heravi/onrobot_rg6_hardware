#pragma once
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "onrobot_rg6_hardware/modbus_client.hpp"

namespace onrobot_rg6_hardware
{

class Rg6SystemInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(Rg6SystemInterface)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  ModbusClient modbus_;

  // Connection params (from URDF hardware_parameters)
  std::string ip_;
  int port_{502};
  int slave_id_{65};
  double target_force_n_{40.0};
  double finger_width_{0.008};  // metres; subtracted twice from commanded width

  // Mirrored interface values (all in joint units: radians / rad·s⁻¹)
  double hw_position_state_{0.0};    // finger_joint angle (rad)
  double hw_velocity_state_{0.0};    // derived angular velocity (rad/s)
  double hw_position_command_{0.0};  // commanded finger_joint angle (rad)

  // Track last written command to suppress redundant writes
  double last_written_command_{-1.0};
};

}  // namespace onrobot_rg6_hardware
