#include "onrobot_rg6_hardware/rg6_system_interface.hpp"

#include <limits>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

#include "onrobot_rg6_hardware/rg6_registers.hpp"

namespace onrobot_rg6_hardware
{

static rclcpp::Logger logger()
{
  return rclcpp::get_logger("Rg6SystemInterface");
}

// ── Lifecycle ────────────────────────────────────────────────────────────────

hardware_interface::CallbackReturn Rg6SystemInterface::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Parse hardware_parameters from URDF
  auto get_param = [&](const std::string & key, const std::string & fallback) -> std::string {
    auto it = info_.hardware_parameters.find(key);
    return (it != info_.hardware_parameters.end()) ? it->second : fallback;
  };

  ip_             = get_param("ip",           "192.168.1.1");
  port_           = std::stoi(get_param("port",      std::to_string(reg::DEFAULT_PORT)));
  slave_id_       = std::stoi(get_param("slave_id",  std::to_string(reg::DEFAULT_SLAVE_ID)));
  target_force_n_ = std::stod(get_param("target_force", "40.0"));
  finger_width_   = std::stod(get_param("finger_width", "0.008"));

  RCLCPP_INFO(logger(), "OnRobot RG6 at %s:%d slave=%d force=%.1f N finger_width=%.4f m",
    ip_.c_str(), port_, slave_id_, target_force_n_, finger_width_);

  // Validate: expect exactly one joint with position command + position state
  if (info_.joints.size() != 1) {
    RCLCPP_ERROR(logger(), "Expected 1 joint, got %zu", info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  const auto & joint = info_.joints[0];
  bool has_pos_cmd = false, has_pos_state = false;
  for (const auto & ci : joint.command_interfaces) {
    if (ci.name == hardware_interface::HW_IF_POSITION) has_pos_cmd = true;
  }
  for (const auto & si : joint.state_interfaces) {
    if (si.name == hardware_interface::HW_IF_POSITION) has_pos_state = true;
  }
  if (!has_pos_cmd || !has_pos_state) {
    RCLCPP_ERROR(logger(), "Joint '%s' must have 'position' command and state interfaces",
      joint.name.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  hw_position_state_   = std::numeric_limits<double>::quiet_NaN();
  hw_position_command_ = std::numeric_limits<double>::quiet_NaN();

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Rg6SystemInterface::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!modbus_.connect(ip_, port_, slave_id_)) {
    RCLCPP_ERROR(logger(), "on_configure: Modbus connect failed");
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Seed state from hardware so activate() doesn't jump
  std::vector<uint16_t> regs;
  if (modbus_.read_registers(reg::STATUS_READ_BASE, reg::STATUS_READ_NUM_REGS, regs)) {
    hw_position_state_ = reg::reg_to_meters(regs[reg::WIDTH_IDX]) - finger_width_;
  } else {
    hw_position_state_ = reg::WIDTH_MIN_M - finger_width_;  // physical minimum as safe default
  }
  hw_position_command_ = hw_position_state_;
  last_written_command_ = std::numeric_limits<double>::quiet_NaN();

  RCLCPP_INFO(logger(), "Configured. Initial width = %.4f m", hw_position_state_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Rg6SystemInterface::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!modbus_.is_connected()) {
    RCLCPP_ERROR(logger(), "on_activate: not connected");
    return hardware_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(logger(), "Activated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Rg6SystemInterface::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Send stop command
  std::vector<uint16_t> ctrl_regs = {
    reg::newtons_to_reg(target_force_n_),
    reg::meters_to_reg(hw_position_state_),
    reg::CTRL_STOP
  };
  modbus_.write_registers(reg::WRITE_BASE, ctrl_regs);
  RCLCPP_INFO(logger(), "Deactivated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Rg6SystemInterface::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  modbus_.disconnect();
  RCLCPP_INFO(logger(), "Cleaned up");
  return hardware_interface::CallbackReturn::SUCCESS;
}

// ── Interface export ─────────────────────────────────────────────────────────

std::vector<hardware_interface::StateInterface> Rg6SystemInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_ifaces;
  state_ifaces.emplace_back(
    info_.joints[0].name, hardware_interface::HW_IF_POSITION, &hw_position_state_);
  state_ifaces.emplace_back(
    info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &hw_velocity_state_);
  return state_ifaces;
}

std::vector<hardware_interface::CommandInterface> Rg6SystemInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> cmd_ifaces;
  cmd_ifaces.emplace_back(
    info_.joints[0].name, hardware_interface::HW_IF_POSITION, &hw_position_command_);
  return cmd_ifaces;
}

// ── Read / Write loop ────────────────────────────────────────────────────────

hardware_interface::return_type Rg6SystemInterface::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  std::vector<uint16_t> regs;
  if (!modbus_.read_registers(reg::STATUS_READ_BASE, reg::STATUS_READ_NUM_REGS, regs)) {
    return hardware_interface::return_type::ERROR;
  }

  double prev_pos = hw_position_state_;
  hw_position_state_ = reg::reg_to_meters(regs[reg::WIDTH_IDX]) - finger_width_;

  double dt = period.seconds();
  hw_velocity_state_ = (dt > 0.0) ? (hw_position_state_ - prev_pos) / dt : 0.0;

  uint16_t status = regs[reg::STATUS_IDX];
  if (status & reg::STATUS_BUSY) {
    RCLCPP_DEBUG(logger(), "Gripper moving, width=%.4f m", hw_position_state_);
  }
  if (status & reg::STATUS_GRIP_DETECTED) {
    RCLCPP_DEBUG(logger(), "Grip detected, width=%.4f m", hw_position_state_);
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type Rg6SystemInterface::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // Suppress redundant Modbus writes when command hasn't changed
  if (hw_position_command_ == last_written_command_) {
    return hardware_interface::return_type::OK;
  }

  double cmd = hw_position_command_ + finger_width_;
  std::vector<uint16_t> ctrl_regs = {
    reg::newtons_to_reg(target_force_n_),
    reg::meters_to_reg(cmd),
    reg::CTRL_GRIP
  };

  if (!modbus_.write_registers(reg::WRITE_BASE, ctrl_regs)) {
    return hardware_interface::return_type::ERROR;
  }

  last_written_command_ = hw_position_command_;
  return hardware_interface::return_type::OK;
}

}  // namespace onrobot_rg6_hardware

PLUGINLIB_EXPORT_CLASS(
  onrobot_rg6_hardware::Rg6SystemInterface,
  hardware_interface::SystemInterface)
