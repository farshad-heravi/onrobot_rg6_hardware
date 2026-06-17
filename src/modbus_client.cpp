#include "onrobot_rg6_hardware/modbus_client.hpp"

#include <cerrno>
#include <cstring>

#include <modbus/modbus.h>
#include "rclcpp/logging.hpp"

static rclcpp::Logger logger() {
  return rclcpp::get_logger("ModbusClient");
}

namespace onrobot_rg6_hardware
{

ModbusClient::ModbusClient() = default;

ModbusClient::~ModbusClient()
{
  disconnect();
}

bool ModbusClient::connect(const std::string & ip, int port, int slave_id, int timeout_ms)
{
  if (connected_) {
    disconnect();
  }

  ctx_ = modbus_new_tcp(ip.c_str(), port);
  if (!ctx_) {
    RCLCPP_ERROR(logger(), "modbus_new_tcp failed: %s", modbus_strerror(errno));
    return false;
  }

  if (modbus_set_slave(ctx_, slave_id) == -1) {
    RCLCPP_ERROR(logger(), "modbus_set_slave failed: %s", modbus_strerror(errno));
    modbus_free(ctx_);
    ctx_ = nullptr;
    return false;
  }

  // Set response timeout
  uint32_t sec  = static_cast<uint32_t>(timeout_ms / 1000);
  uint32_t usec = static_cast<uint32_t>((timeout_ms % 1000) * 1000);
  modbus_set_response_timeout(ctx_, sec, usec);

  if (modbus_connect(ctx_) == -1) {
    RCLCPP_ERROR(logger(), "modbus_connect(%s:%d) failed: %s", ip.c_str(), port,
      modbus_strerror(errno));
    modbus_free(ctx_);
    ctx_ = nullptr;
    return false;
  }

  connected_ = true;
  RCLCPP_INFO(logger(), "Connected to OnRobot at %s:%d (slave %d)", ip.c_str(), port, slave_id);
  return true;
}

void ModbusClient::disconnect()
{
  if (ctx_) {
    modbus_close(ctx_);
    modbus_free(ctx_);
    ctx_ = nullptr;
  }
  connected_ = false;
}

bool ModbusClient::write_registers(int addr, const std::vector<uint16_t> & data)
{
  if (!connected_ || !ctx_) {
    RCLCPP_ERROR(logger(), "write_registers: not connected");
    return false;
  }
  int rc = modbus_write_registers(ctx_, addr, static_cast<int>(data.size()), data.data());
  if (rc == -1) {
    RCLCPP_ERROR(logger(), "modbus_write_registers(addr=0x%04X, n=%zu) failed: %s",
      addr, data.size(), modbus_strerror(errno));
    return false;
  }
  return true;
}

bool ModbusClient::read_registers(int addr, int count, std::vector<uint16_t> & data)
{
  if (!connected_ || !ctx_) {
    RCLCPP_ERROR(logger(), "read_registers: not connected");
    return false;
  }
  data.resize(static_cast<size_t>(count));
  int rc = modbus_read_registers(ctx_, addr, count, data.data());
  if (rc == -1) {
    RCLCPP_ERROR(logger(), "modbus_read_registers(addr=0x%04X, n=%d) failed: %s",
      addr, count, modbus_strerror(errno));
    data.clear();
    return false;
  }
  return true;
}

}  // namespace onrobot_rg6_hardware
