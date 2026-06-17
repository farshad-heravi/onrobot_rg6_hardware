#pragma once
#include <cstdint>
#include <string>
#include <vector>

struct _modbus;
typedef struct _modbus modbus_t;

namespace onrobot_rg6_hardware
{

// RAII wrapper over libmodbus for Modbus/TCP.
// All methods are safe to call from the ros2_control read/write loop.
// Errors are reported as false/empty return values and logged; no exceptions thrown.
class ModbusClient
{
public:
  ModbusClient();
  ~ModbusClient();

  ModbusClient(const ModbusClient &) = delete;
  ModbusClient & operator=(const ModbusClient &) = delete;

  // Open a TCP connection; sets response timeout to timeout_ms.
  bool connect(const std::string & ip, int port, int slave_id, int timeout_ms = 500);
  void disconnect();
  bool is_connected() const { return ctx_ != nullptr && connected_; }

  // Write `data.size()` registers starting at `addr` (FC16).
  // Returns true on success.
  bool write_registers(int addr, const std::vector<uint16_t> & data);

  // Read `count` registers starting at `addr` (FC3) into `data`.
  // Returns true on success.
  bool read_registers(int addr, int count, std::vector<uint16_t> & data);

private:
  modbus_t * ctx_ = nullptr;
  bool connected_ = false;
};

}  // namespace onrobot_rg6_hardware
