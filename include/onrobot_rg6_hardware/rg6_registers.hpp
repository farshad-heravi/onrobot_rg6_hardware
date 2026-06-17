#pragma once
#include <cstdint>

// OnRobot RG2/RG6 Modbus TCP register map.
//
// Write registers (FC16) – gripper input, slave id 65 (0x41):
//   [0] 0x0000  Target force  (0.1 N units)
//   [1] 0x0001  Target width  (0.1 mm units)
//   [2] 0x0002  Control word
//
// Read registers (FC3) – gripper output:
//   Base address 0x0102 (258), block of 10 registers.
//   [STATUS_IDX]  Status word   (busy / grip-detected bits)
//   [WIDTH_IDX]   Actual width  (0.1 mm units)
//
// TODO verify: compare STATUS_READ_BASE, STATUS_IDX, WIDTH_IDX against the
//   OnRobot RG2/RG6 Modbus register specification (see e.g. roboticsgroup/onrobot
//   for a reference implementation using STATUS_RG=258, ACTUAL_WIDTH_RG=267).

namespace onrobot_rg6_hardware
{
namespace reg
{

// ── Modbus connection defaults ────────────────────────────────────────────
constexpr int DEFAULT_PORT     = 502;
constexpr int DEFAULT_SLAVE_ID = 65;   // 0x41

// ── Write block (FC16 Preset Multiple Registers) ─────────────────────────
constexpr int WRITE_BASE            = 0x0000;
constexpr int WRITE_TARGET_FORCE    = 0;  // offset from WRITE_BASE
constexpr int WRITE_TARGET_WIDTH    = 1;
constexpr int WRITE_CONTROL         = 2;
constexpr int WRITE_NUM_REGS        = 3;

// Control word bit masks
constexpr uint16_t CTRL_GRIP        = 0x0001;  // bit0: move to target
constexpr uint16_t CTRL_STOP        = 0x0008;  // bit3: stop ongoing move

// ── Read block (FC3 Read Holding Registers) ───────────────────────────────
// TODO verify against OnRobot RG Modbus spec:
constexpr int STATUS_READ_BASE      = 0x0102;  // 258 – start of output block
constexpr int STATUS_READ_NUM_REGS  = 10;      // read 10 regs to cover both fields
constexpr int STATUS_IDX            = 0;       // offset within read block: status word
constexpr int WIDTH_IDX             = 9;       // offset within read block: actual width (0.1 mm)

// Status word bit masks (TODO verify exact bits against spec)
constexpr uint16_t STATUS_BUSY          = 0x0001;  // bit0: gripper is moving
constexpr uint16_t STATUS_GRIP_DETECTED = 0x0002;  // bit1: object grasped

// ── RG6 physical limits ───────────────────────────────────────────────────
constexpr double WIDTH_MIN_M   = 0.010;   // ~10 mm physical minimum (fingers can't fully close)
constexpr double WIDTH_MAX_M   = 0.160;   // 160 mm
constexpr double FORCE_MIN_N   = 25.0;    // 250 → 0.1 N units
constexpr double FORCE_MAX_N   = 120.0;   // 1200 → 0.1 N units

// ── Unit scaling helpers ──────────────────────────────────────────────────
// metres → register value (0.1 mm)
inline uint16_t meters_to_reg(double m) {
  double mm10 = m * 10000.0;           // 1 m = 10000 units of 0.1 mm
  if (mm10 < 0.0) mm10 = 0.0;
  if (mm10 > 1600.0) mm10 = 1600.0;   // RG6 max 160 mm = 1600 units
  return static_cast<uint16_t>(mm10);
}

inline double reg_to_meters(uint16_t reg) {
  return static_cast<double>(reg) / 10000.0;
}

// newtons → register value (0.1 N)
inline uint16_t newtons_to_reg(double n) {
  double n10 = n * 10.0;
  if (n10 < 250.0) n10 = 250.0;   // min 25 N
  if (n10 > 1200.0) n10 = 1200.0; // max 120 N
  return static_cast<uint16_t>(n10);
}

}  // namespace reg
}  // namespace onrobot_rg6_hardware
