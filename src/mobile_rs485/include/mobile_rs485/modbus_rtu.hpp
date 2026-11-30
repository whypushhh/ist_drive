#pragma once

#include <cstdint>
#include <cstddef>
#include <vector>

namespace mobile_rs485 {

// BL80R manual pp. 5-6. These addresses/values are NOT compatible with BL40R.
static constexpr uint16_t REG_DIRECTION      = 0x0000;
static constexpr uint16_t REG_SPEED          = 0x0001;
static constexpr uint16_t REG_POLE_PAIRS     = 0x0002;
static constexpr uint16_t REG_ACCEL_TIME     = 0x0003;
static constexpr uint16_t REG_DECEL_TIME     = 0x0004;
static constexpr uint16_t REG_STOP_MODE      = 0x0005;
static constexpr uint16_t REG_BAUD_RATE      = 0x0006;
static constexpr uint16_t REG_CONTROL_MODE   = 0x0007;
static constexpr uint16_t REG_FEEDBACK_SPEED = 0x0009;
static constexpr uint16_t REG_RUN_MODE       = 0x000A;
static constexpr uint16_t REG_BUS_VOLTAGE    = 0x000B; // 0.1 V
static constexpr uint16_t REG_TEMPERATURE    = 0x000C; // 0.1 degrees C
static constexpr uint16_t REG_MAX_SPEED      = 0x000F;
static constexpr uint16_t REG_ALARM_CODE     = 0x0012;
static constexpr uint16_t REG_REVERSING_MODE = 0x0014;
static constexpr uint16_t REG_FEEDBACK_RATIO = 0x0015;
static constexpr uint16_t REG_BRK_LEVEL      = 0x0016;
static constexpr uint16_t REG_LOOP_MODE      = 0x0018;
static constexpr uint16_t REG_SPEED_MODE     = 0x0019;
static constexpr uint16_t REG_FIRMWARE       = 0x0022; // raw version; encoding is not documented
static constexpr uint16_t DIR_FORWARD = 0;
static constexpr uint16_t DIR_REVERSE = 1;
static constexpr uint16_t DIR_STOP = 2;
// STOP is a brake only after REG_STOP_MODE=1 has been configured/read back.
// Operation 3 clears alarms: never use it as a brake or automatic recovery.
static constexpr uint16_t MIN_MOTOR_RPM = 50;

// Modbus CRC16 계산
uint16_t crc16_modbus(const uint8_t* data, size_t len);

// Function code 0x06: 단일 레지스터 쓰기 프레임 생성
std::vector<uint8_t> make_write_frame(uint8_t slave_addr, uint16_t reg, uint16_t val);

// Function code 0x03: 레지스터 읽기 프레임 생성 (count=1)
std::vector<uint8_t> make_read_frame(uint8_t slave_addr, uint16_t reg);

// 읽기 응답 파싱 -> val에 레지스터 값 반환
bool parse_read_response(const uint8_t* buf, size_t len, uint8_t expected_addr, uint16_t& val);

} // namespace mobile_rs485
