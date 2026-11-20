#pragma once

#include <cstdint>
#include <cstddef>
#include <vector>

namespace mobile_rs485 {

// BL40R Modbus RTU register map
static constexpr uint16_t REG_RS485_ENABLE   = 0x00B6; // RS485 유효/무효 (1=유효)
static constexpr uint16_t REG_LOOP_MODE      = 0x0089; // 0=개루프, 1=폐루프
static constexpr uint16_t REG_SPEED_MODE     = 0x0034; // 0=포트조속, 1=485통신조속
static constexpr uint16_t REG_BAUD_RATE      = 0x0035; // 485 통신 속도 (1=9600, 2=19200, 3=57600, 4=115200)
static constexpr uint16_t REG_DIRECTION      = 0x0066; // 0=정지, 1=정회전(CW), 2=역회전(CCW), 3=브레이크정지
static constexpr uint16_t REG_SPEED          = 0x0056; // 목표 모터 RPM
static constexpr uint16_t REG_FEEDBACK_SPEED = 0x005F; // 피드백 모터 RPM (읽기 전용)
static constexpr uint16_t REG_ALARM_CODE     = 0x0076; // 고장 코드 읽기
static constexpr uint16_t REG_CURRENT_LIMIT  = 0x0090; // 전류 제한 (A * 360)
static constexpr uint16_t REG_POLE_PAIRS     = 0x0086; // 모터 극대수
static constexpr uint16_t REG_ACCEL_TIME     = 0x0093; // 가속 시간 (ms)
static constexpr uint16_t REG_DECEL_TIME     = 0x0094; // 감속 시간 (ms)
static constexpr uint16_t REG_MAX_SPEED      = 0x0065; // 최고 속도 제한 (RPM)

// Direction 값
static constexpr uint16_t DIR_STOP    = 0;
static constexpr uint16_t DIR_FORWARD = 1; // CW
static constexpr uint16_t DIR_REVERSE = 2; // CCW
static constexpr uint16_t DIR_BRAKE   = 3;

// Modbus CRC16 계산
uint16_t crc16_modbus(const uint8_t* data, size_t len);

// Function code 0x06: 단일 레지스터 쓰기 프레임 생성
std::vector<uint8_t> make_write_frame(uint8_t slave_addr, uint16_t reg, uint16_t val);

// Function code 0x03: 레지스터 읽기 프레임 생성 (count=1)
std::vector<uint8_t> make_read_frame(uint8_t slave_addr, uint16_t reg);

// 쓰기 응답 파싱 (8바이트 에코 확인)
bool parse_write_response(const uint8_t* buf, size_t len, uint8_t expected_addr);

// 읽기 응답 파싱 -> val에 레지스터 값 반환
bool parse_read_response(const uint8_t* buf, size_t len, uint8_t expected_addr, uint16_t& val);

} // namespace mobile_rs485
