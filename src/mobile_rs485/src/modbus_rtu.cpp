#include "mobile_rs485/modbus_rtu.hpp"

#include <cstddef>

namespace mobile_rs485 {

uint16_t crc16_modbus(const uint8_t* data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= static_cast<uint16_t>(data[i]);
        for (int j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

// Function code 0x06: 단일 레지스터 쓰기
// 프레임 구조: [slave_addr, 0x06, reg_hi, reg_lo, val_hi, val_lo, crc_lo, crc_hi]
std::vector<uint8_t> make_write_frame(uint8_t slave_addr, uint16_t reg, uint16_t val)
{
    std::vector<uint8_t> frame = {
        slave_addr,
        0x06,
        static_cast<uint8_t>(reg >> 8),
        static_cast<uint8_t>(reg & 0xFF),
        static_cast<uint8_t>(val >> 8),
        static_cast<uint8_t>(val & 0xFF)
    };
    uint16_t crc = crc16_modbus(frame.data(), frame.size());
    frame.push_back(static_cast<uint8_t>(crc & 0xFF)); // CRC low byte first
    frame.push_back(static_cast<uint8_t>(crc >> 8));   // CRC high byte
    return frame;
}

// Function code 0x03: 레지스터 읽기 (count=1)
// 프레임 구조: [slave_addr, 0x03, reg_hi, reg_lo, 0x00, 0x01, crc_lo, crc_hi]
std::vector<uint8_t> make_read_frame(uint8_t slave_addr, uint16_t reg)
{
    std::vector<uint8_t> frame = {
        slave_addr,
        0x03,
        static_cast<uint8_t>(reg >> 8),
        static_cast<uint8_t>(reg & 0xFF),
        0x00, 0x01 // count = 1 register
    };
    uint16_t crc = crc16_modbus(frame.data(), frame.size());
    frame.push_back(static_cast<uint8_t>(crc & 0xFF));
    frame.push_back(static_cast<uint8_t>(crc >> 8));
    return frame;
}

// 쓰기 응답 파싱: 정상 응답은 요청 프레임과 동일한 8바이트 에코
bool parse_write_response(const uint8_t* buf, size_t len, uint8_t expected_addr)
{
    if (len < 8) return false;
    if (buf[0] != expected_addr) return false;
    if (buf[1] != 0x06) return false;

    // CRC 검증
    uint16_t crc_calc = crc16_modbus(buf, 6);
    uint16_t crc_recv = static_cast<uint16_t>(buf[6]) | (static_cast<uint16_t>(buf[7]) << 8);
    return crc_calc == crc_recv;
}

// 읽기 응답 파싱: [slave_addr, 0x03, 0x02, val_hi, val_lo, crc_lo, crc_hi]
bool parse_read_response(const uint8_t* buf, size_t len, uint8_t expected_addr, uint16_t& val)
{
    if (len < 7) return false;
    if (buf[0] != expected_addr) return false;
    if (buf[1] != 0x03) return false;
    if (buf[2] != 0x02) return false; // 2 bytes of data (1 register)

    // CRC 검증
    uint16_t crc_calc = crc16_modbus(buf, 5);
    uint16_t crc_recv = static_cast<uint16_t>(buf[5]) | (static_cast<uint16_t>(buf[6]) << 8);
    if (crc_calc != crc_recv) return false;

    val = (static_cast<uint16_t>(buf[3]) << 8) | static_cast<uint16_t>(buf[4]);
    return true;
}

} // namespace mobile_rs485
