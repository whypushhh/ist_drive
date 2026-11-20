#pragma once

#include <string>
#include <cstdint>
#include <vector>

namespace mobile_rs485 {

// Linux 시리얼 포트 래퍼 (RS485, termios 기반)
class RS485Serial {
public:
    RS485Serial() = default;
    ~RS485Serial();

    // 포트 열기. 성공 시 true 반환
    bool open(const std::string& port, int baud);

    // 포트 닫기
    void close();

    // 프레임 전송 (블로킹 write)
    bool write_frame(const std::vector<uint8_t>& frame);

    // 수신 버퍼 비우기
    void flush_input();

    // timeout_ms 내에 expected_len 바이트 읽기 시도
    // 실제 읽은 바이트 수 반환 (timeout 시 읽은 만큼만)
    int read_bytes(uint8_t* buf, int expected_len, int timeout_ms);

    // Modbus inter-frame gap (3.5 문자 시간) 대기
    void inter_frame_delay();

private:
    int fd_{-1};
    uint32_t inter_frame_us_{5000}; // 기본 5ms (9600bps 기준 3.64ms보다 여유있게)

    static int baud_to_speed(int baud);
};

} // namespace mobile_rs485
