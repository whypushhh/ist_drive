#include "mobile_rs485/modbus_rtu.hpp"
#include "mobile_rs485/rs485_serial.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
using namespace mobile_rs485;
int main(int argc, char** argv)
{
    if (argc < 2 || std::strcmp(argv[1], "scan") != 0) {
        std::fprintf(stderr, "BL80R read-only scan: test_motor scan [port] [max_addr=7]\n"
            "For motion, use mobile_rs485_node and cmd_vel with watchdog/ServoControl.\n");
        return 2;
    }
    const char* port = argc > 2 ? argv[2] : "/dev/ttyRS485";
    const int max_addr = argc > 3 ? std::atoi(argv[3]) : 7;
    if (max_addr < 1 || max_addr > 7) return 2;
    bool found = false;
    for (int baud : {9600, 19200}) {
        RS485Serial serial;
        if (!serial.open(port, baud)) continue;
        for (int addr = 1; addr <= max_addr; ++addr) {
            serial.flush_input();
            serial.inter_frame_delay();
            if (!serial.write_frame(make_read_frame(addr, REG_ALARM_CODE))) continue;
            uint8_t reply[7]{};
            uint16_t alarm = 0;
            const int n = serial.read_bytes(reply, 7, 100);
            if (parse_read_response(reply, n, addr, alarm)) {
                found = true;
                std::printf("BL80R-compatible reply addr=%d baud=%d alarm=%u\n", addr, baud, alarm);
            }
        }
    }
    return found ? 0 : 1;
}
