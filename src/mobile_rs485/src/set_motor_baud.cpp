#include "mobile_rs485/modbus_rtu.hpp"
#include "mobile_rs485/rs485_serial.hpp"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cstdio>
#include <string_view>
#include <thread>

using namespace mobile_rs485;
namespace {
constexpr int response_timeout_ms = 200;

bool integer(const char* text, int& result)
{
    const std::string_view value(text);
    const auto parsed = std::from_chars(value.data(), value.data() + value.size(), result);
    return parsed.ec == std::errc{} && parsed.ptr == value.data() + value.size();
}

int baud_value(int baud)
{
    switch (baud) {
        case 9600: return 0;
        case 19200: return 2;
        default: return -1;
    }
}

bool read_register(RS485Serial& serial, uint8_t addr, uint16_t reg, uint16_t& value)
{
    serial.inter_frame_delay();
    serial.flush_input();
    if (!serial.write_frame(make_read_frame(addr, reg))) return false;
    uint8_t reply[7]{};
    const int count = serial.read_bytes(reply, sizeof(reply), response_timeout_ms);
    return parse_read_response(reply, count, addr, value);
}

bool write_baud_once(RS485Serial& serial, uint8_t addr, uint16_t value)
{
    serial.inter_frame_delay();
    serial.flush_input();
    const auto frame = make_write_frame(addr, REG_BAUD_RATE, value);
    if (!serial.write_frame(frame)) return false;
    uint8_t reply[8]{};
    const int count = serial.read_bytes(reply, sizeof(reply), response_timeout_ms);
    return count == static_cast<int>(frame.size()) &&
           std::equal(frame.begin(), frame.end(), reply);
}

bool verify_baud(RS485Serial& serial, uint8_t addr, int baud)
{
    if (!serial.change_baud(baud)) return false;
    // Only reads are retried: never repeat an uncertain EEPROM write.
    for (int attempt = 0; attempt < 3; ++attempt) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        uint16_t actual = 0;
        if (read_register(serial, addr, REG_BAUD_RATE, actual) && actual == baud_value(baud))
            return true;
    }
    return false;
}

int configure_drive(RS485Serial& serial, uint8_t addr, int new_baud)
{
    uint16_t saved = 0;
    int current_baud = 0;
    // Factory baud first, then the normal operating baud.
    for (int candidate : {9600, 19200}) {
        if (!serial.change_baud(candidate)) continue;
        if (read_register(serial, addr, REG_BAUD_RATE, saved)) {
            current_baud = candidate;
            break;
        }
    }
    if (!current_baud || (saved != 0 && saved != 2)) {
        std::fprintf(stderr, "FAILED addr=%u: no valid baud response; no settings written.\n", addr);
        return 1;
    }
    const auto target = static_cast<uint16_t>(baud_value(new_baud));
    if (current_baud == new_baud && saved == target) {
        std::printf("SKIP addr=%u: already verified at %d bps; no EEPROM write.\n", addr, new_baud);
        return 0;
    }
    uint16_t operation = 0, rpm = 0;
    if (!read_register(serial, addr, REG_DIRECTION, operation) ||
        !read_register(serial, addr, REG_FEEDBACK_SPEED, rpm) ||
        operation != DIR_STOP || rpm != 0) {
        std::fprintf(stderr, "FAILED addr=%u: motor must already be stopped with valid 0 RPM feedback; no write.\n", addr);
        return 1;
    }
    if (saved != target) {
        if (saved != baud_value(current_baud)) {
            std::fprintf(stderr, "FAILED addr=%u: pending baud setting disagrees with active baud; no write.\n", addr);
            return 1;
        }
        std::printf("Writing addr=%u register=0x0006 value=%u (%d -> %d bps), once.\n",
                    addr, target, current_baud, new_baud);
        const bool ack = write_baud_once(serial, addr, target);
        std::printf("Write echo: %s. Verifying at target baud.\n",
                    ack ? "matched" : "not confirmed (driver may switch before replying)");
    }
    if (verify_baud(serial, addr, new_baud)) {
        std::printf("VERIFIED addr=%u baud=%d. DIP address unchanged.\n", addr, new_baud);
        return 0;
    }
    // A write echo alone does not prove the new baud is active. The manual
    // does not specify whether power cycling is needed to apply the setting.
    if (serial.change_baud(current_baud)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        uint16_t actual = 0;
        if (read_register(serial, addr, REG_BAUD_RATE, actual) && actual == target) {
            std::fprintf(stderr, "NOT YET VERIFIED addr=%u: saved=%d, active=%d. Power-cycle the stopped drive and rerun.\n",
                         addr, new_baud, current_baud);
            return 3;
        }
    }
    std::fprintf(stderr, "FAILED addr=%u: could not verify %d bps. No write retried; keep motor stopped.\n", addr, new_baud);
    return 1;
}

void usage()
{
    std::printf("Usage: set_motor_baud [target-baud=19200] [port=/dev/ttyRS485]\n"
                "Configure DIP addresses 1,2,3,4; probe 9600, then 19200 (8N1).\n"
                "Supported target baud: 9600 / 19200. Already configured drives are skipped.\n"
                "Stop all motors and other serial users first. Give each drive a unique DIP address.\n"
                "After power cycling, rerun to verify persistence without rewriting settings.\n"
                "Exit 0=all verified, 1=failed/unknown, 2=invalid arguments, 3=power-cycle verification required.\n");
}
}

int main(int argc, char** argv)
{
    if (argc == 2 && std::string_view(argv[1]) == "--help") {
        usage();
        return 0;
    }
    int target_baud = 19200;
    if (argc > 3 || (argc > 1 && (!integer(argv[1], target_baud) || baud_value(target_baud) < 0))) {
        usage();
        return 2;
    }
    const char* port = argc > 2 ? argv[2] : "/dev/ttyRS485";
    RS485Serial serial;
    if (!serial.open(port, 9600)) {
        std::fprintf(stderr, "Cannot open/lock %s. Stop other serial users first.\n", port);
        return 1;
    }
    int verified = 0, pending = 0, failed = 0;
    for (uint8_t addr = 1; addr <= 4; ++addr) {
        const int result = configure_drive(serial, addr, target_baud);
        if (result == 0) ++verified;
        else if (result == 3) ++pending;
        else ++failed;
    }
    std::printf("Addresses 1..4: verified=%d, power-cycle verification pending=%d, failed=%d. Target=%d bps.\n",
                verified, pending, failed, target_baud);
    return failed ? 1 : (pending ? 3 : 0);
}
