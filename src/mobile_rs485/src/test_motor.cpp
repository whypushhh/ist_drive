#include "mobile_rs485/modbus_rtu.hpp"
#include "mobile_rs485/rs485_serial.hpp"

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <string_view>
#include <thread>
#include <vector>

using namespace mobile_rs485;
namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

volatile std::sig_atomic_t interrupted = 0;
constexpr int response_timeout_ms = 200;
// Standalone settings differ from motor.yaml. This utility does not load ROS parameters.
constexpr double wheel_radius = 0.1015;
constexpr double gear_ratio = 40.0;
constexpr uint16_t max_motor_rpm = 6000;
constexpr double acceleration_rpm_s = 100.0 * gear_ratio;

void signal_handler(int signal)
{
    interrupted = signal;
}

bool integer(const char* text, int& value)
{
    const std::string_view input(text);
    const auto parsed = std::from_chars(input.data(), input.data() + input.size(), value);
    return parsed.ec == std::errc{} && parsed.ptr == input.data() + input.size();
}

bool velocity(const char* text, double& value)
{
    char* end = nullptr;
    errno = 0;
    value = std::strtod(text, &end);
    return end != text && *end == '\0' && errno != ERANGE && std::isfinite(value) &&
           value != 0.0 && std::abs(value) <= 2.0;
}

void usage()
{
    std::printf(
        "BL80R 주소 탐색 / 단일 모터 구동 시험\n\n"
        "  test_motor scan [port=/dev/ttyRS485] [max_addr=7]\n"
        "    주소 1..max_addr를 9600/19200 bps에서 읽기 전용으로 탐색합니다.\n\n"
        "  test_motor <port> <slave_addr> <vel_m/s> [baud=19200]\n"
        "    slave_addr: 1..7 (DIP 주소), baud: 9600 또는 19200\n"
        "    양수=정회전(CW), 음수=역회전(CCW); 차체 장착 방향 보정 없음\n"
        "    wheel_radius=%.4fm, gear_ratio=%.0f, 모터 %u..%u RPM 범위\n"
        "    예: test_motor /dev/ttyRS485 1 0.2 19200\n"
        "        test_motor /dev/ttyRS485 2 -0.2 9600\n\n"
        "구동 시험: 바퀴를 띄우고 같은 포트를 쓰는 노드를 종료하세요.\n"
        "ACC/DEC 노브는 0으로, P-sv 전류 제한은 실제 모터에 맞추세요.\n"
        "구동 설정은 RS485 전용 제어(단자 BRK 미사용), 극대수 4, 가감속 200ms입니다.\n"
        "설정은 변경된 값만 저장하며 motor.yaml을 읽지 않습니다.\n"
        "Ctrl+C/SIGTERM 또는 통신·알람 오류 시 선택한 주소에 STOP을 보냅니다.\n"
        "통신 단절·강제 종료 시 물리적 정지는 보장할 수 없습니다.\n",
        wheel_radius, gear_ratio, unsigned(MIN_MOTOR_RPM), unsigned(max_motor_rpm));
}

class Bus {
public:
    explicit Bus(RS485Serial& serial) : serial_(serial) {}

    bool read(uint8_t addr, uint16_t reg, uint16_t& value, bool quiet = false)
    {
        return transact(addr, reg, value, false, quiet);
    }

    bool write(uint8_t addr, uint16_t reg, uint16_t value)
    {
        return transact(addr, reg, value, true, false);
    }

private:
    bool transact(uint8_t addr, uint16_t reg, uint16_t& value, bool write, bool quiet)
    {
        // Same conservative pacing as the drive node, with only one motor active.
        serial_.inter_frame_delay();
        std::this_thread::sleep_until(ready_);
        // Once interrupted, only STOP writes are allowed, including during setup.
        if (write && interrupted && !(reg == REG_DIRECTION && value == DIR_STOP)) return false;
        serial_.flush_input();
        const auto frame = write ? make_write_frame(addr, reg, value) : make_read_frame(addr, reg);
        uint8_t reply[8]{};
        const int count = serial_.write_frame(frame) ?
            serial_.read_bytes(reply, write ? 8 : 7, response_timeout_ms) : 0;
        const bool ok = write ? (count == 8 && std::equal(frame.begin(), frame.end(), reply)) :
            parse_read_response(reply, count, addr, value);
        ready_ = Clock::now() + (write ? 40ms : 12ms);
        if (!ok) {
            if (!quiet) std::fprintf(stderr, "[ERROR] %s addr=%u reg=0x%04X bytes=%d: invalid/missing response\n",
                                     write ? "WRITE" : "READ", addr, reg, count);
            // A delayed response must not be interpreted as the next register's value.
            std::this_thread::sleep_for(std::chrono::milliseconds(response_timeout_ms));
            serial_.flush_input();
        }
        return ok;
    }

    RS485Serial& serial_;
    Clock::time_point ready_{};
};

int run_scan(const char* port, int max_addr)
{
    RS485Serial serial;
    if (!serial.open(port, 9600)) {
        std::fprintf(stderr, "Cannot open/lock %s. Stop other serial users first.\n", port);
        return 1;
    }
    Bus bus(serial);
    struct Hit { int addr; int baud; uint16_t alarm; };
    std::vector<Hit> found;
    std::printf("=== BL80R scan: port=%s addresses=1..%d ===\n", port, max_addr);
    for (int baud : {9600, 19200}) {
        if (interrupted) break;
        if (!serial.change_baud(baud)) {
            std::fprintf(stderr, "Cannot select %d bps.\n", baud);
            return 1;
        }
        std::printf("--- %d bps ---\n", baud);
        for (int addr = 1; addr <= max_addr && !interrupted; ++addr) {
            uint16_t alarm = 0;
            if (bus.read(addr, REG_ALARM_CODE, alarm, true)) {
                found.push_back({addr, baud, alarm});
                std::printf("[HIT] addr=%d baud=%d alarm=%u (0x%04X)\n", addr, baud, alarm, alarm);
            }
        }
    }
    std::printf("=== Scan %s: %zu response(s) ===\n", interrupted ? "interrupted" : "complete", found.size());
    for (const auto& hit : found)
        std::printf("  addr=%d baud=%d alarm=%u\n", hit.addr, hit.baud, hit.alarm);
    if (interrupted) return 128 + interrupted;
    if (found.empty()) std::fprintf(stderr, "No valid reply. Check port, power, wiring and DIP address.\n");
    return found.empty() ? 1 : 0;
}

bool wait_stopped(Bus& bus, uint8_t addr, bool interruptible)
{
    const auto deadline = Clock::now() + 3s;
    do {
        if (interruptible && interrupted) return false;
        uint16_t rpm = 0;
        if (bus.read(addr, REG_FEEDBACK_SPEED, rpm) && rpm == 0) return true;
        std::this_thread::sleep_for(50ms);
    } while (Clock::now() < deadline);
    std::fprintf(stderr, "[ERROR] addr=%u: 0 RPM not confirmed within 3 seconds.\n", addr);
    return false;
}

bool alarm_clear(Bus& bus, uint8_t addr)
{
    uint16_t alarm = 0;
    if (!bus.read(addr, REG_ALARM_CODE, alarm)) return false;
    if (alarm == 0) return true;
    // The BL80R manual does not define these as BL40R alarm bit flags.
    std::fprintf(stderr, "[ERROR] addr=%u alarm=%u (0x%04X); motion refused/stopped.\n", addr, alarm, alarm);
    return false;
}

bool initialize(Bus& bus, uint8_t addr)
{
    if (interrupted || !bus.write(addr, REG_DIRECTION, DIR_STOP) || !wait_stopped(bus, addr, true)) return false;
    const auto setting = [&](uint16_t reg, uint16_t desired) {
        if (interrupted) return false;
        uint16_t actual = 0;
        if (!bus.read(addr, reg, actual)) return false;
        if (actual == desired) return true;
        if (!bus.write(addr, reg, desired)) return false;
        std::this_thread::sleep_for(150ms);
        if (!bus.read(addr, reg, actual) || actual != desired) {
            std::fprintf(stderr, "[ERROR] addr=%u reg=0x%04X: setting readback failed.\n", addr, reg);
            return false;
        }
        std::printf("[SET] addr=%u reg=0x%04X value=%u\n", addr, reg, desired);
        return true;
    };
    // BL80R values, matching the node's current RS485-only configuration.
    // Never copy BL40R current-limit, loop-mode or DIR_BRAKE register values.
    if (!setting(REG_STOP_MODE, 1) || !setting(REG_CONTROL_MODE, 2) ||
        !setting(REG_BRK_LEVEL, 0) || !setting(REG_RUN_MODE, 0) ||
        !setting(REG_LOOP_MODE, 0) || !setting(REG_SPEED_MODE, 1) ||
        !setting(REG_POLE_PAIRS, 4) || !setting(REG_MAX_SPEED, max_motor_rpm) ||
        !setting(REG_ACCEL_TIME, 200) || !setting(REG_DECEL_TIME, 200) ||
        !setting(REG_FEEDBACK_RATIO, 10)) return false;
    return !interrupted && bus.write(addr, REG_DIRECTION, DIR_STOP) &&
           wait_stopped(bus, addr, true) && alarm_clear(bus, addr);
}

bool drive_motor(Bus& bus, uint8_t addr, uint16_t target, uint16_t direction)
{
    // Seed a valid, low speed BEFORE RUN: STOP may leave an older SPEED latched.
    if (interrupted || !bus.write(addr, REG_SPEED, MIN_MOTOR_RPM) ||
        !bus.write(addr, REG_DIRECTION, direction)) return false;
    std::printf("[RUN] addr=%u %s target=%u RPM; Ctrl+C to stop.\n",
                addr, direction == DIR_FORWARD ? "CW" : "CCW", target);
    double ramp = MIN_MOTOR_RPM;
    uint16_t commanded = MIN_MOTOR_RPM;
    auto previous = Clock::now();
    auto next_feedback = previous;
    auto last_motion = previous;
    while (!interrupted) {
        const auto now = Clock::now();
        ramp = std::min<double>(target, ramp + acceleration_rpm_s * std::chrono::duration<double>(now - previous).count());
        previous = now;
        const auto desired = static_cast<uint16_t>(std::lround(ramp));
        if (desired != commanded) {
            if (!bus.write(addr, REG_SPEED, desired)) return false;
            commanded = desired;
        }
        if (interrupted) break;
        if (Clock::now() >= next_feedback) {
            uint16_t rpm = 0;
            if (!bus.read(addr, REG_FEEDBACK_SPEED, rpm) || !alarm_clear(bus, addr)) return false;
            std::printf("  addr=%u cmd=%u RPM feedback=%u RPM (wheel=%.1f RPM) alarm=0\n",
                        addr, commanded, rpm, rpm / gear_ratio);
            const auto sampled = Clock::now();
            if (rpm != 0) last_motion = sampled;
            if (sampled - last_motion >= 3s) {
                std::fprintf(stderr, "[ERROR] addr=%u: RUN acknowledged but feedback stayed at 0 RPM for 3 seconds.\n", addr);
                return false;
            }
            next_feedback = sampled + 200ms;
        }
        std::this_thread::sleep_for(20ms);
    }
    return true;
}

bool stop_motor(Bus& bus, uint8_t addr)
{
    std::printf("[STOP] addr=%u\n", addr);
    // STOP is idempotent; persistent setup and uncertain RUN writes are never retried.
    for (int attempt = 0; attempt < 3; ++attempt) {
        if (bus.write(addr, REG_DIRECTION, DIR_STOP) && wait_stopped(bus, addr, false)) {
            std::printf("[STOPPED] addr=%u: STOP acknowledged, feedback=0 RPM.\n", addr);
            return true;
        }
    }
    std::fprintf(stderr, "[ERROR] addr=%u: stop NOT confirmed. Use the physical stop/power control.\n", addr);
    return false;
}

int run_motor(const char* port, int baud, uint8_t addr, double speed, uint16_t rpm)
{
    std::printf("=== BL80R motor test: port=%s baud=%d addr=%u speed=%.3f m/s target=%u RPM ===\n",
                port, baud, addr, speed, rpm);
    std::printf("Setup: RS485-only (terminal BRK unused), pole_pairs=4, max=%u RPM, accel/decel=200ms.\n",
                unsigned(max_motor_rpm));
    RS485Serial serial;
    if (!serial.open(port, baud)) {
        std::fprintf(stderr, "Cannot open/lock %s. Stop other serial users first.\n", port);
        return 1;
    }
    Bus bus(serial);
    // Inspect existing alarms before STOP, which can reset a BL80R alarm.
    if (!alarm_clear(bus, addr)) return 1;
    const bool ok = initialize(bus, addr) &&
        drive_motor(bus, addr, rpm, speed > 0.0 ? DIR_FORWARD : DIR_REVERSE);
    const bool stopped = stop_motor(bus, addr); // All paths after setup attempt STOP.
    return stopped && (ok || interrupted) ? 0 : 1;
}
}

int main(int argc, char** argv)
{
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    if (argc == 1 || (argc == 2 && std::string_view(argv[1]) == "--help")) {
        usage();
        return argc == 1 ? 2 : 0;
    }
    if (std::string_view(argv[1]) == "scan") {
        int max_addr = 7;
        if (argc > 4 || (argc > 3 && (!integer(argv[3], max_addr) || max_addr < 1 || max_addr > 7))) {
            usage();
            return 2;
        }
        return run_scan(argc > 2 ? argv[2] : "/dev/ttyRS485", max_addr);
    }
    int addr = 0, baud = 19200;
    double speed = 0.0;
    if (argc < 4 || argc > 5 || !integer(argv[2], addr) || addr < 1 || addr > 7 ||
        !velocity(argv[3], speed) || (argc > 4 && !integer(argv[4], baud)) ||
        (baud != 9600 && baud != 19200)) {
        usage();
        return 2;
    }
    const auto rpm = std::lround(std::abs(speed) * 60.0 / (2.0 * std::acos(-1.0) * wheel_radius) * gear_ratio);
    if (rpm < MIN_MOTOR_RPM || rpm > max_motor_rpm) {
        std::fprintf(stderr, "Requested speed gives %ld motor RPM; supported range is %u..%u RPM.\n",
                     rpm, MIN_MOTOR_RPM, max_motor_rpm);
        return 2;
    }
    return run_motor(argv[1], baud, addr, speed, static_cast<uint16_t>(rpm));
}
