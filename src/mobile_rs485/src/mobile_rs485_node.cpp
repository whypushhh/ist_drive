#include "mobile_rs485/mobile_rs485_node.hpp"

#include "mobile_rs485/differential_drive.hpp"

#include <cmath>
#include <thread>
#include <chrono>
#include <algorithm>
#include <limits>

namespace mobile_rs485 {
namespace {

// Emulate a signed profile-velocity target for drives with separate DIR/SPEED.
// One interpolation fraction coordinates every wheel, including zero crossings.
// State represents acknowledged commands, never measured/estimated shaft speed.
// Rates are validated by the node: both positive, or both zero for native-only.
std::array<float, 4> profile_velocity(
    const std::array<float, 4>& current, const std::array<float, 4>& target,
    double elapsed_seconds, double acceleration_rpm_s, double deceleration_rpm_s)
{
    if (acceleration_rpm_s == 0.0 && deceleration_rpm_s == 0.0) return target;
    std::array<double, 4> delta{};
    double largest_delta = 0.0;
    for (size_t i = 0; i < 4; ++i) {
        delta[i] = static_cast<double>(target[i]) - current[i];
        largest_delta = std::max(largest_delta, std::abs(delta[i]));
    }
    if (largest_delta == 0.0) return target;
    // Do not catch up a long executor/OS stall with a large velocity jump.
    double remaining = std::clamp(elapsed_seconds, 0.0, 0.1);
    double fraction = 0.0;
    if (acceleration_rpm_s == deceleration_rpm_s) {
        // Preserve the preceding common-rate profile when no split is requested.
        fraction = std::min(1.0, acceleration_rpm_s * remaining / largest_delta);
    } else {
        // Follow one straight line from current to target. A wheel can change
        // from slowing down to speeding up only where that line crosses zero.
        // Integrate each segment with all four rate constraints, reusing the
        // remaining time after a crossing instead of holding at zero for a tick.
        std::array<double, 5> boundaries{};
        size_t count = 0;
        for (size_t i = 0; i < 4; ++i) {
            if (static_cast<double>(current[i]) * target[i] < 0.0)
                boundaries[count++] = -static_cast<double>(current[i]) / delta[i];
        }
        boundaries[count++] = 1.0;
        std::sort(boundaries.begin(), boundaries.begin() + count);
        for (size_t segment = 0; segment < count && remaining > 0.0; ++segment) {
            const double end = boundaries[segment];
            if (end <= fraction) continue;
            const double midpoint = (fraction + end) * 0.5;
            double fraction_rate = std::numeric_limits<double>::infinity();
            for (size_t i = 0; i < 4; ++i) {
                if (delta[i] == 0.0) continue;
                const double velocity = current[i] + midpoint * delta[i];
                const bool slowing = velocity * delta[i] < 0.0;
                const double rate = slowing ? deceleration_rpm_s : acceleration_rpm_s;
                fraction_rate = std::min(fraction_rate, rate / std::abs(delta[i]));
            }
            const double duration = (end - fraction) / fraction_rate;
            if (remaining < duration) {
                fraction += fraction_rate * remaining;
                break;
            }
            fraction = end;
            remaining -= duration;
        }
    }
    if (fraction >= 1.0) return target;
    std::array<float, 4> result{};
    for (size_t i = 0; i < 4; ++i)
        result[i] = static_cast<float>(current[i] + fraction * delta[i]);
    return result;
}

} // namespace

MobileRS485Node::MobileRS485Node()
: Node("mobile_rs485_node"),
  last_cmd_vel_time_(steady_clock_.now())
{
    load_parameters();

    auto qos_reliable   = rclcpp::QoS(5).reliable();
    auto qos_besteffort = rclcpp::QoS(5).best_effort().durability_volatile();

    pub_rpm_array_ = this->create_publisher<std_msgs::msg::Float32MultiArray>(
        "motor/rpm_array", qos_besteffort);

    pub_motor_info_ = this->create_publisher<std_msgs::msg::String>(
        "motor/info", qos_reliable);

    if (!serial_.open(port_, baud_)) {
        RCLCPP_ERROR(this->get_logger(),
            "RS485 시리얼 포트 열기/잠금 실패: %s (baud=%d)", port_.c_str(), baud_);
        throw std::runtime_error("Failed to open RS485 serial port: " + port_);
    }
    RCLCPP_INFO(this->get_logger(), "RS485 포트 열림: %s @ %d bps", port_.c_str(), baud_);

    // Let the FT232/tty configuration settle before the first setup frame.
    // This runs once at node startup, never after an ordinary holding brake.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    if (!init_motors()) {
        RCLCPP_ERROR(this->get_logger(), "모터 드라이버 초기화 실패");
        stop_all_motors();
        throw std::runtime_error("Motor driver initialization failed");
    }

    // Accept new targets while a serial transaction is waiting for an ACK.
    input_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions input_options;
    input_options.callback_group = input_group_;
    sub_cmd_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(1).reliable(),
        std::bind(&MobileRS485Node::cmd_vel_callback, this, std::placeholders::_1), input_options);

    // init 완료 후 watchdog 타이머 리셋 (init 시간만큼 경과하여 즉시 watchdog 발동 방지)
    last_cmd_vel_time_ = steady_clock_.now();
    feedback_time_ = std::chrono::steady_clock::now();
    profile_time_ = feedback_time_;

    cmd_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(20),
        std::bind(&MobileRS485Node::bus_tick, this));

    next_feedback_ = std::chrono::steady_clock::now();

    RCLCPP_INFO(this->get_logger(),
        "노드 시작 완료 (profile accel=%.1f decel=%.1f stop_decel=%.1f wheel RPM/s, timer=50Hz, feedback=%dms)",
        profile_accel_rpm_s_, profile_decel_rpm_s_, profile_stop_decel_rpm_s_, feedback_period_ms_);
}

MobileRS485Node::~MobileRS485Node()
{
    bool expected = false;
    if (!stopped_.compare_exchange_strong(expected, true)) return;

    try {
        stop_all_motors();
    } catch (...) {}

    serial_.close();
}

void MobileRS485Node::load_parameters()
{
    port_ = declare_parameter<std::string>("port", "/dev/ttyRS485");
    baud_ = declare_parameter<int>("baud", 115200);
    const auto ids = declare_parameter<std::vector<int64_t>>("motor_addresses", {1, 2, 3, 4});
    const auto reverse = declare_parameter<std::vector<bool>>("reverse_install", {false, true, false, true});
    if (ids.size() != 4 || reverse.size() != 4)
        throw std::invalid_argument("motor_addresses and reverse_install require FL, FR, RL, RR");
    for (size_t i = 0; i < ids.size(); ++i) {
        if (ids[i] < 1 || ids[i] > 247 || std::count(ids.begin(), ids.end(), ids[i]) != 1)
            throw std::invalid_argument("motor_addresses must be unique Modbus IDs in [1, 247]");
        slave_addrs_[i] = static_cast<uint8_t>(ids[i]);
        reverse_install_[i] = reverse[i];
    }
    gear_ratio_ = declare_parameter<int>("gear_ratio", 20);
    wheel_radius_ = declare_parameter<double>("wheel_radius", 0.1015);
    track_width_ = declare_parameter<double>("track_width", 0.83);
    max_motor_rpm_ = declare_parameter<int>("max_motor_rpm", 4500);
    pole_pairs_ = declare_parameter<int>("pole_pairs", 4);
    current_limit_a_ = declare_parameter<double>("current_limit_a", 0.0);
    accel_time_ms_ = declare_parameter<int>("accel_time_ms", 200);
    decel_time_ms_ = declare_parameter<int>("decel_time_ms", 200);
    profile_accel_rpm_s_ = declare_parameter<double>("profile_accel_rpm_s", 150.0);
    profile_decel_rpm_s_ = declare_parameter<double>("profile_decel_rpm_s", 300.0);
    profile_stop_decel_rpm_s_ = declare_parameter<double>("profile_stop_decel_rpm_s", 150.0);
    feedback_period_ms_ = declare_parameter<int>("feedback_period_ms", 200);
    cmd_timeout_ms_ = declare_parameter<int>("cmd_timeout_ms", 1000);
    stop_confirm_ms_ = declare_parameter<int>("stop_confirm_ms", 40);
    if (!std::isfinite(track_width_) || track_width_ <= 0 || pole_pairs_ < 1 || pole_pairs_ > 65535 ||
        !std::isfinite(current_limit_a_) || current_limit_a_ < 0 || current_limit_a_ > 65535.0 / 360 ||
        stop_confirm_ms_ < 0 || stop_confirm_ms_ > 200 || feedback_period_ms_ < 150)
        throw std::invalid_argument("Invalid drive geometry, current, timing or pole pair setting");
    if (accel_time_ms_ < 1 || accel_time_ms_ > 65535 || decel_time_ms_ < 1 || decel_time_ms_ > 65535)
        throw std::invalid_argument("accel_time_ms/decel_time_ms must fit a positive 16-bit register");
    if (!std::isfinite(profile_accel_rpm_s_) || profile_accel_rpm_s_ < 0.0)
        throw std::invalid_argument("profile_accel_rpm_s must be finite and nonnegative");
    if (!std::isfinite(profile_decel_rpm_s_) || profile_decel_rpm_s_ < 0.0)
        throw std::invalid_argument("profile_decel_rpm_s must be finite and nonnegative");
    if (!std::isfinite(profile_stop_decel_rpm_s_) || profile_stop_decel_rpm_s_ <= 0.0)
        throw std::invalid_argument("profile_stop_decel_rpm_s must be finite and positive");
    if ((profile_accel_rpm_s_ == 0.0) != (profile_decel_rpm_s_ == 0.0))
        throw std::invalid_argument("profile_accel_rpm_s and profile_decel_rpm_s must both be positive, or both zero for native-only");
    if (gear_ratio_ <= 0 || !std::isfinite(wheel_radius_) || wheel_radius_ <= 0 ||
        max_motor_rpm_ <= 0 || max_motor_rpm_ > 65535 || cmd_timeout_ms_ <= 0)
        throw std::invalid_argument("Invalid motor geometry, speed limit or watchdog");
    last_direction_.fill(DIR_STOP);

    RCLCPP_INFO(this->get_logger(),
        "파라미터: port=%s baud=%d addrs=[%d,%d,%d,%d] gear=%d r=%.4fm track=%.3f",
        port_.c_str(), baud_,
        slave_addrs_[0], slave_addrs_[1], slave_addrs_[2], slave_addrs_[3],
        gear_ratio_, wheel_radius_, track_width_);
}

bool MobileRS485Node::init_motors()
{
    static constexpr const char* names[] = {"FL", "FR", "RL", "RR"};
    bool all_ok = true;

    for (int i = 0; i < 4; i++) {
        uint8_t addr = slave_addrs_[i];
        RCLCPP_INFO(this->get_logger(), "모터 %s (addr=%d) 초기화 중...", names[i], addr);

        auto w = [&](uint16_t reg, uint16_t val, const char* desc) {
            bool ok = modbus_write(addr, reg, val);
            if (!ok) {
                RCLCPP_WARN(this->get_logger(), "  [%s] %s 실패 (addr=%d)", names[i], desc, addr);
                all_ok = false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
        };

        // RS485 제어 활성화 (BL40R 매뉴얼: 설정 후 150ms 이상 대기)
        w(REG_RS485_ENABLE, 0x0001, "RS485 제어 활성화");

        // 폐루프(RPM 직접 제어) 모드
        w(REG_LOOP_MODE,    0x0001, "폐루프 모드");

        // RS485 통신 조속 모드
        w(REG_SPEED_MODE,   0x0001, "통신 조속 모드");

        // Zero preserves the current limit already set on this drive.
        if (current_limit_a_ > 0.0)
            w(REG_CURRENT_LIMIT, static_cast<uint16_t>(std::lround(current_limit_a_ * 360)), "전류 제한");

        // 모터 파라미터
        w(REG_POLE_PAIRS,   static_cast<uint16_t>(pole_pairs_),      "극대수");
        w(REG_MAX_SPEED,    static_cast<uint16_t>(max_motor_rpm_),   "최고 속도");
        w(REG_ACCEL_TIME,   static_cast<uint16_t>(accel_time_ms_),   "가속 시간");
        w(REG_DECEL_TIME,   static_cast<uint16_t>(decel_time_ms_),   "감속 시간");

        // Read back the actual drive ramp; an echo alone does not verify storage.
        for (const auto& setting : {std::make_pair(REG_ACCEL_TIME, accel_time_ms_),
                                    std::make_pair(REG_DECEL_TIME, decel_time_ms_)}) {
            uint16_t actual = 0;
            if (!transact(addr, setting.first, actual, false, 100) || actual != setting.second) {
                RCLCPP_ERROR(get_logger(), "Ramp readback mismatch addr=%u reg=0x%04X expected=%d got=%u",
                             addr, setting.first, setting.second, actual);
                all_ok = false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
        }

        // 초기 상태: 정지 + SPEED=0
        w(REG_DIRECTION,    DIR_STOP, "방향=정지");
        w(REG_SPEED,        0,        "속도=0");

        last_direction_[i] = DIR_STOP;  // 소프트웨어 상태와 하드웨어 동기화

        RCLCPP_INFO(this->get_logger(), "  모터 %s 초기화 완료", names[i]);
    }

    if (all_ok) {
        RCLCPP_INFO(this->get_logger(), "모든 모터 드라이버 초기화 완료");
    } else {
        RCLCPP_WARN(this->get_logger(), "일부 모터 초기화 실패 - 연결 및 주소 확인 필요");
    }
    return all_ok;
}

void MobileRS485Node::cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) {
        RCLCPP_ERROR(get_logger(), "Invalid non-finite velocity command; stopping all wheels");
        target_wheel_rpms_.fill(0.0f);
        stop_requested_ = true;
        zero_command_since_ = now - std::chrono::milliseconds(stop_confirm_ms_);
        last_cmd_vel_time_ = steady_clock_.now() - rclcpp::Duration::from_seconds(cmd_timeout_ms_ / 1000.0 + 1.0);
        return;
    }
    // Input-source agnostic: no joystick state, mode, extra topic or service.
    const bool zero = msg->linear.x == 0.0 && msg->angular.z == 0.0;
    if (zero && (!stop_requested_ || zero_command_since_ == SteadyTime{})) zero_command_since_ = now;
    if (!zero) zero_command_since_ = SteadyTime{};
    stop_requested_ = zero;
    target_wheel_rpms_ = differential_rpms(msg->linear.x, msg->angular.z, track_width_, wheel_radius_,
                                          static_cast<double>(max_motor_rpm_) / gear_ratio_);
    last_cmd_vel_time_ = steady_clock_.now();
}

void MobileRS485Node::bus_tick()
{
    if (stopped_) {
        // A USB/bus interruption may also lose the first brake request.
        if (std::any_of(direction_unconfirmed_.begin(), direction_unconfirmed_.end(), [](bool x) { return x; }))
            stop_all_motors();
        return;
    }
    send_commands();
    // Once the complete zero-speed batch has been acknowledged, apply the
    // holding brake before feedback, provided the latest input still requests stop.
    if (!stopped_) brake_for_latest_stop();
    const auto now = std::chrono::steady_clock::now();
    // A four-drive write takes longer than the 20ms timer period. With separate
    // timers the always-ready command timer starves feedback for the entire joy
    // ramp. Reserve the read round inside the same bus callback instead.
    if (!stopped_ && now >= next_feedback_) {
        const bool can_read = now >= read_ready_;
        publish_feedback();
        if (can_read) next_feedback_ = now + std::chrono::milliseconds(feedback_period_ms_);
    }
}

void MobileRS485Node::send_commands()
{
    if (stopped_) return;

    std::array<float, 4> target_rpms{};
    bool watchdog_expired = false;
    bool normal_stop_requested = false;

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        target_rpms   = target_wheel_rpms_;
        normal_stop_requested = stop_requested_;
        auto elapsed_ms = (steady_clock_.now() - last_cmd_vel_time_).nanoseconds() / 1000000LL;
        if (elapsed_ms > cmd_timeout_ms_) {
            watchdog_expired = true;
            target_wheel_rpms_.fill(0.0f);
        } else {
            cmd_watchdog_expired_.store(false);
        }
    }

    if (watchdog_expired && !cmd_watchdog_expired_.exchange(true)) {
        std_msgs::msg::String err;
        err.data = "cmd_vel 명령 타임아웃 — 바퀴 구동 차단";
        pub_motor_info_->publish(err);
    }

    if (motor_alarm_active_ || watchdog_expired) {
        for (size_t i = 0; i < last_direction_.size(); ++i) {
            if (direction_unconfirmed_[i] || last_direction_[i] == DIR_FORWARD || last_direction_[i] == DIR_REVERSE) {
                stop_all_motors();
                break;
            }
        }
        return;
    }

    using namespace std::chrono;
    if (brake_for_latest_stop()) return;
    const auto now = steady_clock::now();
    // An explicit zero is a controlled stop, not an emergency brake. It uses
    // its own common rate so gentler stops do not slow down running reversals.
    // Retarget from the acknowledged vector on every tick; no stop phase is latched.
    const double accel = normal_stop_requested ? profile_stop_decel_rpm_s_ : profile_accel_rpm_s_;
    const double decel = normal_stop_requested ? profile_stop_decel_rpm_s_ : profile_decel_rpm_s_;
    auto profiled = profile_velocity(profiled_wheel_rpms_, target_rpms,
        duration<double>(now - profile_time_).count(), accel, decel);
    profile_time_ = now;
    std::array<uint16_t, 4> speeds{}, directions = last_direction_;
    for (size_t i = 0; i < 4; ++i) {
        speeds[i] = static_cast<uint16_t>(std::lround(std::min(
            std::abs(profiled[i]) * gear_ratio_, static_cast<float>(max_motor_rpm_))));
        if (speeds[i] != 0) {
            directions[i] = compute_direction(profiled[i], reverse_install_[i]);
        }
    }

    // Start and reverse by sending only the requested directions, then one
    // complete speed batch. No zero/opposite-direction priming or startup dwell.
    // A BL40 that ignores its first post-brake command requires an explicit
    // direction change from the caller; stalled-wheel protection still applies.
    if (brake_for_latest_stop()) return;
    // Only the first direction/speed batch after a completed holding brake
    // uses 8ms request pacing. Sustained traffic, reads and safety stops keep
    // 12ms; every request still observes the same drive's 40ms recovery guard.
    const bool starting = std::all_of(last_direction_.begin(), last_direction_.end(),
        [](uint16_t direction) { return direction == DIR_BRAKE; }) &&
        std::all_of(last_speed_.begin(), last_speed_.end(), [](uint16_t speed) { return speed == 0; });
    const int request_interval_ms = starting ? 8 : 12;
    bool turning = false;
    for (size_t i = 0; i < speeds.size(); ++i) {
        if (speeds[i] == 0 || (!direction_unconfirmed_[i] && directions[i] == last_direction_[i])) continue;
        turning = true;
        if (!write_direction(i, directions[i], request_interval_ms)) {
            // The drive may have acted even if its reply was lost. Request zero
            // until the latest direction is confirmed, including a change back.
            speeds[i] = 0;
            profiled[i] = 0.0f;
        }
    }
    if (brake_for_latest_stop()) return;
    // Rewrite speed after direction: the BL40 can clear its internal speed on
    // a direction edge. An unchanged magnitude still needs a fresh speed write.
    if (turning || speed_batch_unconfirmed_ || speeds != last_speed_ || now - last_speed_batch_ >= milliseconds(500)) {
        speed_batch_unconfirmed_ = false;
        for (size_t i = 0; i < speeds.size(); ++i) {
            const bool ok = modbus_write_fast(slave_addrs_[i], REG_SPEED, speeds[i], turning ? request_interval_ms : 12);
            // A missing ACK must not hide a persistently stationary wheel from the RPM monitor.
            expected_motion_rpm_[i] = ok && !direction_unconfirmed_[i]
                ? static_cast<float>(speeds[i]) / gear_ratio_ : std::abs(target_rpms[i]);
            if (expected_motion_rpm_[i] < 8.0f) motion_missing_since_[i] = SteadyTime{};
            if (!ok) {
                speed_batch_unconfirmed_ = true;
                profiled[i] = profiled_wheel_rpms_[i];
                continue;
            }
            last_speed_[i] = speeds[i];
        }
        last_speed_batch_ = steady_clock::now();
        if (normal_stop_requested && speed_batch_unconfirmed_) {
            handle_rs485_failure();
            return;
        }
    }
    profiled_wheel_rpms_ = profiled;
}

bool MobileRS485Node::brake_for_latest_stop()
{
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!stop_requested_ || speed_batch_unconfirmed_) return false;
        if (zero_command_since_ != SteadyTime{} &&
            std::chrono::steady_clock::now() - zero_command_since_ < std::chrono::milliseconds(stop_confirm_ms_))
            return false;
        // Only acknowledged command state gates a normal brake. Never use
        // delayed RPM feedback, and never brake merely for a profile zero crossing.
        // Requiring all four zero writes avoids stopping one wheel before the rest.
        if (std::any_of(profiled_wheel_rpms_.begin(), profiled_wheel_rpms_.end(),
                        [](float rpm) { return rpm != 0.0f; }) ||
            std::any_of(last_speed_.begin(), last_speed_.end(),
                        [](uint16_t rpm) { return rpm != 0; }))
            return false;
    }
    // The normal ramp and all zero-speed writes have completed. Apply the
    // holding brake to all four without an additional parking delay.
    // Once a bus batch begins, finish the whole group; a newer move is handled
    // on the next tick using the requested direction and a complete speed batch.
    for (size_t i = 0; i < last_direction_.size(); ++i) {
        if (last_direction_[i] == DIR_BRAKE && !direction_unconfirmed_[i]) continue;
        if (!write_direction(i, DIR_BRAKE)) {
            handle_rs485_failure();
            return true;
        }
    }
    profiled_wheel_rpms_.fill(0.0f);
    expected_motion_rpm_.fill(0.0f);
    motion_missing_since_.fill(SteadyTime{});
    profile_time_ = std::chrono::steady_clock::now();
    return true;
}

bool MobileRS485Node::write_direction(size_t wheel, uint16_t direction, int request_interval_ms)
{
    const bool ok = modbus_write_fast(slave_addrs_[wheel], REG_DIRECTION, direction, request_interval_ms);
    direction_unconfirmed_[wheel] = !ok;
    if (ok) last_direction_[wheel] = direction;
    read_ready_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(150);
    return ok;
}

void MobileRS485Node::publish_feedback()
{
    if (stopped_) return;

    const auto now = std::chrono::steady_clock::now();
    if (now < read_ready_) {
        // Never let repeated sign changes silently starve the fault monitor.
        if (now - feedback_time_ > std::chrono::milliseconds(1500)) {
            handle_rs485_failure();
        }
        return;
    }
    static constexpr const char* motor_names[] = {"FL", "FR", "RL", "RR"};

    std::array<float, 4> wheel_rpms{};
    const bool fresh = read_motor_rpms(wheel_rpms);
    if (fresh) {
        have_feedback_ = true;
        rs485_consec_fail_ = 0;  // 성공 시 카운터 초기화
        feedback_time_ = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lock(state_mutex_);
        feedback_wheel_rpms_ = wheel_rpms;
    } else {
        ++rs485_consec_fail_;
        RCLCPP_WARN(this->get_logger(),
            "RS485 읽기 실패 (%d/%d회) — OS 지연 또는 통신 불안정",
            rs485_consec_fail_, RS485_FAIL_THRESHOLD);

        if (rs485_consec_fail_ >= RS485_FAIL_THRESHOLD) {
            handle_rs485_failure();
            return;
        }
        // 직전 유효값 유지
        std::lock_guard<std::mutex> lock(state_mutex_);
        wheel_rpms = feedback_wheel_rpms_;
    }

    if (have_feedback_) {
        std_msgs::msg::Float32MultiArray wheel_msg;
        wheel_msg.data.assign(wheel_rpms.begin(), wheel_rpms.end());
        pub_rpm_array_->publish(wheel_msg);
    }

    // ACK confirms transport, not motion. A drive may ACK but fail to run.
    // This is a fault monitor only: it never scales or delays normal targets.
    // Ignore intentional zero/low-speed wheel targets,
    // and allow transient startup/reversal zeros. Never count cached feedback.
    if (fresh && !stopped_) {
        const auto sampled = std::chrono::steady_clock::now();
        for (size_t i = 0; i < 4; ++i) {
            const bool expected_motion = expected_motion_rpm_[i] >= 8.0f;
            if (!expected_motion || std::abs(wheel_rpms[i]) >= 1.0f) {
                motion_missing_since_[i] = SteadyTime{};
                continue;
            }
            if (motion_missing_since_[i] == SteadyTime{}) motion_missing_since_[i] = sampled;
            if (sampled - motion_missing_since_[i] >= std::chrono::milliseconds(1000)) {
                RCLCPP_ERROR(get_logger(), "Motion mismatch addr=%u target_wheel_rpm=%.2f feedback_wheel_rpm=%.2f; stopping ALL wheels",
                    slave_addrs_[i], expected_motion_rpm_[i], wheel_rpms[i]);
                handle_rs485_failure("모터 구동 불일치 addr=" + std::to_string(slave_addrs_[i]) +
                    ": 구동 명령 중 RPM=0 지속");
                return;
            }
        }
    }

    // 알람 코드는 약 2000ms 주기로 확인한다.
    ++alarm_check_cycle_;
    if (alarm_check_cycle_ >= std::max(1, 2000 / feedback_period_ms_)) {
        alarm_check_cycle_ = 0;
        bool any_alarm = false;
        for (int i = 0; i < 4; i++) {
            uint16_t alarm_code = 0;
            std_msgs::msg::String info_msg;
            info_msg.data = std::string(motor_names[i]) + " addr=" + std::to_string(slave_addrs_[i]) + " ";

            if (!modbus_read(slave_addrs_[i], REG_ALARM_CODE, alarm_code)) {
                // transact() logged the failure. Only report a motor state from a valid reply.
                continue;
            }
            if (alarm_code == 0) {
                info_msg.data += "No Error";
            } else {
                any_alarm = true;
                std::string desc;
                switch (alarm_code) {
                    case 0x01: desc = "과전류(Over Current)";      break;
                    case 0x02: desc = "과전압(Over Voltage)";       break;
                    case 0x04: desc = "저전압(Under Voltage)";      break;
                    case 0x08: desc = "홀센서 오류(Hall Sensor)";   break;
                    case 0x10: desc = "과온도(Over Temperature)";   break;
                    case 0x20: desc = "과부하(Over Load)";          break;
                    case 0x40: desc = "드라이버 이상(Driver Fault)";break;
                    default:   desc = "알 수 없는 알람";             break;
                }
                info_msg.data += "alarm code " + std::to_string(alarm_code) + ": " + desc;
                RCLCPP_WARN(this->get_logger(), "모터 %s (addr=%d) 알람 0x%02X: %s",
                    motor_names[i], slave_addrs_[i], alarm_code, desc.c_str());
            }

            pub_motor_info_->publish(info_msg);
        }

        // 모터 알람은 치명적 고장으로 간주 — 한 번 감지되면 SW로 자동 해제하지 않고
        // 전원 재부팅 또는 점검 전까지 브레이크를 계속 유지한다.
        if (any_alarm && !motor_alarm_active_.exchange(true)) {
            RCLCPP_FATAL(this->get_logger(),
                "모터 알람 감지 — RS485 브레이크 명령 (재부팅/점검 필요)");
            stop_all_motors();
        }
    }
}


bool MobileRS485Node::read_motor_rpms(std::array<float, 4>& wheel_rpms_out)
{
    static constexpr const char* names[] = {"FL", "FR", "RL", "RR"};
    for (int i = 0; i < 4; i++) {
        uint16_t raw_value = 0;
        if (!modbus_read(slave_addrs_[i], REG_FEEDBACK_SPEED, raw_value)) {
            RCLCPP_DEBUG(this->get_logger(),
                "모터 %s (addr=%d) RS485 응답 없음", names[i], slave_addrs_[i]);
            return false;
        }
        const float motor_rpm = static_cast<float>(raw_value);
        const float sign = direction_to_feedback_sign(last_direction_[i], reverse_install_[i]);

        wheel_rpms_out[i] = (motor_rpm / static_cast<float>(gear_ratio_)) * sign;
    }
    return true;
}

void MobileRS485Node::stop_all_motors()
{
    // On faults and shutdown, attempt SPEED=0 and BRAKE for every
    // wheel even if one ACK fails. The ordinary drive ramp does not delay this.
    for (size_t i = 0; i < slave_addrs_.size(); i++) {
        modbus_write_fast(slave_addrs_[i], REG_SPEED, 0);
        last_speed_[i] = 0;
        profiled_wheel_rpms_[i] = 0.0f;
        expected_motion_rpm_[i] = 0.0f;
        motion_missing_since_[i] = SteadyTime{};
        const bool ok = modbus_write_fast(slave_addrs_[i], REG_DIRECTION, DIR_BRAKE);
        direction_unconfirmed_[i] = !ok;
        if (ok) last_direction_[i] = DIR_BRAKE;
    }
    profile_time_ = std::chrono::steady_clock::now();
}

uint16_t MobileRS485Node::compute_direction(float wheel_rpm, bool is_reverse_install)
{
    if (wheel_rpm == 0.0f) return DIR_STOP;
    // 양의 wheel_rpm 기준:
    //   reverse_install=false: CW  = DIR_FORWARD(1)
    //   reverse_install=true : CCW = DIR_REVERSE(2)
    if (is_reverse_install) {
        return (wheel_rpm > 0.0f) ? DIR_REVERSE : DIR_FORWARD;
    } else {
        return (wheel_rpm > 0.0f) ? DIR_FORWARD : DIR_REVERSE;
    }
}

float MobileRS485Node::direction_to_feedback_sign(uint16_t direction, bool is_reverse_install)
{
    if (direction == DIR_STOP || direction == DIR_BRAKE) {
        return 1.0f;
    }
    return ((direction == DIR_REVERSE) != is_reverse_install) ? -1.0f : 1.0f;
}

// Same validator for initialization, speed, direction and feedback. A longer
// timeout is an upper bound only: a successful reply returns immediately.
bool MobileRS485Node::modbus_write(uint8_t addr, uint16_t reg, uint16_t val)
{
    return transact(addr, reg, val, true, 100);
}

bool MobileRS485Node::modbus_write_fast(uint8_t addr, uint16_t reg, uint16_t val, int request_interval_ms)
{
    return transact(addr, reg, val, true, 30, request_interval_ms);
}

bool MobileRS485Node::modbus_read(uint8_t addr, uint16_t reg, uint16_t& val)
{
    return transact(addr, reg, val, false, 30);
}

bool MobileRS485Node::transact(uint8_t addr, uint16_t reg, uint16_t& val, bool write, int timeout_ms,
                                int request_interval_ms)
{
    using namespace std::chrono;
    std::lock_guard<std::mutex> lock(serial_mutex_);
    const auto it = std::find(slave_addrs_.begin(), slave_addrs_.end(), addr);
    const auto i = static_cast<size_t>(it - slave_addrs_.begin());
    // Keep normal traffic at 12ms; only a bounded post-brake startup batch
    // requests 8ms. The per-drive recovery applies to both. No hidden retries.
    auto ready = last_request_ + milliseconds(request_interval_ms);
    if (i < 4) ready = std::max(ready, last_write_time_[i] + milliseconds(40));
    serial_.inter_frame_delay();
    std::this_thread::sleep_until(ready);
    serial_.flush_input();
    const auto frame = write ? make_write_frame(addr, reg, val) : make_read_frame(addr, reg);
    uint8_t response[8]{};
    last_request_ = steady_clock::now();
    bool ok = serial_.write_frame(frame);
    int n = ok ? serial_.read_bytes(response, write ? 8 : 7, timeout_ms) : 0;
    ok = write ? (n == 8 && std::equal(frame.begin(), frame.end(), response)) :
         parse_read_response(response, static_cast<size_t>(n), addr, val);
    if (write && i < 4) last_write_time_[i] = steady_clock::now();
    ++transactions_;
    if (!ok) {
        ++transaction_failures_;
        RCLCPP_WARN(get_logger(), "RS485 %s failed addr=%u reg=0x%04X bytes=%d",
                    write ? "WRITE" : "READ", addr, reg, n);
        std::this_thread::sleep_for(milliseconds(timeout_ms));
        serial_.flush_input();
    } else if (write && (reg == REG_SPEED || reg == REG_DIRECTION)) {
        RCLCPP_DEBUG(get_logger(), "ACK steady=%.6f addr=%u reg=0x%04X value=%u",
            duration<double>(steady_clock::now().time_since_epoch()).count(), addr, reg, val);
    }
    RCLCPP_DEBUG_THROTTLE(get_logger(), steady_clock_, 10000, "RS485 stats transactions=%llu failures=%llu",
        static_cast<unsigned long long>(transactions_), static_cast<unsigned long long>(transaction_failures_));
    return ok;
}

void MobileRS485Node::handle_rs485_failure(const std::string& reason)
{
    // 중복 호출 방지 (atomic CAS)
    bool expected = false;
    if (!rs485_failed_.compare_exchange_strong(expected, true)) return;

    // send_commands / publish_feedback 추가 실행 차단
    stopped_.store(true);

    RCLCPP_FATAL(this->get_logger(),
        "%s — RS485 브레이크 명령", reason.c_str());


    std_msgs::msg::String err;
    err.data = reason;
    pub_motor_info_->publish(err);
    stop_all_motors();
}

} // namespace mobile_rs485
