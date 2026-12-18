#include "mobile_rs485/mobile_rs485_node.hpp"

#include "mobile_rs485/differential_drive.hpp"

#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include <cmath>
#include <thread>
#include <chrono>
#include <algorithm>
#include <iomanip>
#include <sstream>

namespace mobile_rs485 {
namespace {

struct DriveCommand {
    uint16_t speed, direction;
};

DriveCommand drive_command(double rpm, double target_rpm, bool inverted,
                           uint16_t last_direction, uint16_t min_rpm, bool start_together)
{
    const bool running = last_direction != DIR_STOP;
    const bool below_min = std::abs(rpm) < min_rpm;
    const bool hold_stopped = !running && !start_together;
    if (below_min && (hold_stopped || std::abs(target_rpm) < min_rpm))
        return {0, DIR_STOP};

    // Stage the minimum SPEED before reversing, even if one update crosses zero.
    const bool reverse = (below_min ? target_rpm : rpm) < 0;
    const uint16_t direction = reverse != inverted ? DIR_REVERSE : DIR_FORWARD;
    if (running && direction != last_direction) return {min_rpm, direction};
    const auto speed = static_cast<uint16_t>(std::lround(std::abs(rpm)));
    return {std::max(speed, min_rpm), direction};
}

} // namespace

MobileRS485Node::MobileRS485Node()
: Node("mobile_rs485_node"),
  last_cmd_vel_time_(steady_clock_.now()),
  require_gpio_(declare_parameter<bool>("require_gpio", false)),
  motor_fault_(require_gpio_)
{
    load_parameters();

    auto qos_reliable   = rclcpp::QoS(5).reliable();
    auto qos_besteffort = rclcpp::QoS(5).best_effort().durability_volatile();

    pub_rpm_array_ = this->create_publisher<std_msgs::msg::Float32MultiArray>(
        "motor/rpm_array", qos_besteffort);

    pub_motor_info_ = this->create_publisher<std_msgs::msg::String>(
        "motor/info", qos_reliable);

    pub_motor_brake_ = create_publisher<std_msgs::msg::Bool>(
        "motor/brake", rclcpp::QoS(1).reliable().transient_local());
    pub_gpio_brake_ = create_publisher<std_msgs::msg::Bool>("gpio/motor_brake", rclcpp::QoS(1).reliable());
    pub_health_ = create_publisher<std_msgs::msg::Bool>("health/motor", rclcpp::QoS(1).reliable());
    publish_brake(true);
    pub_health_->publish(std_msgs::msg::Bool{});  // Not ready until initialization finishes.

    if (!serial_.open(port_, baud_)) {
        request_gpio_brake();
        RCLCPP_ERROR(this->get_logger(),
            "RS485 시리얼 포트 열기/잠금 실패: %s (baud=%d)", port_.c_str(), baud_);
        throw std::runtime_error("Failed to open RS485 serial port: " + port_);
    }
    RCLCPP_INFO(this->get_logger(), "RS485 포트 열림: %s @ %d bps", port_.c_str(), baud_);

    // Let the FT232/tty configuration settle before the first setup frame.
    // This runs once at node startup, never after an ordinary holding brake.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    if (!init_motors()) {
        request_gpio_brake();
        RCLCPP_ERROR(this->get_logger(), "모터 드라이버 초기화 실패");
        stop_all_motors();
        throw std::runtime_error("Motor driver initialization failed");
    }

    // Accept new targets while a serial transaction is waiting for an ACK.
    input_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions input_options;
    input_options.callback_group = input_group_;
    if (require_gpio_) {
        sub_gpio_permit_ = create_subscription<std_msgs::msg::Bool>(
            "gpio/drive_allowed", qos_reliable,
            [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
                std::lock_guard<std::mutex> lock(state_mutex_);
                const auto now = std::chrono::steady_clock::now();
                if (gpio_deadline_ != SteadyTime{} && now >= gpio_deadline_) {
                    // A restarted GPIO process must not mistake reconnection for initial startup.
                    wait_for_hold_ = true;
                    request_gpio_brake();
                }
                if (!msg->data) wait_for_hold_ = false;
                // Latch the release edge even when a hold and release arrive in one bus tick.
                if (msg->data && !gpio_permitted_) pending_release_ = now;
                if (!msg->data || !gpio_permits_motion(now)) {
                    // A new permit cannot replay a target received with the brake applied.
                    target_speeds_ = {};
                    stop_requested_ = true;
                }
                gpio_permitted_ = msg->data;
                gpio_deadline_ = now + std::chrono::milliseconds(500);
            }, input_options);
    }
    sub_cmd_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(1).reliable(),
        std::bind(&MobileRS485Node::cmd_vel_callback, this, std::placeholders::_1), input_options);

    // init 완료 후 watchdog 타이머 리셋 (init 시간만큼 경과하여 즉시 watchdog 발동 방지)
    last_cmd_vel_time_ = steady_clock_.now();
    profile_time_ = std::chrono::steady_clock::now();
    feedback_deadlines_.fill(profile_time_ + std::chrono::milliseconds(FEEDBACK_TIMEOUT_MS));

    // Yield to other callbacks between frames. This wake-up fits inside the
    // inter-frame gap and does not set the speed or RPM sampling period.
    cmd_timer_ = create_wall_timer(std::chrono::milliseconds(2), [this] {
        bus_tick();
        cmd_timer_->reset();
    });
    servo_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    srv_servo_control_ = create_service<ist_drive_interfaces::srv::ServoControl>(
        "cmd/servo_control", std::bind(&MobileRS485Node::server_servo_control, this,
                                     std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, servo_group_);
    if (!require_gpio_) publish_brake(false);
    next_feedback_ = std::chrono::steady_clock::now();
    next_alarm_ = next_feedback_;
    next_diagnostic_ = next_feedback_ + std::chrono::milliseconds(625);
    health_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] {
        std::lock_guard<std::mutex> owner(bus_mutex_);
        publish_health();
    });

    RCLCPP_INFO(this->get_logger(),
        "BL80R ACC/DEC=%d/%d ms, profile accel=%.2f decel=%.2f reverse=%.2f stop=%.2f m/s², "
        "jerk=%.2f m/s³, request_interval_ms=%d, motor_recovery_ms=%d, feedback target=%dms",
        accel_time_ms_, decel_time_ms_, limits_.accel, limits_.decel, limits_.reverse_decel,
        limits_.stop_decel, limits_.jerk, request_interval_ms(), motor_recovery_ms(), feedback_period_ms_);
}

MobileRS485Node::~MobileRS485Node()
{
    bool expected = false;
    if (!stopped_.compare_exchange_strong(expected, true)) return;

    try {
        publish_brake(true);
        stop_all_motors();
    } catch (...) {}

    serial_.close();
}

void MobileRS485Node::load_parameters()
{
    port_ = declare_parameter<std::string>("port", "/dev/ttyRS485");
    baud_ = declare_parameter<int>("baud", 19200);
    const auto ids = declare_parameter<std::vector<int64_t>>("motor_addresses", {1, 2, 3, 4});
    const auto reverse = declare_parameter<std::vector<bool>>("reverse_install", {false, true, false, true});
    if (ids.size() != 4 || reverse.size() != 4)
        throw std::invalid_argument("motor_addresses and reverse_install require FL, FR, RL, RR");
    for (size_t i = 0; i < ids.size(); ++i) {
        if (ids[i] < 1 || ids[i] > 7 || std::count(ids.begin(), ids.end(), ids[i]) != 1)
            throw std::invalid_argument("motor_addresses must be unique Modbus BL80R DIP-switch IDs in [1, 7]");
        slave_addrs_[i] = static_cast<uint8_t>(ids[i]);
        reverse_install_[i] = reverse[i];
    }
    gear_ratio_ = declare_parameter<int>("gear_ratio", 20);
    wheel_radius_ = declare_parameter<double>("wheel_radius", 0.1015);
    track_width_ = declare_parameter<double>("track_width", 0.83);
    rcl_interfaces::msg::ParameterDescriptor minimum;
    minimum.read_only = true;
    minimum.description = "Motor RPM for stop threshold and reversal. Below 50 is experimental.";
    const auto min_rpm = declare_parameter<int64_t>("min_motor_rpm", MIN_MOTOR_RPM, minimum);
    if (min_rpm < 1 || min_rpm > MIN_MOTOR_RPM)
        throw std::invalid_argument("min_motor_rpm must be in [1, 50]");
    min_motor_rpm_ = static_cast<uint16_t>(min_rpm);
    if (min_motor_rpm_ < MIN_MOTOR_RPM)
        RCLCPP_WARN(get_logger(), "min_motor_rpm=%u is below the documented BL80R minimum of 50 RPM",
                    static_cast<unsigned>(min_motor_rpm_));
    max_motor_rpm_ = declare_parameter<int>("max_motor_rpm", 3000);
    minimum.description = "Prevent the inner wheels from stopping or reversing during moving turns.";
    const bool turn_enabled = declare_parameter<bool>("turn_min_rpm_enabled", true, minimum);
    minimum.description = "Minimum inner motor RPM during forward and reverse turns.";
    const auto turn_rpm = declare_parameter<int64_t>("turn_min_rpm", MIN_MOTOR_RPM, minimum);
    if (turn_rpm < min_motor_rpm_ || turn_rpm > max_motor_rpm_)
        throw std::invalid_argument("turn_min_rpm must be in [min_motor_rpm, max_motor_rpm]");
    turn_min_rpm_ = turn_enabled ? static_cast<uint16_t>(turn_rpm) : 0;
    minimum.description = "Wheel speed saturation: 0 preserves curvature, 1 prioritizes yaw.";
    turn_priority_ = declare_parameter<double>("turn_priority", 0.0, minimum);
    if (!std::isfinite(turn_priority_) || turn_priority_ < 0 || turn_priority_ > 1)
        throw std::invalid_argument("turn_priority must be in [0, 1]");
    pole_pairs_ = declare_parameter<int>("pole_pairs", 4);
    // BL80R has no documented current-limit register: reject legacy overrides.
    if (get_node_parameters_interface()->get_parameter_overrides().count("current_limit_a"))
        throw std::invalid_argument("BL80R current limit is set by P-sv, not current_limit_a");
    external_brake_enabled_ = declare_parameter<bool>("external_brake_enabled", false);
    brk_active_level_ = declare_parameter<int>("brk_active_level", 0);
    response_timeout_ms_ = declare_parameter<int>("response_timeout_ms", 100);
    if ((baud_ != 9600 && baud_ != 19200) ||
        (brk_active_level_ != 0 && brk_active_level_ != 1) ||
        response_timeout_ms_ < 30 || response_timeout_ms_ > 1000)
        throw std::invalid_argument("Invalid BL80R baud, BRK level or response timeout");
    // Parameter services and bus callbacks share the mutually exclusive default group.
    rcl_interfaces::msg::ParameterDescriptor interval;
    interval.description = "Minimum time between request starts [ms]. Frame gap and motor recovery still apply.";
    interval.integer_range.resize(1);
    interval.integer_range[0].from_value = 0;
    interval.integer_range[0].to_value = 40;
    interval.integer_range[0].step = 1;
    declare_parameter<int>("request_interval_ms", FIXED_REQUEST_INTERVAL_MS, interval);
    interval.description = "Minimum delay from write completion to the next request to that drive (ms).";
    declare_parameter<int>("motor_recovery_ms", 40, interval);
    accel_time_ms_ = declare_parameter<int>("accel_time_ms", 50);
    decel_time_ms_ = declare_parameter<int>("decel_time_ms", 50);
    feedback_period_ms_ = declare_parameter<int>("feedback_period_ms", 200);
    cmd_timeout_ms_ = declare_parameter<int>("cmd_timeout_ms", 1000);
    stop_confirm_ms_ = declare_parameter<int>("stop_confirm_ms", 40);
    if (!std::isfinite(track_width_) || track_width_ <= 0 || pole_pairs_ < 1 || pole_pairs_ > 15 ||
        stop_confirm_ms_ < 0 || stop_confirm_ms_ > 200 || feedback_period_ms_ < MIN_FEEDBACK_PERIOD_MS)
        throw std::invalid_argument("Invalid drive geometry, timing or pole pair setting");
    if (accel_time_ms_ < 0 || accel_time_ms_ > 10000 || decel_time_ms_ < 0 || decel_time_ms_ > 10000)
        throw std::invalid_argument("accel_time_ms/decel_time_ms must be in BL80R range [0, 10000] ms");
    if (gear_ratio_ <= 0 || !std::isfinite(wheel_radius_) || wheel_radius_ <= 0 ||
        max_motor_rpm_ < 500 || max_motor_rpm_ > 65535 || cmd_timeout_ms_ <= 0)
        throw std::invalid_argument("Invalid motor geometry, speed limit or watchdog");
    const double meters_per_rev = 2.0 * std::acos(-1.0) * wheel_radius_;
    motor_rpm_per_mps_ = 60.0 * gear_ratio_ / meters_per_rev;
    if (!std::isfinite(motor_rpm_per_mps_) || motor_rpm_per_mps_ <= 0)
        throw std::invalid_argument("Invalid wheel to motor speed conversion");
    // Convert legacy wheel RPM/s settings once. All profile calculations use SI units.
    const auto& overrides = get_node_parameters_interface()->get_parameter_overrides();
    auto rate = [&](const char* name, const char* legacy, double fallback) {
        if (overrides.count(legacy)) {
            if (overrides.count(name))
                throw std::invalid_argument(std::string("Use only ") + name + " instead of " + legacy);
            fallback = overrides.at(legacy).get<double>() * meters_per_rev / 60.0;
            RCLCPP_WARN(get_logger(), "%s is deprecated. Use %s=%.4f m/s²", legacy, name, fallback);
        }
        return declare_parameter<double>(name, fallback);
    };
    limits_.accel = rate("profile_accel_mps2", "profile_accel_rpm_s", 1.33);
    limits_.decel = rate("profile_decel_mps2", "profile_decel_rpm_s", limits_.accel);
    limits_.stop_decel = rate("profile_stop_decel_mps2", "profile_stop_decel_rpm_s", 1.59);
    limits_.stop_speed = min_motor_rpm_ / motor_rpm_per_mps_;
    limits_.reverse_decel = declare_parameter<double>("profile_reverse_decel_mps2", limits_.decel);
    limits_.jerk = declare_parameter<double>("profile_jerk_mps3", 30.0);
    const auto positive = [](double x) { return std::isfinite(x) && x > 0; };
    const bool driver_only = limits_.accel == 0 && limits_.decel == 0;
    if (!driver_only && (!positive(limits_.accel) || !positive(limits_.decel)))
        throw std::invalid_argument("Set both running rates positive or both zero for driver-only operation");
    if (!positive(limits_.stop_decel) || !positive(limits_.jerk) ||
        !(positive(limits_.reverse_decel) || (driver_only && limits_.reverse_decel == 0)))
        throw std::invalid_argument("Invalid stop/reverse deceleration or jerk");
    rcl_interfaces::msg::ParameterDescriptor approach;
    approach.read_only = true;
    const auto approach_rpm = declare_parameter<int64_t>("profile_stop_approach_rpm", 0, approach);
    limits_.stop_approach_decel = declare_parameter<double>("profile_stop_approach_decel_mps2", 0.25, approach);
    if (approach_rpm != 0 && (approach_rpm <= min_motor_rpm_ || approach_rpm > max_motor_rpm_))
        throw std::invalid_argument("profile_stop_approach_rpm must be 0 or in (min_motor_rpm, max_motor_rpm]");
    if (!positive(limits_.stop_approach_decel))
        throw std::invalid_argument("profile_stop_approach_decel_mps2 must be finite and positive");
    limits_.stop_approach_speed = approach_rpm / motor_rpm_per_mps_;
    if (approach_rpm != 0)
        RCLCPP_INFO(get_logger(), "Normal stop approach: %d motor RPM, %.3f m/s²",
                    static_cast<int>(approach_rpm), limits_.stop_approach_decel);
    last_direction_.fill(DIR_STOP);

    RCLCPP_INFO(this->get_logger(),
        "파라미터: port=%s baud=%d addrs=[%d,%d,%d,%d] gear=%d r=%.4fm track=%.3f",
        port_.c_str(), baud_,
        slave_addrs_[0], slave_addrs_[1], slave_addrs_[2], slave_addrs_[3],
        gear_ratio_, wheel_radius_, track_width_);
}

bool MobileRS485Node::init_motors()
{
    // A skipped drive must never look like a running wheel to the stop/retry logic.
    last_direction_.fill(DIR_STOP);
    // Stop every drive before touching persistent setup registers (manual p.4).
    std::array<bool, 4> stopped{};
    for (size_t i = 0; i < slave_addrs_.size(); ++i) {
        stopped[i] = modbus_write(slave_addrs_[i], REG_DIRECTION, DIR_STOP);
    }
    // A relaunch may repeat STOP, but must never re-arm after a motor fault.
    if (motor_fault_.latched())
        throw std::runtime_error("모터 고장 기록으로 주행 차단 — 원인 점검 후 호스트 재부팅 필요");
    for (size_t i = 0; i < slave_addrs_.size(); ++i) {
        motor_initialized_[i] = stopped[i] && init_motor(i);
        if (!motor_initialized_[i])
            RCLCPP_INFO(get_logger(), "모터 addr=%u 초기화 미완료 — 사용 대상에서 제외", slave_addrs_[i]);
    }
    motor_enabled_ = motor_initialized_;
    const auto count = std::count(motor_initialized_.begin(), motor_initialized_.end(), true);
    RCLCPP_INFO(get_logger(), "BL80R setup complete: %zu/4 motors; set P-sv manually and ACC/DEC to zero",
                static_cast<size_t>(count));
    return count > 0 && !motor_alarm_active_;
}

bool MobileRS485Node::init_motor(size_t i)
{
    const auto addr = slave_addrs_[i];
    // Actual standstill, not just a STOP echo. The external BRK request is already true.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    bool stationary = false;
    while (std::chrono::steady_clock::now() < deadline) {
        uint16_t rpm = 0;
        stationary = modbus_read(addr, REG_FEEDBACK_SPEED, rpm) && rpm == 0;
        if (stationary) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (!stationary) return false;
    // Avoid rewriting EEPROM values on every startup. Always read back a change.
    const auto setting = [&](uint16_t reg, uint16_t desired) {
        uint16_t actual = 0;
        if (!modbus_read(addr, reg, actual)) return false;
        if (actual == desired) return true;
        if (!modbus_write(addr, reg, desired)) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        return modbus_read(addr, reg, actual) && actual == desired;
    };
    if (!setting(REG_STOP_MODE, 1) || // 1=brake in BOTH read/write tables.
        !setting(REG_CONTROL_MODE, external_brake_enabled_ ? 0 : 2) ||
        !setting(REG_BRK_LEVEL, brk_active_level_) ||
        !setting(REG_RUN_MODE, 0) ||
        !setting(REG_LOOP_MODE, 0) || // BL80R: 0=closed loop, opposite to BL40R.
        !setting(REG_SPEED_MODE, 1) ||
        !setting(REG_POLE_PAIRS, pole_pairs_) ||
        !setting(REG_MAX_SPEED, max_motor_rpm_) ||
        !setting(REG_ACCEL_TIME, accel_time_ms_) ||
        !setting(REG_DECEL_TIME, decel_time_ms_) ||
        !setting(REG_REVERSING_MODE, 1) || // software profile handles reversal.
        !setting(REG_FEEDBACK_RATIO, 10)) { // ratio=1.0: feedback is motor-shaft RPM.
        return false;
    }
    // Speed=0 is outside the documented 50..max range. STOP is the zero command.
    if (!modbus_write(addr, REG_DIRECTION, DIR_STOP)) return false;
    last_direction_[i] = DIR_STOP;
    last_speed_[i] = 0;
    // Read firmware once after setup; the manual defines no version encoding.
    {
        uint16_t value = 0;
        std_msgs::msg::String info;
        const bool ok = modbus_read(addr, REG_FIRMWARE, value);
        info.data = "startup addr=" + std::to_string(addr) + " firmware_raw=" +
            (ok ? std::to_string(value) : "unavailable");
        pub_motor_info_->publish(info);
        if (ok) RCLCPP_INFO(get_logger(), "%s", info.data.c_str());
        else RCLCPP_WARN(get_logger(), "%s", info.data.c_str());
    }
    // Last startup gate, before accepting cmd_vel or releasing the BRK request.
    // STOP may reset a drive alarm (manual p.4); this checks the current alarm,
    // not an alarm history from before startup.
    uint16_t code = 0;
    if (!modbus_read(addr, REG_ALARM_CODE, code)) return false;
    if (code == 0) return true;
    // A responding drive reporting an alarm cannot be treated as an absent drive.
    motor_alarm_active_ = true;
    latch_motor_fault();
    RCLCPP_ERROR(get_logger(), "Startup alarm addr=%u code=0x%04X: brake held", addr, code);
    return false;
}

bool MobileRS485Node::gpio_permits_motion(SteadyTime now) const
{
    return !require_gpio_ || (!wait_for_hold_ && gpio_permitted_ && now < gpio_deadline_ &&
                              pending_release_ == SteadyTime{});
}

bool MobileRS485Node::drive_blocked()
{
    return !gpio_permits_motion(std::chrono::steady_clock::now()) ||
        (steady_clock_.now() - last_cmd_vel_time_).nanoseconds() / 1000000LL > cmd_timeout_ms_;
}

void MobileRS485Node::cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) {
        RCLCPP_ERROR(get_logger(), "Invalid non-finite velocity command; stopping all wheels");
        target_speeds_ = {};
        stop_requested_ = true;
        zero_command_since_ = now - std::chrono::milliseconds(stop_confirm_ms_);
        last_cmd_vel_time_ = steady_clock_.now() - rclcpp::Duration::from_seconds(cmd_timeout_ms_ / 1000.0 + 1.0);
        wait_for_hold_ = require_gpio_;
        publish_health(true);  // force_error never takes state_mutex_ again.
        return;
    }
    received_cmd_vel_ = true;
    if (!gpio_permits_motion(now) || motor_alarm_active_ || stopped_) {
        target_speeds_ = {};
        stop_requested_ = true;
        last_cmd_vel_time_ = steady_clock_.now();
        return;
    }
    const double vx = msg->linear.x, wz = msg->angular.z;
    const bool zero = vx == 0.0 && wz == 0.0;
    if (zero && (!stop_requested_ || zero_command_since_ == SteadyTime{})) zero_command_since_ = now;
    if (!zero) zero_command_since_ = SteadyTime{};
    stop_requested_ = zero;
    target_speeds_ = differential_speeds(vx, wz, track_width_, max_motor_rpm_ / motor_rpm_per_mps_,
                                         turn_priority_);
    turn_min_active_ = turn_min_rpm_ > 0 &&
        keep_inner_moving(target_speeds_, vx, wz, motor_rpm_per_mps_, min_motor_rpm_, turn_min_rpm_);
    for (size_t i = 0; i < 4; ++i)
        if (!motor_enabled_[i]) target_speeds_[i] = 0;
    last_cmd_vel_time_ = steady_clock_.now();
}

void MobileRS485Node::publish_brake(bool engaged)
{
    if (!rclcpp::ok(get_node_base_interface()->get_context())) return;
    std_msgs::msg::Bool msg;
    msg.data = engaged; // logical request, not the electrical GPIO level.
    pub_motor_brake_->publish(msg);
}

void MobileRS485Node::request_gpio_brake()
{
    if (!rclcpp::ok(get_node_base_interface()->get_context())) return;
    std_msgs::msg::Bool hold;
    hold.data = true;
    pub_gpio_brake_->publish(hold);
}

void MobileRS485Node::publish_health(bool force_error)
{
    if (!rclcpp::ok(get_node_base_interface()->get_context())) return;
    std_msgs::msg::Bool message;
    message.data = false;
    bool waiting_for_startup = false;
    bool all_disabled = false;
    if (!force_error && !stopped_ && !rs485_failed_ && !motor_alarm_active_) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        waiting_for_startup = require_gpio_ && (gpio_deadline_ == SteadyTime{} || !received_cmd_vel_);
        // A healthy GPIO can report "braked". Only a missing report is a communication fault.
        message.data = !waiting_for_startup &&
            (!require_gpio_ || (!wait_for_hold_ && std::chrono::steady_clock::now() < gpio_deadline_)) &&
            (steady_clock_.now() - last_cmd_vel_time_).nanoseconds() / 1000000LL <= cmd_timeout_ms_;
        all_disabled = std::none_of(motor_enabled_.begin(), motor_enabled_.end(), [](bool x) { return x; });
    }
    publish_brake(!message.data || all_disabled);
    // Only the GPIO interlock can release automatically, and only at initial startup.
    if (!message.data && !waiting_for_startup) request_gpio_brake();
    pub_health_->publish(message);
}

void MobileRS485Node::server_servo_control(
    const std::shared_ptr<ist_drive_interfaces::srv::ServoControl::Request> req,
    std::shared_ptr<ist_drive_interfaces::srv::ServoControl::Response> res)
{
    if (req->node_id > 4) {
        res->success = false;
        res->message = "Invalid node_id: expected 0 (all), 1 FL, 2 FR, 3 RL, 4 RR";
        return;
    }
    if (req->node_id != 0 && !motor_initialized_[req->node_id - 1]) {
        res->success = false;
        res->message = "Motor was not initialized; restart after connecting it";
        return;
    }
    // This service has its own mutually exclusive group. Announce a disable
    // before waiting for bus ownership so a long batch can yield after a frame.
    disable_pending_.store(!req->mode);
    std::lock_guard<std::mutex> owner(bus_mutex_);
    disable_pending_.store(false);
    if (req->mode && (motor_alarm_active_ || rs485_failed_ || stopped_)) {
        res->success = false;
        res->message = "Motor/communication fault. Inspect and reboot the host.";
        return;
    }
    std::array<bool, 4> selection{};
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        for (size_t i = 0; i < 4; ++i) {
            if (!motor_initialized_[i]) continue;
            if (req->node_id != 0 && req->node_id != i + 1) continue;
            selection[i] = true;
            motor_enabled_[i] = false;
            target_speeds_[i] = 0;
        }
    }
    if (!req->mode && req->node_id == 0) publish_brake(true);
    // Enable also starts stopped: never replay a target from before disable.
    if (!stop_selected_motors_brake(selection)) {
        handle_rs485_failure("ServoControl stop failed");
        res->success = false;
        res->message = "Motor stop command was not acknowledged";
        return;
    }
    if (all_stops_confirmed()) speed_batch_unconfirmed_ = false;
    bool all_disabled;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        for (size_t i = 0; i < 4; ++i) {
            if (selection[i]) motor_enabled_[i] = req->mode;
        }
        all_disabled = std::none_of(motor_enabled_.begin(), motor_enabled_.end(), [](bool x) { return x; });
    }
    if (!motor_alarm_active_ && !rs485_failed_) publish_brake(all_disabled);
    res->success = true;
    res->message = "Motor control updated for node_id=" + std::to_string(req->node_id);
}

void MobileRS485Node::bus_tick()
{
    using namespace std::chrono;
    std::unique_lock<std::mutex> owner(bus_mutex_, std::try_to_lock);
    if (!owner || disable_pending_) return;
    if (stopped_) {
        // A USB/bus interruption may also lose the first brake request.
        if (speed_batch_unconfirmed_ || !all_stops_confirmed()) stop_all_motors();
        return;
    }

    const auto now = steady_clock::now();
    bool zero, blocked;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        zero = stop_requested_;
        blocked = drive_blocked();
    }
    const bool priority = (zero && !previous_stop_) ||
        ((blocked || motor_alarm_active_) && (speed_batch_unconfirmed_ || !all_stops_confirmed()));
    if (!priority && !check_feedback_deadlines(now)) return;

    // Reserve two read opportunities per four SPEED writes even when the bus
    // is slow. Give the slot back after a timeout or as soon as a stop arrives.
    constexpr auto command_period = milliseconds(100);
    constexpr auto idle_period = milliseconds(20);
    constexpr auto max_slip = milliseconds(12);
    const auto poll = priority ? Poll::None : select_poll(now);
    const bool owe_poll = !zero && wrote_commands_ && poll != Poll::None &&
        ((polls_since_write_ < 2 && now < last_speed_batch_ + command_period) ||
         (poll == Poll::Rpm && now < next_command_ + max_slip));
    if (priority || (now >= next_command_ && !owe_poll)) {
        previous_stop_ = zero;
        const auto before = transactions_;
        send_commands();
        if (stopped_ || disable_pending_) return;
        brake_for_latest_stop();
        const bool wrote = transactions_ != before;
        const bool active = wrote && !all_stops_confirmed();
        // Anchor to start times. Never replay missed slots after a timeout.
        const auto start = active && wrote_commands_ && !priority
            ? std::max(next_command_, now - max_slip) : now;
        next_command_ = start + (active ? command_period : idle_period);
        wrote_commands_ = active;
        polls_since_write_ = rpm_since_write_ = 0;
        if (wrote || priority || stopped_) return;
    }

    if (disable_pending_ || poll == Poll::None) return;
    // Defer long waits to the next tick. Recheck the inputs at the frame
    // boundary, including a stop received during the inter-frame gap.
    const auto wheel = poll == Poll::Rpm ? next_feedback_wheel() :
        (poll == Poll::Alarm ? alarm_index_ : diagnostic_index_ / 2);
    const auto interval = request_interval_ms();
    const auto ready = request_ready_at(wheel, interval);
    if (ready > now + milliseconds(FRAME_GAP_MS)) return;
    if (zero && wrote_commands_ && now + std::max(idle_period, milliseconds(interval)) > next_command_)
        return;
    std::this_thread::sleep_until(ready);
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (disable_pending_ || (stop_requested_ && !zero) || (!blocked && drive_blocked())) return;
    }
    switch (poll) {
        case Poll::Rpm:
            publish_feedback();
            ++rpm_since_write_;
            break;
        case Poll::Alarm:
            poll_alarm();
            break;
        case Poll::Diagnostic:
            next_diagnostic_ = std::max(next_diagnostic_ + milliseconds(625), now + milliseconds(300));
            publish_diagnostic();
            break;
        case Poll::None:
            return;
    }
    ++polls_since_write_;
}

size_t MobileRS485Node::next_feedback_wheel() const
{
    // init_motors requires at least one drive. The cursor always points to
    // an initialized drive or to zero at the start of a round.
    size_t i = feedback_index_;
    while (!motor_initialized_[i]) ++i;
    return i;
}

MobileRS485Node::Poll MobileRS485Node::select_poll(SteadyTime now) const
{
    using namespace std::chrono;
    // Avoid sleeping on a recently written address if another poll is ready.
    const auto ready = [&](size_t i) {
        return request_ready_at(i, request_interval_ms()) <= now + milliseconds(FRAME_GAP_MS);
    };
    const bool alarm = now >= next_alarm_;
    const bool diagnostic = now >= next_diagnostic_;
    const auto wheel = next_feedback_wheel();
    // Allow an early start within a write slot, without shortening the minimum
    // round interval or advancing the long-term 200 ms schedule.
    const auto lookahead = wrote_commands_ ? milliseconds(30) : milliseconds(0);
    const bool rpm = (!wrote_commands_ || rpm_since_write_ < 2) &&
        (feedback_index_ || (now + lookahead >= next_feedback_ &&
          now >= feedback_round_start_ + milliseconds(MIN_FEEDBACK_PERIOD_MS)));

    // Bound deferral of housekeeping, including when a busy bus continually
    // writes the same address. Never defer a drive near its feedback deadline.
    if (rpm && !all_stops_confirmed() && feedback_deadlines_[wheel] < now + milliseconds(600))
        return Poll::Rpm;
    const auto alarm_due = next_alarm_ + milliseconds(100);
    const auto diagnostic_due = next_diagnostic_ + milliseconds(150);
    if (now >= std::min(alarm_due, diagnostic_due)) {
        const bool alarm_first = alarm_due <= diagnostic_due;
        const auto address = alarm_first ? alarm_index_ : diagnostic_index_ / 2;
        // Spend the first read on RPM while the overdue drive recovers.
        // The second opportunity remains available for the overdue read.
        if (wrote_commands_ && !polls_since_write_ && rpm && ready(wheel) && !ready(address))
            return Poll::Rpm;
        return alarm_first ? Poll::Alarm : Poll::Diagnostic;
    }
    if (rpm && ready(wheel)) return Poll::Rpm;
    if (alarm && ready(alarm_index_)) return Poll::Alarm;
    if (diagnostic && ready(diagnostic_index_ / 2)) return Poll::Diagnostic;
    if (rpm && wrote_commands_ && polls_since_write_ < 2 && now >= next_command_) return Poll::Rpm;
    return Poll::None;
}

void MobileRS485Node::send_commands()
{
    if (stopped_) return;

    WheelSpeeds target_speeds{};
    std::array<bool, 4> motor_enabled{};
    bool turn_min_active = false;
    bool watchdog_expired = false;
    bool gpio_blocked = false;

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        gpio_blocked = !gpio_permits_motion(std::chrono::steady_clock::now());
        target_speeds = target_speeds_;
        turn_min_active = turn_min_active_;
        motor_enabled = motor_enabled_;
        for (size_t i = 0; i < 4; ++i)
            if (!motor_enabled[i] || std::abs(target_speeds[i]) * motor_rpm_per_mps_ < min_motor_rpm_)
                target_speeds[i] = 0;
        auto elapsed_ms = (steady_clock_.now() - last_cmd_vel_time_).nanoseconds() / 1000000LL;
        if (elapsed_ms > cmd_timeout_ms_) {
            watchdog_expired = true;
            wait_for_hold_ = require_gpio_;
            target_speeds_ = {};
        } else {
            cmd_watchdog_expired_.store(false);
        }
    }

    if (watchdog_expired && !cmd_watchdog_expired_.exchange(true)) {
        publish_health(true);
        std_msgs::msg::String err;
        err.data = "cmd_vel 명령 타임아웃 — 바퀴 구동 차단";
        pub_motor_info_->publish(err);
    }

    if (motor_alarm_active_ || watchdog_expired || gpio_blocked) {
        motion_ = {};
        profile_time_ = std::chrono::steady_clock::now();
        if (speed_batch_unconfirmed_ || !all_stops_confirmed()) stop_all_motors();
        return;
    }

    using namespace std::chrono;
    if (brake_for_latest_stop()) return;
    const bool normal_stop_requested = target_speeds == WheelSpeeds{};
    const auto now = steady_clock::now();
    auto profiled = advance_profile(motion_, target_speeds, limits_, normal_stop_requested,
                                    duration<double>(now - profile_time_).count());
    profile_time_ = now;

    // A shared ramp reaches the outer wheel's start speed first. Release both sides together.
    const bool start_together = turn_min_active &&
        std::any_of(profiled.begin(), profiled.end(), [this](const WheelMotion& wheel) {
            return std::abs(wheel.speed) * motor_rpm_per_mps_ >= min_motor_rpm_;
        });
    std::array<uint16_t, 4> speeds{}, directions{};
    bool changed = false;
    for (size_t i = 0; i < 4; ++i) {
        if (!motor_enabled[i]) profiled[i] = {};
        const auto command = drive_command(profiled[i].speed * motor_rpm_per_mps_,
                                           target_speeds[i] * motor_rpm_per_mps_,
                                           reverse_install_[i], last_direction_[i], min_motor_rpm_, start_together);
        speeds[i] = command.speed;
        directions[i] = command.direction;
        // Continue from the low speed actually sent across a direction change.
        if (last_direction_[i] != DIR_STOP && speeds[i] && directions[i] != last_direction_[i])
            profiled[i].speed = std::copysign(speeds[i] / motor_rpm_per_mps_, target_speeds[i]);
        changed |= directions[i] != last_direction_[i] || direction_unconfirmed_[i];
    }
    if (changed || speed_batch_unconfirmed_ || speeds != last_speed_ ||
        now - last_speed_batch_ >= milliseconds(500)) {
        const int interval_ms = request_interval_ms();
        std::array<bool, 4> acknowledged{};
        // A new neutral command abandons this target, not the deceleration ramp.
        // Retain acknowledged changes below so a partial batch is never replayed.
        const auto interrupted = [this, normal_stop_requested](bool verifying_speed = false) {
            bool blocked, neutral;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                blocked = drive_blocked();
                neutral = stop_requested_ && !normal_stop_requested && !verifying_speed;
            }
            if (blocked) { stop_all_motors(); return true; }
            if (!disable_pending_ && !neutral) return false;
            speed_batch_unconfirmed_ = true;
            return true;
        };
        const auto cancel_before_frame = [&](size_t i, bool verifying_speed = false) {
            const auto ready = request_ready_at(i, interval_ms);
            // No stale SPEED or RUN after a stop during a same-drive wait.
            while (steady_clock::now() < ready) {
                if (interrupted(verifying_speed)) return true;
                std::this_thread::sleep_until(std::min(ready, steady_clock::now() + milliseconds(FRAME_GAP_MS)));
            }
            return interrupted(verifying_speed);
        };
        // Write the next RPM pair first so its recovery overlaps the other
        // two writes. Keep SPEED-before-RUN and the original transition order.
        // At short recovery times leave the order fixed for even write spacing.
        const bool rotate = !changed && !normal_stop_requested && !speed_batch_unconfirmed_ &&
            motor_recovery_ms() > std::max(20, interval_ms);
        const size_t first = rotate ? next_feedback_wheel() : 0;
        for (size_t offset = 0; offset < speeds.size(); ++offset) {
            const size_t i = (first + offset) % speeds.size();
            if (!motor_initialized_[i]) continue;
            if (speeds[i] == 0) {
                if (interrupted()) return;
                acknowledged[i] = (last_direction_[i] == DIR_STOP && !direction_unconfirmed_[i]) ||
                                  write_direction(i, DIR_STOP, interval_ms);
                if (!acknowledged[i]) {
                    handle_rs485_failure("STOP failed addr=" + std::to_string(slave_addrs_[i]));
                    return;
                }
                last_speed_[i] = 0;
                motion_[i] = {};
            } else {
                if (cancel_before_frame(i)) return;
                acknowledged[i] = modbus_write(slave_addrs_[i], REG_SPEED, speeds[i], interval_ms);
                if (acknowledged[i] && last_direction_[i] != DIR_STOP) {
                    last_speed_[i] = speeds[i];
                    motion_[i] = directions[i] == last_direction_[i] ? profiled[i] :
                        WheelMotion{std::copysign(speeds[i] / motor_rpm_per_mps_, motion_[i].speed), 0};
                }
                // A sub-50 RPM write includes a mandatory register check. Finish
                // it before a normal ramp to zero, but yield to a safety stop.
                if (speeds[i] < MIN_MOTOR_RPM) {
                    if (acknowledged[i] && cancel_before_frame(i, true)) return;
                    uint16_t stored = 0;
                    if (!acknowledged[i] || !modbus_read(slave_addrs_[i], REG_SPEED, stored, interval_ms) ||
                        stored != speeds[i]) {
                        handle_rs485_failure("BL80R 저속 설정 확인 실패 addr=" + std::to_string(slave_addrs_[i]));
                        return;
                    }
                }
            }
        }
        // A stop may have arrived while staging speeds for a parked start.
        if (brake_for_latest_stop()) return;
        speed_batch_unconfirmed_ = false;
        for (size_t i = 0; i < 4; ++i) {
            if (!motor_initialized_[i]) continue;
            bool ok = acknowledged[i];
            if (ok && speeds[i] != 0 && (directions[i] != last_direction_[i] || direction_unconfirmed_[i])) {
                if (cancel_before_frame(i)) return;
                ok = write_direction(i, directions[i], interval_ms);
                if (!ok) {
                    // The new SPEED may already be running in either direction.
                    // Farmily requests zero here. BL80R requires an acknowledged STOP.
                    if (!write_direction(i, DIR_STOP, FIXED_REQUEST_INTERVAL_MS)) {
                        handle_rs485_failure("방향 미확인 후 정지 실패 addr=" + std::to_string(slave_addrs_[i]));
                        return;
                    }
                    last_speed_[i] = 0;
                    motion_[i] = {};
                }
            }
            const double expected = ok ? speeds[i] : std::abs(target_speeds[i]) * motor_rpm_per_mps_;
            expected_motion_rpm_[i] = static_cast<float>(expected / gear_ratio_);
            if (expected_motion_rpm_[i] < 8.0f) motion_missing_since_[i] = SteadyTime{};
            if (!ok) {
                speed_batch_unconfirmed_ = true;
                profiled[i] = motion_[i];
                if (speeds[i] == 0 || normal_stop_requested ||
                    ++speed_write_failures_[i] >= SPEED_WRITE_FAIL_THRESHOLD) {
                    handle_rs485_failure("BL80R command failed addr=" + std::to_string(slave_addrs_[i]));
                    return;
                }
                continue;
            }
            speed_write_failures_[i] = 0;
            last_speed_[i] = speeds[i];
            motion_[i] = profiled[i];
        }
        last_speed_batch_ = steady_clock::now();
    }
    motion_ = profiled;
}

bool MobileRS485Node::brake_for_latest_stop()
{
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!stop_requested_ || speed_batch_unconfirmed_) return false;
        if (zero_command_since_ != SteadyTime{} &&
            std::chrono::steady_clock::now() - zero_command_since_ < std::chrono::milliseconds(stop_confirm_ms_))
            return false;
        // Individual wheels can finish braking before the profile reaches zero.
        if (std::any_of(motion_.begin(), motion_.end(), [](WheelMotion wheel) { return wheel.speed != 0; }) ||
            std::any_of(last_speed_.begin(), last_speed_.end(),
                        [](uint16_t rpm) { return rpm != 0; }))
            return false;
    }
    // Finish any outstanding STOP before parking. A new start stages fresh speeds.
    for (size_t i = 0; i < last_direction_.size(); ++i) {
        if (!motor_initialized_[i]) continue;
        if (last_direction_[i] == DIR_STOP && !direction_unconfirmed_[i]) continue;
        if (!write_direction(i, DIR_STOP, request_interval_ms())) {
            handle_rs485_failure();
            return true;
        }
    }
    motion_ = {};
    expected_motion_rpm_.fill(0.0f);
    motion_missing_since_.fill(SteadyTime{});
    profile_time_ = std::chrono::steady_clock::now();
    return true;
}

bool MobileRS485Node::all_stops_confirmed() const
{
    return std::all_of(last_direction_.begin(), last_direction_.end(), [](uint16_t d) { return d == DIR_STOP; }) &&
           std::none_of(direction_unconfirmed_.begin(), direction_unconfirmed_.end(), [](bool x) { return x; });
}

bool MobileRS485Node::write_direction(size_t wheel, uint16_t direction, int interval_ms)
{
    const auto previous = last_direction_[wheel];
    const bool ok = modbus_write(slave_addrs_[wheel], REG_DIRECTION, direction, interval_ms);
    direction_unconfirmed_[wheel] = !ok;
    if (ok) {
        last_direction_[wheel] = direction;
        // Allow a newly started/reversed drive time to move, without suppressing RPM reads.
        if (previous != direction) motion_missing_since_[wheel] = SteadyTime{};
    }
    // Keep the round-robin cursor: RPM samples already use the direction at read time.
    // Resetting it on every DIR write can indefinitely starve the later addresses.
    // A fully acknowledged STOP ends the preceding running interval. Repeated
    // intentional disable/enable must not look like a lost-feedback motion fault.
    if (all_stops_confirmed())
        feedback_deadlines_.fill(std::chrono::steady_clock::now() +
                                 std::chrono::milliseconds(FEEDBACK_TIMEOUT_MS));
    return ok;
}

bool MobileRS485Node::check_feedback_deadlines(SteadyTime now)
{
    if (!all_stops_confirmed()) {
        for (size_t i = 0; i < feedback_deadlines_.size(); ++i) {
            if (!motor_initialized_[i]) continue;
            if (now <= feedback_deadlines_[i]) continue;
            const auto overdue = std::chrono::duration_cast<std::chrono::milliseconds>(
                now - feedback_deadlines_[i]).count();
            handle_rs485_failure("모터 RPM 피드백 1500ms 초과 addr=" + std::to_string(slave_addrs_[i]) +
                " overdue_ms=" + std::to_string(overdue) +
                " bus_failures=" + std::to_string(transaction_failures_));
            return false;
        }
    }
    return true;
}

void MobileRS485Node::poll_alarm()
{
    using namespace std::chrono;
    const auto now = steady_clock::now();
    const auto i = alarm_index_;
    alarm_index_ = (alarm_index_ + 1) % 4;
    next_alarm_ = std::max(next_alarm_ + milliseconds(500), now + milliseconds(250));
    if (!motor_initialized_[i]) return;
    uint16_t code = 0;
    if (modbus_read(slave_addrs_[i], REG_ALARM_CODE, code, request_interval_ms())) {
        if (code && !motor_alarm_active_.exchange(true)) {
            latch_motor_fault();
            publish_health(true);
            RCLCPP_ERROR(get_logger(), "BL80R alarm addr=%u code=0x%04X", slave_addrs_[i], code);
            stop_all_motors();
        }
        std_msgs::msg::String info;
        info.data = "addr=" + std::to_string(slave_addrs_[i]) +
            (code ? " BL80R alarm code " + std::to_string(code) : " No Error");
        pub_motor_info_->publish(info);
    }
}

void MobileRS485Node::publish_feedback()
{
    const auto now = std::chrono::steady_clock::now();
    if (feedback_index_ == 0) {
        feedback_round_failed_ = false;
        // Keep Farmily's polling schedule, skipping missed slots on a busy bus.
        feedback_round_start_ = now;
        next_feedback_ = std::max(next_feedback_ + std::chrono::milliseconds(feedback_period_ms_),
                                  now + std::chrono::milliseconds(MIN_FEEDBACK_PERIOD_MS));
    }
    const auto i = next_feedback_wheel();
    uint16_t raw = 0;
    const bool fresh = modbus_read(slave_addrs_[i], REG_FEEDBACK_SPEED, raw, request_interval_ms());
    if (fresh) {
        const auto sampled = std::chrono::steady_clock::now();
        feedback_deadlines_[i] = sampled + std::chrono::milliseconds(FEEDBACK_TIMEOUT_MS);
        pending_feedback_[i] = raw / static_cast<float>(gear_ratio_) *
            direction_to_feedback_sign(last_direction_[i], reverse_install_[i]);
        // Check this sample against the command for this drive now, not commands
        // from the end of a multi-drive round that may span direction changes.
        const bool expected_motion = expected_motion_rpm_[i] >= 8.0f;
        if (!expected_motion || std::abs(pending_feedback_[i]) >= 1.0f) {
            motion_missing_since_[i] = SteadyTime{};
        } else {
            if (motion_missing_since_[i] == SteadyTime{}) motion_missing_since_[i] = sampled;
            if (sampled - motion_missing_since_[i] >= std::chrono::milliseconds(1000)) {
                RCLCPP_ERROR(get_logger(), "Motion mismatch addr=%u target_wheel_rpm=%.2f feedback_wheel_rpm=%.2f; stopping ALL wheels",
                    slave_addrs_[i], expected_motion_rpm_[i], pending_feedback_[i]);
                handle_rs485_failure("모터 구동 불일치 addr=" + std::to_string(slave_addrs_[i]) +
                    ": 구동 명령 중 RPM=0 지속");
                return;
            }
        }
    } else {
        feedback_round_failed_ = true;
    }
    // A failed address must not prevent later drives from being checked.
    feedback_index_ = i + 1;
    while (feedback_index_ < 4 && !motor_initialized_[feedback_index_]) ++feedback_index_;
    if (feedback_index_ < 4) return;
    feedback_index_ = 0;
    auto wheel_rpms = pending_feedback_;
    if (!feedback_round_failed_) {
        have_feedback_ = true;
        rs485_consec_fail_ = 0;  // 성공 시 카운터 초기화
        std::lock_guard<std::mutex> lock(state_mutex_);
        feedback_wheel_rpms_ = wheel_rpms;
        // Only accept a complete round begun after the latest J26 release.
        // BL80R has no valid SPEED=0 for Farmily's forward/reverse preparation.
        if (pending_release_ != SteadyTime{} && feedback_round_start_ >= pending_release_ &&
            gpio_permitted_ && !wait_for_hold_ && std::chrono::steady_clock::now() < gpio_deadline_ &&
            all_stops_confirmed() &&
            std::all_of(wheel_rpms.begin(), wheel_rpms.end(), [](float rpm) { return rpm == 0.0f; })) {
            pending_release_ = {};
            profile_time_ = std::chrono::steady_clock::now();
            RCLCPP_INFO(get_logger(), "J26 해제 후 정지 확인 완료 — 새 cmd_vel 대기");
        }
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

}

void MobileRS485Node::publish_diagnostic()
{
    if (stopped_) return;
    // Interleave 2 fields x 4 drives over five seconds. These values are for
    // diagnosis, not a synchronous state snapshot or a safety interlock.
    static constexpr uint16_t registers[] = {
        REG_BUS_VOLTAGE, REG_TEMPERATURE};
    static constexpr const char* fields[] = {
        "voltage_v", "temperature_c"};
    const auto wheel = diagnostic_index_ / 2;
    const auto field = diagnostic_index_ % 2;
    diagnostic_index_ = (diagnostic_index_ + 1) % 8;
    if (!motor_initialized_[wheel]) return;
    uint16_t raw = 0;
    const bool ok = modbus_read(slave_addrs_[wheel], registers[field], raw, request_interval_ms());
    std::ostringstream text;
    text << "diagnostic addr=" << unsigned(slave_addrs_[wheel]) << " " << fields[field] << "=";
    if (!ok) text << "unavailable"; // Do not republish a stale value as a fresh reading.
    else text << std::fixed << std::setprecision(1) << raw * 0.1;
    std_msgs::msg::String info;
    info.data = text.str();
    pub_motor_info_->publish(info);
}

bool MobileRS485Node::stop_selected_motors_brake(const std::array<bool, 4>& selection)
{
    bool all_ok = true;
    std::array<size_t, 4> order{0, 1, 2, 3};
    std::stable_sort(order.begin(), order.end(), [this](size_t a, size_t b) {
        return last_write_time_[a] < last_write_time_[b];
    });
    for (const auto i : order) {
        if (!selection[i] || !motor_initialized_[i]) continue;
        const bool ok = write_direction(i, DIR_STOP, FIXED_REQUEST_INTERVAL_MS);
        if (ok) {
            last_speed_[i] = 0;
            motion_[i] = {};
            expected_motion_rpm_[i] = 0.0f;
            motion_missing_since_[i] = SteadyTime{};
            speed_write_failures_[i] = 0;
        } else {
            speed_batch_unconfirmed_ = true;
        }
        all_ok = all_ok && ok;
    }
    profile_time_ = std::chrono::steady_clock::now();
    return all_ok;
}

void MobileRS485Node::stop_all_motors()
{
    // Clear the retry flag only after the entire STOP batch succeeds.
    if (stop_selected_motors_brake({{true, true, true, true}})) {
        speed_batch_unconfirmed_ = false;
    } else {
        handle_rs485_failure("모터 정지 명령 실패");
    }
}

float MobileRS485Node::direction_to_feedback_sign(uint16_t direction, bool is_reverse_install)
{
    if (direction == DIR_STOP) {
        return 1.0f;
    }
    return ((direction == DIR_REVERSE) != is_reverse_install) ? -1.0f : 1.0f;
}

int MobileRS485Node::request_interval_ms() const
{
    return static_cast<int>(get_parameter("request_interval_ms").as_int());
}

int MobileRS485Node::motor_recovery_ms() const
{
    return static_cast<int>(get_parameter("motor_recovery_ms").as_int());
}

MobileRS485Node::SteadyTime MobileRS485Node::request_ready_at(size_t wheel, int interval_ms) const
{
    using namespace std::chrono;
    return std::max({last_request_ + milliseconds(interval_ms),
                     last_completed_ + milliseconds(FRAME_GAP_MS),
                     last_write_time_[wheel] + milliseconds(motor_recovery_ms())});
}

bool MobileRS485Node::modbus_write(uint8_t addr, uint16_t reg, uint16_t val, int interval_ms)
{
    return transact(addr, reg, val, true, interval_ms);
}

bool MobileRS485Node::modbus_read(uint8_t addr, uint16_t reg, uint16_t& val, int interval_ms)
{
    return transact(addr, reg, val, false, interval_ms);
}

// Initialization, drive commands and feedback share the same reply validation.
bool MobileRS485Node::transact(uint8_t addr, uint16_t reg, uint16_t& val, bool write, int interval_ms)
{
    using namespace std::chrono;
    const auto it = std::find(slave_addrs_.begin(), slave_addrs_.end(), addr);
    const auto i = static_cast<size_t>(it - slave_addrs_.begin());
    // Conservative host pacing, not a BL80R-specified minimum. No hidden retries.
    if (it == slave_addrs_.end()) return false;
    std::this_thread::sleep_until(request_ready_at(i, interval_ms));
    serial_.flush_input();
    const auto frame = write ? make_write_frame(addr, reg, val) : make_read_frame(addr, reg);
    uint8_t response[8]{};
    last_request_ = steady_clock::now();
    bool ok = serial_.write_frame(frame);
    int n = ok ? serial_.read_bytes(response, write ? 8 : 7, response_timeout_ms_) : 0;
    ok = write ? (n == 8 && std::equal(frame.begin(), frame.end(), response)) :
         parse_read_response(response, static_cast<size_t>(n), addr, val);
    const auto completed = steady_clock::now();
    last_completed_ = completed;
    if (write) last_write_time_[i] = completed;
    ++transactions_;
    if (!ok) {
        ++transaction_failures_;
        if (motor_initialized_[i]) {
            RCLCPP_WARN(get_logger(), "RS485 %s failed addr=%u reg=0x%04X bytes=%d elapsed_ms=%.1f timeout_ms=%d",
                        write ? "WRITE" : "READ", addr, reg, n,
                        duration<double, std::milli>(completed - last_request_).count(), response_timeout_ms_);
        }
        std::this_thread::sleep_for(milliseconds(response_timeout_ms_));
        serial_.flush_input();
    } else if (write && (reg == REG_SPEED || reg == REG_DIRECTION)) {
        RCLCPP_DEBUG(get_logger(), "ACK steady=%.6f addr=%u reg=0x%04X value=%u",
            duration<double>(steady_clock::now().time_since_epoch()).count(), addr, reg, val);
    }
    RCLCPP_DEBUG_THROTTLE(get_logger(), steady_clock_, 10000, "RS485 stats transactions=%llu failures=%llu",
        static_cast<unsigned long long>(transactions_), static_cast<unsigned long long>(transaction_failures_));
    return ok;
}

void MobileRS485Node::latch_motor_fault()
{
    // Only confirmed faults reach here. A transient health loss, manual brake
    // or ordinary shutdown must never inhibit the next healthy launch.
    if (!motor_fault_.latch()) {
        RCLCPP_FATAL(get_logger(), "모터 고장 기록 실패 — 주행 차단 중, 재시작 전 호스트 점검 필요");
        return;
    }
    RCLCPP_ERROR(get_logger(), "모터 고장으로 제동 유지 — 원인 점검 후 호스트 재부팅 필요");
}

void MobileRS485Node::handle_rs485_failure(const std::string& reason)
{
    // 중복 호출 방지 (atomic CAS)
    bool expected = false;
    if (!rs485_failed_.compare_exchange_strong(expected, true)) return;

    // send_commands / publish_feedback 추가 실행 차단
    stopped_.store(true);
    latch_motor_fault();
    publish_health(true);  // Request braking before potentially blocking bus writes.

    RCLCPP_FATAL(this->get_logger(), "%s — RS485 제동 및 주행 차단", reason.c_str());

    std_msgs::msg::String err;
    err.data = reason;
    pub_motor_info_->publish(err);
    stop_all_motors();
}

} // namespace mobile_rs485
