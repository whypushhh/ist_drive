#pragma once

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <ist_drive_interfaces/motor_fault_latch.hpp>
#include <ist_drive_interfaces/srv/servo_control.hpp>

#include "mobile_rs485/rs485_serial.hpp"
#include "mobile_rs485/modbus_rtu.hpp"
#include "mobile_rs485/velocity_profile.hpp"

#include <array>
#include <mutex>
#include <atomic>
#include <chrono>

namespace mobile_rs485 {

class MobileRS485Node : public rclcpp::Node {
public:
    MobileRS485Node();
    ~MobileRS485Node();

private:
    // --- 파라미터 ---
    std::string port_;
    int baud_;
    // 슬레이브 주소: [FL=1, FR=2, RL=3, RR=4]
    std::array<uint8_t, 4> slave_addrs_;
    // 물리적 설치 반전 여부: true면 +RPM이 CCW, false면 +RPM이 CW
    std::array<bool, 4> reverse_install_;
    int gear_ratio_;          // 감속비 (모터 RPM / 감속비 = 휠 RPM)
    double wheel_radius_;      // 휠 반지름 [m]
    double track_width_;      // 좌우 바퀴 중심 간격 [m]
    bool external_brake_enabled_;
    int brk_active_level_;
    int response_timeout_ms_;
    uint16_t min_motor_rpm_;  // 정지 기준 및 반전 시 속도 (모터축 RPM)
    uint16_t turn_min_rpm_{}; // 전후진 회전 시 안쪽 모터 최소 RPM (0이면 비활성)
    double turn_priority_;    // 바퀴 속도 한도 초과 시 회전 우선 비율 [0, 1]
    int max_motor_rpm_;       // 모터 최대 RPM (감속 전)
    int stop_confirm_ms_;     // Minimum zero-input duration; normal brake also waits for the command ramp.
    int cmd_timeout_ms_;      // cmd_vel watchdog 타임아웃 [ms]
    int accel_time_ms_;       // BL80R 가속 시간 설정값 [ms]
    int decel_time_ms_;       // BL80R 감속 시간 설정값 [ms]
    int pole_pairs_;          // 모터 극대수
    static constexpr int MIN_FEEDBACK_PERIOD_MS = 150;
    int feedback_period_ms_;  // 피드백 읽기 주기 [ms]
    double motor_rpm_per_mps_;
    ProfileLimits limits_{};

    // --- 시리얼 포트 ---
    RS485Serial serial_;
    // One owner for the command state and serial bus. A disable can be signalled
    // while another callback is waiting for a response, without concurrent I/O.
    std::mutex bus_mutex_;
    std::atomic<bool> disable_pending_{false};

    // --- 상태 ---
    WheelSpeeds target_speeds_{};  // m/s, protected by state_mutex_.
    bool turn_min_active_{false};
    bool stop_requested_{true};  // All active Twist components are exactly zero.
    // feedback_wheel_rpms_: publish_feedback에서 갱신, rpm_array 토픽 퍼블리시용
    std::array<float, 4> feedback_wheel_rpms_{};
    bool have_feedback_{false};
    std::array<bool, 4> motor_initialized_{};  // Fixed at startup; unavailable drives are skipped.
    std::array<bool, 4> motor_enabled_{};
    // 마지막으로 전송한 direction 값 (방향전환 감지 + 피드백 부호 계산에 사용)
    std::array<uint16_t, 4> last_direction_{};
    std::array<bool, 4> direction_unconfirmed_{};
    // Elapsed time must not follow NTP/system clock changes.
    rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
    rclcpp::Time last_cmd_vel_time_;
    bool received_cmd_vel_{false};
    std::atomic<bool> cmd_watchdog_expired_{false};
    std::mutex state_mutex_;
    std::atomic<bool> stopped_{false};

    size_t alarm_index_{0}, feedback_index_{0}, diagnostic_index_{0};
    std::array<float, 4> pending_feedback_{};
    bool feedback_round_failed_{false};
    // 모터 알람(과전류/과온도 등) 발생 시 급브레이크 유지 — 치명적 고장으로 간주하여
    // SW로 자동 해제하지 않음 (재부팅/점검 전까지 래치)
    std::atomic<bool> motor_alarm_active_{false};

    // RS485 통신 끊김 감지
    // Ten failed feedback rounds latch a fault; elapsed time includes bus waits/timeouts.
    std::atomic<bool> rs485_failed_{false};
    int rs485_consec_fail_{0};
    static constexpr int RS485_FAIL_THRESHOLD = 10;
    // Farmily: latch a fault after five consecutive speed-write failures per motor.
    std::array<int, 4> speed_write_failures_{};
    static constexpr int SPEED_WRITE_FAIL_THRESHOLD = 5;

    // Signed target profile is open loop; BL80R retains its internal speed loop.
    using SteadyTime = std::chrono::steady_clock::time_point;
    // Integrated launch requires a fresh permit after GPIO has released J26.
    const bool require_gpio_;
    ist_drive_interfaces::MotorFaultLatch motor_fault_;
    bool gpio_permitted_{false};  // Protected by state_mutex_.
    bool wait_for_hold_{false};   // A stale permit cannot resume motion before a brake acknowledgement.
    SteadyTime gpio_deadline_{};
    // A brief hold/release during a bus transaction must still invalidate the previous command.
    SteadyTime pending_release_{};  // Protected by state_mutex_. Cleared by a fresh standstill round.
    std::array<uint16_t, 4> last_speed_{};
    bool speed_batch_unconfirmed_{false};
    Motion motion_{};
    SteadyTime profile_time_{};
    std::array<SteadyTime, 4> last_write_time_{};
    SteadyTime last_request_{}, last_completed_{}, last_speed_batch_{};
    SteadyTime next_command_{}, next_diagnostic_{};
    bool wrote_commands_{false}, previous_stop_{true};
    unsigned polls_since_write_{}, rpm_since_write_{};
    SteadyTime zero_command_since_{};  // Protected by state_mutex_.
    // Each RPM reply refreshes only its own drive; direction changes cannot defer reads.
    static constexpr int FEEDBACK_TIMEOUT_MS = 1500;
    std::array<SteadyTime, 4> feedback_deadlines_{};
    SteadyTime feedback_round_start_{}, next_feedback_{}, next_alarm_{};
    std::array<float, 4> expected_motion_rpm_{};
    std::array<SteadyTime, 4> motion_missing_since_{};
    uint64_t transactions_{0}, transaction_failures_{0};

    // --- ROS 인터페이스 ---
    rclcpp::CallbackGroup::SharedPtr input_group_, servo_group_;
    rclcpp::TimerBase::SharedPtr cmd_timer_;
    rclcpp::TimerBase::SharedPtr health_timer_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_gpio_permit_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_rpm_array_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_motor_info_;

    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_motor_brake_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_gpio_brake_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_health_;
    rclcpp::Service<ist_drive_interfaces::srv::ServoControl>::SharedPtr srv_servo_control_;

    // --- 내부 메서드 ---
    void publish_brake(bool engaged);
    void request_gpio_brake();
    void publish_health(bool force_error = false);
    void server_servo_control(
        const std::shared_ptr<ist_drive_interfaces::srv::ServoControl::Request> req,
        std::shared_ptr<ist_drive_interfaces::srv::ServoControl::Response> res);
    void load_parameters();
    bool init_motors();
    bool init_motor(size_t wheel);
    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg);
    bool gpio_permits_motion(SteadyTime now) const;  // Caller holds state_mutex_.
    bool drive_blocked();  // Caller holds state_mutex_.
    // Check inputs between polls. Only a command batch or one read owns a tick.
    void bus_tick();
    void send_commands();
    bool brake_for_latest_stop();
    enum class Poll { None, Rpm, Alarm, Diagnostic };
    Poll select_poll(SteadyTime now) const;
    bool check_feedback_deadlines(SteadyTime now);
    size_t next_feedback_wheel() const;
    void poll_alarm();
    // 피드백 읽기 루프: 읽기 실패 시 직전 값 유지 및 실패 카운터 증가
    void publish_feedback();
    // One voltage/temperature read per callback; each drive/field once per ~5 seconds.
    void publish_diagnostic();

    // 오류/워치독/종료 시 모든 모터 즉시 정지·브레이크
    bool all_stops_confirmed() const;
    void stop_all_motors();
    bool stop_selected_motors_brake(const std::array<bool, 4>& selection);

    // Setup, ServoControl and fault/shutdown stops always use the fixed interval.
    static constexpr int FIXED_REQUEST_INTERVAL_MS = 12;
    static constexpr int FRAME_GAP_MS = 4;
    int request_interval_ms() const;
    int motor_recovery_ms() const;
    SteadyTime request_ready_at(size_t wheel, int interval_ms) const;
    bool write_direction(size_t wheel, uint16_t direction, int interval_ms);
    bool transact(uint8_t addr, uint16_t reg, uint16_t& val, bool write, int interval_ms);

    // last_direction + reverse_install → 휠 RPM 부호 결정
    float direction_to_feedback_sign(uint16_t direction, bool is_reverse_install);

    // 모터 알람·확정된 RS485 고장만 호스트 재부팅까지 기록한다.
    void latch_motor_fault();
    void handle_rs485_failure(const std::string& reason = "RS485 통신 끊김");

    // All writes validate the exact register/value echo.
    bool modbus_write(uint8_t addr, uint16_t reg, uint16_t val, int interval_ms = FIXED_REQUEST_INTERVAL_MS);
    bool modbus_read(uint8_t addr, uint16_t reg, uint16_t& val, int interval_ms = FIXED_REQUEST_INTERVAL_MS);
};

} // namespace mobile_rs485
