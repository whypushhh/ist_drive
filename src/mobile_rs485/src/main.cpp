#include <rclcpp/rclcpp.hpp>
#include "mobile_rs485/mobile_rs485_node.hpp"

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);

    try {
        auto node = std::make_shared<mobile_rs485::MobileRS485Node>();
        // Input must stay live even while ServoControl waits for an in-flight frame.
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
        executor.add_node(node);
        executor.spin();
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("main"), "노드 초기화 실패: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
