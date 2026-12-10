#include "drive_selector.hpp"
#include <limits>
#include <stdexcept>

void require(bool value) { if (!value) throw std::runtime_error("Drive signal-loss check failed"); }

int main() {
    using namespace ist_drive_controller;
    using namespace std::chrono_literals;
    const auto start = Time{} + 1s;
    DriveSelector selector(250ms, 300ms);
    // Green node-health must never enable driving without a radio heartbeat.
    selector.request(Mode::joy, start);
    selector.command(Mode::joy, 1, 0, start);
    require(selector.mode() == Mode::stop && selector.output(start).x == 0);
    selector.heartbeat(start);
    require(selector.mode() == Mode::joy && selector.output(start).x == 0);
    selector.command(Mode::joy, 1, 0.5, start);
    require(selector.output(start).x == 1 && selector.output(start).yaw == 0.5);
    selector.command(Mode::joy, std::numeric_limits<double>::quiet_NaN(), 0, start);
    require(selector.output(start).x == 0 && selector.output(start).yaw == 0);
    selector.command(Mode::joy, 1, 0, start);
    selector.heartbeat(start + 200ms);
    require(selector.output(start + 300ms).x == 0);  // Command timeout remains.
    selector.command(Mode::joy, 1, 0, start + 300ms);
    require(selector.output(start + 300ms).x == 1);
    require(selector.output(start + 450ms).x == 0);  // Radio timeout remains.
    require(selector.expire_radio(start + 450ms));
    require(selector.mode() == Mode::stop);
    selector.heartbeat(start + 500ms);
    require(selector.output(start + 500ms).x == 0);  // Old motion is never replayed.
    return 0;
}
