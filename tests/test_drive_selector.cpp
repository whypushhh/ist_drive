#include "drive_selector.hpp"
#include <cassert>
#include <chrono>

using namespace ist_drive_controller;
using namespace std::chrono_literals;

int main()
{
    DriveSelector selector(250ms, 300ms);
    const Time start = Time{} + 1s;
    // A retained request alone is not proof that the receiver is alive.
    assert(!selector.request(Mode::joy, start));
    selector.command(Mode::joy, 1, 0, start);
    assert(selector.output(start).x == 0);
    assert(selector.heartbeat(start));
    selector.command(Mode::joy, 1, 0, start);
    assert(selector.output(start).x == 1);
    for (int i = 1; i <= 10; ++i) {
        const auto now = start + i * 100ms;
        assert(!selector.heartbeat(now));
        selector.command(Mode::joy, 1, 0, now);
        assert(selector.output(now).x == 1);
    }
    assert(selector.expire_radio(start + 1250ms));
    assert(selector.mode() == Mode::stop);
    assert(selector.output(start + 1250ms).x == 0);
    // A repeated mode request cannot cancel the radio timeout.
    assert(!selector.request(Mode::joy, start + 1300ms));
    assert(selector.mode() == Mode::stop);
    assert(selector.heartbeat(start + 1400ms));
    assert(selector.output(start + 1400ms).x == 0);
    selector.command(Mode::joy, 0.5, 0, start + 1400ms);
    assert(selector.output(start + 1400ms).x == 0.5);
    // A heartbeat arriving before the timer must still clear stale velocity.
    assert(selector.heartbeat(start + 1700ms));
    assert(selector.output(start + 1700ms).x == 0);
    assert(selector.request(Mode::navigation, start + 1700ms));
    selector.command(Mode::navigation, 0.3, 0, start + 1700ms);
    assert(selector.output(start + 1700ms).x == 0.3);
    assert(!selector.heartbeat(start + 1900ms));
    assert(selector.output(start + 2000ms).x == 0);
    assert(selector.request(Mode::stop, start + 2000ms));
    assert(!selector.heartbeat(start + 2100ms));
    assert(selector.mode() == Mode::stop);
}
