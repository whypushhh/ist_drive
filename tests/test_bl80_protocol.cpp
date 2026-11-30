#include "mobile_rs485/modbus_rtu.hpp"
#include "mobile_rs485/rs485_serial.hpp"
#include <termios.h>
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>
#include <cstdlib>
#include <cassert>
#include <vector>
using namespace mobile_rs485;
int main()
{
    // Independent wire examples from BL80R manual p.8.
    assert(make_write_frame(1, REG_DIRECTION, DIR_STOP) ==
           (std::vector<uint8_t>{1, 6, 0, 0, 0, 2, 0x08, 0x0b}));
    assert(make_write_frame(1, REG_SPEED, 1100) ==
           (std::vector<uint8_t>{1, 6, 0, 1, 4, 0x4c, 0xdb, 0x3f}));
    assert(make_read_frame(1, REG_FEEDBACK_SPEED) ==
           (std::vector<uint8_t>{1, 3, 0, 9, 0, 1, 0x54, 0x08}));
    assert(make_read_frame(1, REG_ALARM_CODE) ==
           (std::vector<uint8_t>{1, 3, 0, 0x12, 0, 1, 0x24, 0x0f}));
    assert(DIR_FORWARD == 0 && DIR_REVERSE == 1 && DIR_STOP == 2);
    const int master = posix_openpt(O_RDWR | O_NOCTTY);
    assert(master >= 0 && grantpt(master) == 0 && unlockpt(master) == 0);
    for (int baud : {9600, 19200}) {
        RS485Serial serial;
        assert(serial.open(ptsname(master), baud));
        const int slave = ::open(ptsname(master), O_RDONLY | O_NOCTTY);
        termios tty{};
        assert(slave >= 0 && tcgetattr(slave, &tty) == 0);
        assert(cfgetispeed(&tty) == (baud == 9600 ? B9600 : B19200));
        assert(cfgetospeed(&tty) == cfgetispeed(&tty));
        assert((tty.c_cflag & CSIZE) == CS8);
        assert((tty.c_cflag & (PARENB | CSTOPB)) == 0);
        for (int changed_baud : {19200, 9600}) {
            assert(serial.change_baud(changed_baud));
            assert(tcgetattr(slave, &tty) == 0);
            assert(cfgetispeed(&tty) == (changed_baud == 9600 ? B9600 : B19200));
            assert(cfgetospeed(&tty) == cfgetispeed(&tty));
            assert((tty.c_cflag & CSIZE) == CS8);
            assert((tty.c_cflag & (PARENB | CSTOPB)) == 0);
            assert(flock(slave, LOCK_EX | LOCK_NB) == -1);
        }
        for (int unsupported_baud : {14400, 115200}) {
            assert(!serial.change_baud(unsupported_baud));
            assert(tcgetattr(slave, &tty) == 0 && cfgetospeed(&tty) == B9600);
            RS485Serial unsupported;
            assert(!unsupported.open(ptsname(master), unsupported_baud));
        }
        ::close(slave);
    }
    ::close(master);
}
