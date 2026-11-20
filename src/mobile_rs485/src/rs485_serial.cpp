#include "mobile_rs485/rs485_serial.hpp"

#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <sys/select.h>
#include <sys/file.h>
#include <chrono>

namespace mobile_rs485 {

RS485Serial::~RS485Serial()
{
    close();
}

bool RS485Serial::open(const std::string& port, int baud)
{
    const auto speed = static_cast<speed_t>(baud_to_speed(baud));
    if (speed == 0) return false;
    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
        return false;
    }

    if (flock(fd_, LOCK_EX | LOCK_NB) != 0) {
        ::close(fd_); fd_ = -1; return false;
    }
    struct termios tty{};
    if (tcgetattr(fd_, &tty) != 0) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    cfsetispeed(&tty, speed);
    cfsetospeed(&tty, speed);

    // 8N1
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cflag |= (CLOCAL | CREAD);

    // Raw mode
    tty.c_lflag = 0;
    tty.c_iflag = 0;
    tty.c_oflag = 0;

    // Non-blocking read
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    tcflush(fd_, TCIOFLUSH);

    // BL40에서 검증한 요청 전 최소 유휴 시간.
    inter_frame_us_ = static_cast<uint32_t>(4000.0);

    return true;
}

void RS485Serial::close()
{
    if (fd_ >= 0) {
        tcflush(fd_, TCIOFLUSH);
        ::close(fd_);
        fd_ = -1;
    }
}

bool RS485Serial::write_frame(const std::vector<uint8_t>& frame)
{
    if (fd_ < 0) return false;

    ssize_t written = ::write(fd_, frame.data(), frame.size());
    if (written < 0 || static_cast<size_t>(written) != frame.size()) {
        return false;
    }
    // 전송 완료까지 대기 (tcdrain: TX 버퍼 flush)
    tcdrain(fd_);
    return true;
}

void RS485Serial::flush_input()
{
    if (fd_ < 0) return;
    tcflush(fd_, TCIFLUSH);
}

int RS485Serial::read_bytes(uint8_t* buf, int expected_len, int timeout_ms)
{
    if (fd_ < 0) return 0;

    int total = 0;
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);

    while (total < expected_len) {
        auto now = std::chrono::steady_clock::now();
        if (now >= deadline) break;

        auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(deadline - now).count();

        struct timeval tv;
        tv.tv_sec  = remaining / 1000000;
        tv.tv_usec = remaining % 1000000;

        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(fd_, &fds);

        int ret = select(fd_ + 1, &fds, nullptr, nullptr, &tv);
        if (ret <= 0) break; // timeout or error

        ssize_t n = ::read(fd_, buf + total, static_cast<size_t>(expected_len - total));
        if (n <= 0) break;
        total += static_cast<int>(n);
    }
    return total;
}

void RS485Serial::inter_frame_delay()
{
    usleep(inter_frame_us_);
}

int RS485Serial::baud_to_speed(int baud)
{
    switch (baud) {
        case 9600:   return B9600;
        case 19200:  return B19200;
        case 38400:  return B38400;
        case 57600:  return B57600;
        case 115200: return B115200;
        default:     return 0;
    }
}

} // namespace mobile_rs485
