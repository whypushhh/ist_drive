// Linux termios2 supports the exact 100000 baud rate used by SBUS.
#include <asm/termbits.h>
#include <sys/ioctl.h>
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>

#include <cerrno>
#include <string>

namespace radiolink_joy {

int open_sbus_port(const std::string& path)
{
    const int fd = open(path.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return -1;
    termios2 tty{};
    if (flock(fd, LOCK_EX | LOCK_NB) == 0 && ioctl(fd, TCGETS2, &tty) == 0) {
        tty.c_iflag = INPCK | IGNPAR;
        tty.c_oflag = 0;
        tty.c_lflag = 0;
        tty.c_cflag = BOTHER | CS8 | PARENB | CSTOPB | CLOCAL | CREAD;
        tty.c_ispeed = tty.c_ospeed = 100000;
        tty.c_cc[VMIN] = 0;
        tty.c_cc[VTIME] = 0;
        if (ioctl(fd, TCSETS2, &tty) == 0 && ioctl(fd, TCFLSH, TCIFLUSH) == 0) return fd;
    }
    const int error = errno;
    close(fd);
    errno = error;
    return -1;
}

} // namespace radiolink_joy
