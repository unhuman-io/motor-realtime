#include "motor_uart.h"
#include <errno.h>
#include <sys/stat.h>
#include "poll.h"
#include <asm/termbits.h>

#include <functional>
#include <thread>
#include <chrono>

namespace obot {

std::string uart_lock_name(int fd, const std::string& dev_path) {
    struct stat st = {};
    if (::fstat(fd, &st) != 0 || !S_ISCHR(st.st_mode)) {
        return "uart:" + dev_path;
    }
    return "uart:" + std::to_string(st.st_rdev);
}

MotorUARTRaw::MotorUARTRaw(std::string dev_path, uint32_t baud_rate) {
    dev_path_ = dev_path;
    int result = open();
    if (result < 0) {
        throw RuntimeException("Error opening " + dev_path_ + " error " + std::to_string(errno) + ": " + strerror(errno));
    }
    device_lock_ = std::make_unique<NamedLock>(uart_lock_name(fd_, dev_path_));
    realtime_mailbox_.fd_ = fd_;
    realtime_mailbox_.set_lock(device_lock_.get());
    motor_txt_ = std::move(std::unique_ptr<Mailbox>(new Mailbox()));
    Mailbox* text_mailbox = static_cast<Mailbox*>(motor_txt_.get());
    text_mailbox->fd_ = fd_;
    text_mailbox->set_lock(device_lock_.get());
    text_mailbox->send_mailbox_ = 4;
    text_mailbox->recv_mailbox_ = 4;
    text_mailbox->send_recv_mailbox_ = 4;
    // programs share the device: each exchange has the lock of it, see Mailbox
    set_exclusive_lock(uart_lock_name(fd_, dev_path_));
    set_baud_rate(baud_rate);
    // if (sync() < 0) {
    //   throw RuntimeException("Error syncing: " + dev_path_ + " error " + std::to_string(errno) + ": " + strerror(errno));
    // }

    read_description();
}

void MotorUARTRaw::set_timeout_ms(int timeout_ms) {
    timeout_ms_ = timeout_ms;
}

void set_uart_baud_rate(int fd, const std::string& dev_path, uint32_t baud_rate) {
    int result;
    struct termios2 tio2 = {};

    result = ioctl(fd, TCGETS2, &tio2);
    if (result < 0) {
        throw RuntimeException("Error tcgets2: " + dev_path + " error " + std::to_string(errno) + ": " + strerror(errno));
    }
    tio2.c_cflag = CS8 | CREAD | CLOCAL | CBAUDEX;
    tio2.c_lflag = 0;
    tio2.c_iflag = 0;
    tio2.c_oflag = 0;
    tio2.c_cc[VMIN] = 0;
    tio2.c_cc[VTIME] = 1;
    tio2.c_ispeed = baud_rate;
    tio2.c_ospeed = baud_rate;
    result = ioctl(fd, TCSETS2, &tio2);

    if (result < 0) {
        throw RuntimeException("Error tcsets2: " + dev_path + " error " + std::to_string(errno) + ": " + strerror(errno));
    }

    result = ioctl(fd, TCGETS2, &tio2);
    if (result < 0) {
        throw RuntimeException("Error tcgets2: " + dev_path + " error " + std::to_string(errno) + ": " + strerror(errno));
    }
    if (tio2.c_ispeed != baud_rate || tio2.c_ospeed != baud_rate) {
        throw RuntimeException("Error setting baud rate " + std::to_string(baud_rate) + " on " + dev_path);
    }
}

void MotorUARTRaw::set_baud_rate(uint32_t baud_rate) {
    set_uart_baud_rate(fd_, dev_path_, baud_rate);
}

ssize_t MotorUARTRaw::read() {
    //static int count = 0;
    ssize_t result = realtime_mailbox_.read((char*)&status_, sizeof(status_));
    if (status_.host_timestamp_received != command_.host_timestamp) {
        // count++;
        // if (count > 1){
        // std::cout << "host timestamp received: " << status_.host_timestamp_received << ", sent" << command_.host_timestamp << std::endl;
        // std::this_thread::sleep_for(std::chrono::microseconds(8000));
        // std::cout << "result " << result << std::endl;
        // }
    }
    return result;
}

ssize_t MotorUARTRaw::write() {
    if (!write_allowed()) {
        return -1;
    }
    return realtime_mailbox_.write((char*)&command_, sizeof(command_));
}

void Mailbox::flush() {
    ::ioctl(fd_, TCFLSH, TCIFLUSH);
}

// the lock of an exchange for as long as this lives
struct MailboxExchange {
    explicit MailboxExchange(const std::function<void()>& unlock) :
        unlock_(unlock) {}
    ~MailboxExchange() { unlock_(); }
    std::function<void()> unlock_;
};

ssize_t Mailbox::read(char* data, unsigned int length) {
    lock_exchange();
    const MailboxExchange exchange([this] { unlock_exchange(); });
    int retval;
    std::this_thread::sleep_for(std::chrono::microseconds(400));
    const uint8_t read_command[1] = {recv_mailbox_};
    retval = ::write(fd_, read_command, sizeof(read_command));
    if (retval != sizeof(read_command)) {
        read_error_++;
        return retval;
    }
    std::this_thread::sleep_for(std::chrono::microseconds(1000));
    retval = ::read(fd_, data, length);
    // std::cout << "read " << retval << std::endl;
    if (retval < length) {
        read_error_++;
        //std::cout << "read error " << retval << std::endl;
        return retval;
    }
    return retval;
}

ssize_t Mailbox::write(const char* data, unsigned int length) {
    lock_exchange();
    const MailboxExchange exchange([this] { unlock_exchange(); });
    int retval;
    std::this_thread::sleep_for(std::chrono::microseconds(400));
    uint8_t write_command[1 + length];
    write_command[0] = send_mailbox_;
    std::memcpy(&write_command[1], data, length);
    retval = ::write(fd_, write_command, length + 1);
    if (retval != length + 1) {
        write_error_++;
        return retval;
    }
    return length;
}

ssize_t Mailbox::writeread(const char* data_out, unsigned int length_out, char* data_in, unsigned int length_in) {
    lock_exchange();
    const MailboxExchange exchange([this] { unlock_exchange(); });
    uint8_t write_command[1 + length_out];
    write_command[0] = send_recv_mailbox_;
    std::this_thread::sleep_for(std::chrono::microseconds(1000));
    std::memcpy(&write_command[1], data_out, length_out);
    int retval = ::write(fd_, write_command, length_out + 1);
    if (retval != length_out + 1) {
        write_error_++;
        return retval;
    }
    std::this_thread::sleep_for(std::chrono::microseconds(1000));
    retval = ::read(fd_, data_in, length_in);
    // std::cout << "read in" << retval << std::endl;
    if (retval < 0) {
        read_error_++;
        return retval;
    }
    return retval;
}

}; // namespace obot
