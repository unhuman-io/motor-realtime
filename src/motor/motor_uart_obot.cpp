#include "motor_uart_obot.h"
#include <errno.h>
#include "poll.h"
#include <asm/termbits.h>
#include <condition_variable>
#include <sys/eventfd.h>
#include <sys/ioctl.h>

#include <thread>
#include <chrono>

namespace obot {

class UartObotTextFile : public TextFile {
 public:
    UartObotTextFile(figure::ProtocolParser& parser, MotorUARTObot& motor) :
        parser_(parser),
        motor_(motor) {}
    void register_callbacks();
    virtual ssize_t read(char* data, unsigned int length) override;
    virtual ssize_t write(const char* data, unsigned int length) override;
    virtual ssize_t writeread(const char* data_out, unsigned int length_out, char* data_in, unsigned int length_in) override;
    void set_timeout_ms(int timeout_ms) { timeout_ms_ = timeout_ms; }
    // the late answer to a request before is not the answer to the next one
    void discard_received() {
        {
            std::lock_guard<std::mutex> lk(rx_data_request_cv_m_);
            rx_data_request_ = false;
        }
        std::lock_guard<std::mutex> lk(rx_data_cv_m_);
        rx_len_ = 0;
    }
    uint8_t send_frame_id_ = 4; // text command
    uint8_t recv_frame_id_ = 5; // text response
    uint8_t send_recv_frame_id_ = 4; // both
    int fd_;

 private:
    figure::ProtocolParser& parser_;
    MotorUARTObot& motor_;
    std::condition_variable rx_data_cv_;
    std::mutex rx_data_cv_m_; // protects rx_data_cv_, rx_buf_ and rx_len_
    uint8_t rx_buf_[1024];
    size_t rx_len_ = 0;
    uint32_t timeout_ms_ = 100;
    std::condition_variable rx_data_request_cv_;
    std::mutex rx_data_request_cv_m_; // protects rx_data_request_
    bool rx_data_request_ = false;
};

MotorUARTObot::MotorUARTObot(std::string dev_path, uint32_t baud_rate) {
    dev_path_ = dev_path;
    int result = open();
    if (result < 0) {
        throw RuntimeException("Error opening " + dev_path_ + " error " + std::to_string(errno) + ": " + strerror(errno));
    }
    device_lock_ = std::make_unique<NamedLock>(uart_lock_name(fd_, dev_path_));
    motor_txt_ = std::move(std::unique_ptr<UartObotTextFile>(new UartObotTextFile(parser_, *this)));
    UartObotTextFile* text_mailbox = static_cast<UartObotTextFile*>(motor_txt_.get());
    text_mailbox->fd_ = fd_;
    text_mailbox->register_callbacks();

    parser_.registerCallback(2, [this](const uint8_t* buf, uint16_t len) // status
                             {
                                 {
                                     std::lock_guard<std::mutex> lk(rx_data_cv_m_);
                                     std::memcpy(rx_buf_, buf, len);
                                     rx_len_ = len;
                                 }
                                 rx_data_cv_.notify_one();
                             });

    // programs share the device: each exchange has the lock of it, see begin_exchange()
    set_exclusive_lock(uart_lock_name(fd_, dev_path_));
    set_baud_rate(baud_rate);

    wake_fd_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    rx_thread_ = std::thread([this] { this->rx_data(); });

    read_description();
}

void MotorUARTObot::set_timeout_ms(int timeout_ms) {
    timeout_ms_ = timeout_ms;
    UartObotTextFile* text_mailbox = static_cast<UartObotTextFile*>(motor_txt_.get());
    text_mailbox->set_timeout_ms(timeout_ms);
}

void MotorUARTObot::set_baud_rate(uint32_t baud_rate) {
    set_uart_baud_rate(fd_, dev_path_, baud_rate);
}

void MotorUARTObot::begin_exchange() {
    exchange_locked_ = device_lock_->lock();
    // what another program's exchange left in the port
    ::ioctl(fd_, TCFLSH, TCIFLUSH);
    {
        std::unique_lock<std::mutex> lk(rx_m_);
        // and what the exchange before left here, while the port is not read
        rx_cv_.wait(lk, [this] { return rx_idle_ || terminate_; });
        discard_received();
        rx_on_ = true;
    }
    rx_cv_.notify_all();
}

void MotorUARTObot::discard_received() {
    // A part of a packet, whose rest the parser would wait for: it skips zeros.
    std::memset(rx_buffer_, 0, RX_BUFFER_SIZE);
    {
        std::lock_guard<std::mutex> lk(rx_data_request_cv_m_);
        rx_data_request_ = false;
    }
    {
        std::lock_guard<std::mutex> lk(rx_data_cv_m_);
        rx_len_ = 0;
    }
    if (motor_txt_) {
        static_cast<UartObotTextFile*>(motor_txt_.get())->discard_received();
    }
}

void MotorUARTObot::end_exchange() {
    {
        std::unique_lock<std::mutex> lk(rx_m_);
        rx_on_ = false;
        const uint64_t one = 1;
        (void)!::write(wake_fd_, &one, sizeof(one));
        // the port is not read from here on
        rx_cv_.wait(lk, [this] { return rx_idle_ || terminate_; });
    }
    if (exchange_locked_) {
        device_lock_->unlock();
        exchange_locked_ = false;
    }
}

// an exchange for as long as this lives
struct UartExchange {
    explicit UartExchange(MotorUARTObot& motor) :
        motor_(motor) {
        motor_.begin_exchange();
    }
    ~UartExchange() { motor_.end_exchange(); }
    MotorUARTObot& motor_;
};

ssize_t MotorUARTObot::read() {
    const UartExchange exchange(*this);
    uint8_t packet_size;
    uint8_t* packet_out = parser_.generatePacket(nullptr, 0, 2, &packet_size); // get status
    int retval = ::write(fd_, packet_out, packet_size);
    if (retval != packet_size) {
        std::cerr << "write error " << retval << std::endl;
        return retval;
    }

    {
        std::lock_guard<std::mutex> lk(rx_data_request_cv_m_);
        rx_data_request_ = true;
    }
    rx_data_request_cv_.notify_one();
    std::unique_lock<std::mutex> lk(rx_data_cv_m_);
    bool status = rx_data_cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms_), [this] { return rx_len_ != 0; });
    if (status == false) {
        errno = ETIMEDOUT;
        return -1;
    } else {
        size_t len = std::min(sizeof(status_), rx_len_);
        std::memset(&status_, 0, sizeof(status_));
        std::memcpy(&status_, rx_buf_, len);
        rx_len_ = 0;
        return len;
    }
}

ssize_t MotorUARTObot::write() {
    if (!write_allowed()) {
        return -1;
    }
    // nothing is answered: the lock, and no reading
    const NamedLock::Guard lock(device_lock_.get());
    uint8_t packet_size;
    uint8_t* packet_out = parser_.generatePacket((uint8_t*)&command_, sizeof(command_), 1, &packet_size);
    int retval = ::write(fd_, packet_out, packet_size);
    if (retval != packet_size) {
        std::cerr << "write error " << retval << std::endl;
    }
    return retval;
}

void MotorUARTObot::rx_data() {
    while (!terminate_) {
        {
            // between exchanges: what comes in is not this program's
            std::unique_lock<std::mutex> lk(rx_m_);
            if (!rx_on_) {
                rx_idle_ = true;
                rx_cv_.notify_all();
                rx_cv_.wait(lk, [this] { return rx_on_ || terminate_; });
                rx_idle_ = false;
                continue;
            }
        }
        // assume blocking i/o
        pollfd fds[2] = {};
        fds[0].fd = fd_;
        fds[0].events = POLLIN;
        fds[1].fd = wake_fd_;
        fds[1].events = POLLIN;
        int poll_result = ::poll(fds, 2, 5 /* ms */);
        if (poll_result > 0 && (fds[1].revents & POLLIN)) {
            // the exchange is over
            uint64_t count;
            (void)!::read(wake_fd_, &count, sizeof(count));
            continue;
        }
        if (poll_result > 0) {
            int result = ::read(fd_, rx_lin_buffer_, RX_BUFFER_SIZE);
            // std::cout << "read result " << result << ", read idx " << current_read_idx_ << std::endl;
            if (result < 0) {
                throw RuntimeException("Error rx_data: " + dev_path_ + " error " + std::to_string(errno) + ": " + strerror(errno));
            }
            for (int i = 0; i < result; i++) {
                rx_buffer_[current_read_idx_] = rx_lin_buffer_[i];
                current_read_idx_ = (current_read_idx_ + 1) % RX_BUFFER_SIZE;
            }
            parser_.process((current_read_idx_ - 1) % RX_BUFFER_SIZE);
        }
    }
}

MotorUARTObot::~MotorUARTObot() {
    {
        std::lock_guard<std::mutex> lk(rx_m_);
        terminate_ = true;
    }
    rx_cv_.notify_all();
    const uint64_t one = 1;
    (void)!::write(wake_fd_, &one, sizeof(one));
    rx_thread_.join(); // todo add timeout
    ::close(wake_fd_);
}

void UartObotTextFile::register_callbacks() {
    parser_.registerCallback(recv_frame_id_, [this](const uint8_t* buf, uint16_t len) {
        std::unique_lock<std::mutex> lk(rx_data_request_cv_m_);
        bool status = rx_data_request_cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms_), [this] { return rx_data_request_; });
        if (status == false) {
            throw RuntimeException("rx_callback timeout");
        }
        rx_data_request_ = false;
        {
            std::lock_guard<std::mutex> lk(rx_data_cv_m_);
            std::memcpy(rx_buf_, buf, len);
            rx_len_ = len;
        }
        rx_data_cv_.notify_one();
    });
}

ssize_t UartObotTextFile::read(char* data, unsigned int length) {
    {
        std::lock_guard<std::mutex> lk(rx_data_request_cv_m_);
        rx_data_request_ = true;
    }
    rx_data_request_cv_.notify_one();
    std::unique_lock<std::mutex> lk(rx_data_cv_m_);
    bool status = rx_data_cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms_), [this] { return rx_len_ != 0; });
    if (status == false) {
        errno = ETIMEDOUT;
        return -1;
    } else {
        size_t len = std::min((size_t)length, rx_len_);
        std::memset(data, 0, length);
        std::memcpy(data, rx_buf_, len);
        rx_len_ = 0;
        return len;
    }
}


ssize_t UartObotTextFile::write(const char* data, unsigned int length) {
    uint8_t packet_size;
    uint8_t* packet_out = parser_.generatePacket((uint8_t*)data, length, send_recv_frame_id_, &packet_size);
    int retval = ::write(fd_, packet_out, packet_size);
    if (retval != packet_size) {
        std::cerr << "write error " << retval << std::endl;
    }
    return length;
}

ssize_t UartObotTextFile::writeread(const char* data_out, unsigned int length_out, char* data_in, unsigned int length_in) {
    const UartExchange exchange(motor_);
    int retval = write(data_out, length_out);
    if (retval < 0) {
        std::cerr << "writeread write error " << retval << std::endl;
        return retval;
    }
    retval = read(data_in, length_in);
    if (retval < 0) {
        std::cerr << "writeread read error " << retval << std::endl;
        return retval;
    }
    return retval;
}


}; // namespace obot
