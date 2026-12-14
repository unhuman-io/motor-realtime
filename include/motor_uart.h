#pragma once

#include "motor.h"
#include <poll.h>

namespace obot {

// The baud rate of a uart device that is open, any rate and not only the standard
// ones. Throws if the device does not take it.
void set_uart_baud_rate(int fd, const std::string& dev_path, uint32_t baud_rate);

class Mailbox : public TextFile {
 public:
    virtual ssize_t read(char* data, unsigned int length) override;
    virtual ssize_t write(const char* data, unsigned int length) override;
    virtual ssize_t writeread(const char* data_out, unsigned int length_out, char* data_in, unsigned int length_in) override;
    uint8_t send_mailbox_ = 1; // realtime command
    uint8_t recv_mailbox_ = 2; // realtime status
    uint8_t send_recv_mailbox_ = 3; // both
    int fd_;

 private:
    uint32_t read_error_ = 0;
    uint32_t write_error_ = 0;
};

class MotorUARTRaw : public Motor {
 public:
    MotorUARTRaw(std::string dev_path, uint32_t baud_rate = 4000000);
    //virtual ~MotorUART() override;

    virtual void set_timeout_ms(int timeout_ms) override;
    void set_baud_rate(uint32_t baud_rate = 4000000);

    virtual ssize_t read() override;
    virtual ssize_t write() override;

 private:
    Mailbox realtime_mailbox_;
    uint32_t timeout_ms_ = 10;
};

}; // namespace obot