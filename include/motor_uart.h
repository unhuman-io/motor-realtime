#pragma once

#include "motor.h"
#include <poll.h>

namespace obot {

// any rate, not only the standard ones; throws
void set_uart_baud_rate(int fd, const std::string& dev_path, uint32_t baud_rate);
// The lock of a uart device: by the device, so that every path to it gives the same one.
std::string uart_lock_name(int fd, const std::string& dev_path);

class Mailbox : public TextFile {
 public:
    // The lock of the device, for both mailboxes of a motor: programs take turns at an
    // exchange, and what another left in the port is discarded first.
    void set_lock(NamedLock* lock) { exchange_lock_ = lock; }
    virtual void flush() override;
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
    std::unique_ptr<NamedLock> device_lock_;
    Mailbox realtime_mailbox_;
    uint32_t timeout_ms_ = 10;
};

}; // namespace obot