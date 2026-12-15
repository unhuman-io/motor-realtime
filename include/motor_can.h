#pragma once

#include "motor.h"
#include <string>
#include <vector>

namespace obot {

class MotorCAN : public Motor {
 public:
    // identify: ask the node who it is. Without, nothing is sent to the node here and
    // its description is empty but for the address, see Motor::identified().
    MotorCAN(std::string address, bool identify = true);
    virtual ~MotorCAN() {}
    void open();
    virtual ssize_t read() override;
    virtual ssize_t write() override;
    virtual int lock() override;
    virtual ssize_t aread() override {
        send_read_request_ = false;
        return 0;
    }

    // Nonblocking, as for a motor on USB: read() does not wait for a status. It takes what
    // has arrived and returns -1 with errno EAGAIN if that is nothing. Unless the node
    // answers every command with a status (set_cmd_status_req()), read() still asks it
    // for one; the answer is there for the next read().
    virtual int set_nonblock() override {
        nonblock_ = true;
        return 0;
    }
    virtual int clear_nonblock() override {
        nonblock_ = false;
        return 0;
    }

    virtual void set_timeout_ms(int timeout_ms) override;
    virtual int get_timeout_ms() const override { return timeout_ms_; }

    static std::vector<std::string> enumerate_can_devices(std::string interface);
    static int open_socket(std::string if_name);

    // Timeout used by enumerate_can_devices() and by every CANFile opened afterwards.
    // Settable before any MotorCAN exists, unlike the set_timeout_ms() override.
    static void set_default_timeout_ms(uint32_t timeout_ms) { timeout_ms_ = timeout_ms; }
    static uint32_t get_default_timeout_ms() { return timeout_ms_; }

    // A node answers a request for its status, and one for its description, with a
    // frame of the same CAN id as the request. Two programs that ask one node at the
    // same time can so send a request while the node sends an answer: the two frames
    // start together, destroy each other and are sent again, and a node that this
    // happens to often enough leaves the bus.
    // With this, set before the nodes are looked for, a request and the wait for its
    // answer are one exchange that programs take turns at, in the order they ask, by a
    // System V semaphore: one for enumerate_can_devices() and the description of a
    // node, and one per node for read(). It is off unless set: it costs a read() two
    // system calls, and the wait for another program's exchange.
    // It only helps between programs that all set it, and not for a read() that does
    // not wait for its answer (set_nonblock()) or sends no request
    // (set_cmd_status_req(), aread()).
    static void set_lock_requests(bool lock_requests) { lock_requests_ = lock_requests; }
    static bool get_lock_requests() { return lock_requests_; }

 private:
    std::string intf_;
    static uint32_t timeout_ms_;
    static bool lock_requests_;
    std::unique_ptr<NamedLock> status_lock_;
    std::unique_ptr<NamedLock> exclusive_lock_;
    bool send_read_request_ = true;
};

}; // namespace obot
