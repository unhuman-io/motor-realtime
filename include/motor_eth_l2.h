#pragma once

#include "motor.h"
#include <string>
#include <vector>

namespace obot {

std::vector<std::string> get_eth_interfaces();

class L2File;

class MotorEthL2 : public Motor {
 public:
    // identify: ask the node who it is. Without, and with the interface in the address,
    // nothing is sent to the node here and its description is empty but for the address,
    // see Motor::identified(). It then counts as connected whether it is there or not.
    MotorEthL2(std::string address, bool identify = true);
    virtual ~MotorEthL2();
    void open();
    bool connected() const { return connected_; }
    virtual ssize_t read() override;
    virtual ssize_t write() override;
    virtual ssize_t aread() override {
        send_read_request_ = false;
        return 0;
    }

    virtual void set_timeout_ms(int timeout_ms) override;
    virtual int get_timeout_ms() const override { return timeout_ms_; }

    static std::vector<std::string> enumerate_eth_l2_devices(std::string interface);
    static int open_socket(std::string if_name);

 private:
    std::string intf_;
    static uint32_t timeout_ms_;
    bool connected_ = false;
    // of the node: the lock of both files, declared before them
    std::unique_ptr<NamedLock> node_lock_;
    std::unique_ptr<L2File> realtime_file_;
    bool send_read_request_ = true;
};

}; // namespace obot
