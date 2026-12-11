#include "motor_thread.h"

namespace obot {

MotorThread::MotorThread(uint32_t frequency_hz, bool user_space_driver) :
    RealtimeThread(frequency_hz),
    motor_manager_(user_space_driver),
    user_space_driver_(user_space_driver) {
}

void MotorThread::init() {
    if (verbose_) {
        std::cout << "Connecting to motors:" << std::endl;
        for (auto m : motor_manager_.motors()) {
            std::cout << m->name() << std::endl;
        }
    }
    // the size of the motors already, for a post_init() that sets something in it
    data_ = Data(motor_manager_.size());
    post_init();
    if (data_.size() != motor_manager_.size()) {
        // post_init() chose other motors
        data_ = Data(motor_manager_.size());
    }
    // 0: controller_dt_s stays 0 for that motor
    cpu_frequency_hz_.assign(motor_manager_.size(), 0);
    for (int i = 0; use_controller_dt_ && i < motor_manager_.size(); i++) {
        try {
            cpu_frequency_hz_[i] = motor_manager_.motors()[i]->get_cpu_frequency();
        } catch (std::exception& e) {
            if (!fault_tolerant_) {
                throw;
            }
            // a motor without the text api: controller_dt_s stays 0 for it
            cpu_frequency_hz_[i] = 0;
        }
    }
    if (fault_tolerant_) {
        motor_manager_.set_throw_on_error(false);
        for (auto m : motor_manager_.motors()) {
            m->set_cmd_status_req();
            m->set_nonblock();
        }
    }
    // From here on everything is the size of the motors, and the thread does not
    // allocate: not for data_, and not in the stack, which gets its memory here.
    cstack_.fill(Data(motor_manager_.size()));
    // the times of this first read as those of a cycle, for a program that uses it as one
    data_.time_start = std::chrono::steady_clock::now();
    data_.aread_time = data_.time_start;
    data_.statuses = motor_manager_.read();
    data_.read_time = std::chrono::steady_clock::now();
    last_mcu_timestamp_.resize(motor_manager_.size());
    for (int i = 0; i < motor_manager_.size(); i++) {
        last_mcu_timestamp_[i] = data_.statuses[i].mcu_timestamp;
    }
    cstack_.push(data_);
}

void MotorThread::update() {
    data_.last_time_start = data_.time_start;
    data_.time_start = std::chrono::steady_clock::now();
    // start a read on all motors
    if (use_poll_) {
        motor_manager_.multipoll(1);
    }
    data_.aread_time = std::chrono::steady_clock::now();

    // there is some time before data will return on USB, can do pre update work
    pre_update();

    // poll with timeout
    if (use_poll_) {
        int retval = motor_manager_.multipoll(poll_timeout_ns_);
        if (retval != motor_manager_.size()) {
            // fault tolerant: the motors that have not answered show up as not fresh below
            if (!user_space_driver_ && !fault_tolerant_) {
                // user space driver currently doesn't deal with poll
                throw RuntimeException("MotorThread poll error " + std::to_string(retval) + " " + strerror(-retval));
            }
        }
    }

    // blocking io to get the data already set up and wait if not ready yet
    data_.statuses = motor_manager_.read();
    data_.read_time = std::chrono::steady_clock::now();

    for (int i = 0; i < motor_manager_.size(); i++) {
        data_.status_fresh[i] = motor_manager_.get_status_fresh()[i];
        data_.write_failed[i] = motor_manager_.get_write_error_count()[i] > 0;
        data_.controller_dt_s[i] = cpu_frequency_hz_[i] > 0 ? (data_.statuses[i].mcu_timestamp - last_mcu_timestamp_[i]) / cpu_frequency_hz_[i] : 0;
        last_mcu_timestamp_[i] = data_.statuses[i].mcu_timestamp;
    }

    controller_update();
    data_.control_time = std::chrono::steady_clock::now();

    if (use_write_) {
        motor_manager_.write_saved_commands();
    }
    data_.commands = motor_manager_.commands();
    data_.write_time = std::chrono::steady_clock::now();

    RealtimeThread::update();

    post_update();
    cstack_.push(data_);
    data_.last_time_end = std::chrono::steady_clock::now();
}

}  // namespace obot
