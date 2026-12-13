// MotorThread in fault tolerant mode with a motor that stops answering and cannot be
// written to: the thread keeps its rate, the other motor is not affected, and
// controller_update() is told. (MotorManager's part of that: test_motor_manager_errors.)
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "motor_thread.h"
#include <atomic>
#include <cassert>
#include <chrono>
#include <iostream>
#include <thread>

using namespace obot;

class FlakyMotor : public SimulatedMotor {
 public:
    FlakyMotor(std::string name) :
        SimulatedMotor(name) {}
    ssize_t read() override {
        if (silent) {
            errno = EAGAIN;
            return -1;
        }
        return SimulatedMotor::read();
    }
    ssize_t write() override {
        if (broken) {
            errno = ENODEV;
            return -1;
        }
        writes++;
        return SimulatedMotor::write();
    }
    std::atomic<bool> silent{false};
    std::atomic<bool> broken{false};
    std::atomic<int> writes{0};
};

class TestThread : public MotorThread {
 public:
    TestThread() :
        MotorThread(1000) {}
    std::atomic<int> cycles{0};
    std::atomic<int> fresh[2] = {};
    std::atomic<int> write_failed[2] = {};
    uint32_t overruns_seen() const { return overruns(); }

 protected:
    void controller_update() override {
        cycles++;
        for (int i = 0; i < 2; i++) {
            fresh[i] += data_.status_fresh[i];
            write_failed[i] += data_.write_failed[i];
        }
        motor_manager_.set_command_mode(VELOCITY);
        motor_manager_.set_command_velocity({1, 1});
    }
};

// What post_init() sets in data_ is the size of the motors already, and is kept.
class PostInitThread : public MotorThread {
 public:
    PostInitThread() :
        MotorThread(1000) {}
    const Data& data() const { return data_; }
    std::atomic<int> size_in_post_init{-1};

 protected:
    void post_init() override {
        size_in_post_init = data_.size();
        for (int i = 0; i < data_.size(); i++) {
            data_.controller_dt_s[i] = 10 + i;
        }
    }
};

static void test_post_init() {
    PostInitThread thread;
    thread.motor_manager().set_motors({std::make_shared<FlakyMotor>("a"), std::make_shared<FlakyMotor>("b")});
    thread.set_fault_tolerant();
    thread.set_no_controller_dt();
    thread.init();
    assert(thread.size_in_post_init == 2);
    assert(thread.data().size() == 2);
    assert(thread.data().controller_dt_s[0] == 10 && thread.data().controller_dt_s[1] == 11);
    // the status of init() is in the stack
    assert(thread.cstack().count() == 1);
    assert(thread.cstack().top().size() == 2);
}

static void test_thread() {
    auto flaky = std::make_shared<FlakyMotor>("flaky");
    auto good = std::make_shared<FlakyMotor>("good");
    TestThread thread;
    thread.motor_manager().set_motors({flaky, good});
    thread.set_fault_tolerant();
    thread.set_scheduler(RealtimeThread::NORMAL);
    thread.set_lock_memory(false);
    thread.set_poll_timeout(100 * 1000);
    thread.init();
    assert(flaky->is_nonblocking());
    thread.run();
    assert(thread.setup_errors().empty());

    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    int cycles = thread.cycles;
    assert(cycles > 100);
    assert(thread.fresh[0] > 100);
    assert(thread.write_failed[0] == 0);

    // One motor goes away entirely. The thread keeps its rate and the other motor its commands.
    flaky->silent = true;
    flaky->broken = true;
    int fresh_before = thread.fresh[0];
    int good_fresh_before = thread.fresh[1];
    int good_writes_before = good->writes;
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    assert(thread.cycles > cycles + 100);
    assert(thread.fresh[0] <= fresh_before + 1);
    assert(thread.fresh[1] > good_fresh_before + 100);
    assert(good->writes > good_writes_before + 100);
    assert(thread.write_failed[0] > 100);
    assert(thread.write_failed[1] == 0);

    // and comes back
    flaky->silent = false;
    flaky->broken = false;
    fresh_before = thread.fresh[0];
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    assert(thread.fresh[0] > fresh_before + 50);

    thread.done();
    thread.done();   // harmless when it is not running
    int stopped = thread.cycles;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    assert(thread.cycles == stopped);
    std::cout << "cycles " << stopped << " overruns " << thread.overruns_seen() << " jitter errors " << thread.jitter_errors() << std::endl;
}

// A thread that only reads, with more motors than the 10 that used to be the most: no
// command is written, and every cycle is there to be taken from the stack by its number.
static void test_read_only() {
    const int num_motors = 24;
    std::vector<std::shared_ptr<FlakyMotor>> flaky;
    std::vector<std::shared_ptr<Motor>> motors;
    for (int i = 0; i < num_motors; i++) {
        flaky.push_back(std::make_shared<FlakyMotor>("motor" + std::to_string(i)));
        motors.push_back(flaky.back());
    }
    MotorThread thread(1000);
    thread.motor_manager().set_motors(motors);
    thread.set_no_write();
    thread.set_no_controller_dt();   // a simulated motor has no clock frequency to tell
    thread.set_verbose(false);
    thread.set_scheduler(RealtimeThread::NORMAL);
    thread.set_lock_memory(false);
    thread.set_keep_exception();
    thread.init();
    const auto& stack = thread.cstack();
    assert(stack.top().size() == num_motors);
    // the read of init() has its times, as a cycle has
    const auto before_run = std::chrono::steady_clock::now();
    assert(stack.top().time_start > before_run - std::chrono::seconds(10) && stack.top().time_start <= stack.top().read_time);
    assert(stack.top().read_time <= before_run);
    uint32_t next = stack.count() + 1;
    thread.run();

    Data data, last;
    int cycles = 0, in_order = 0, missed = 0;
    bool follows = false;
    auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
    while (std::chrono::steady_clock::now() < end) {
        while (static_cast<int32_t>(stack.count() - next) >= 0) {
            if (!stack.read(next, data)) {
                // only if this thread did not get to run for 100 cycles
                missed += stack.count() - next;
                next = stack.count();
                follows = false;
                continue;
            }
            next++;
            cycles++;
            assert(data.size() == num_motors);
            assert(data.commands.size() == num_motors && data.status_fresh.size() == num_motors);
            if (follows) {
                // the cycle after the one before
                assert(data.last_time_start == last.time_start);
                assert(data.time_start > last.time_start);
                assert(data.statuses[num_motors - 1].mcu_timestamp != last.statuses[num_motors - 1].mcu_timestamp);
                in_order++;
            }
            follows = true;
            last = data;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    thread.done();
    assert(!thread.failed());
    assert(cycles > 150);
    assert(in_order > 100);
    for (auto& motor : flaky) {
        assert(motor->writes == 0);
    }
    std::cout << "read only: " << cycles << " cycles of " << num_motors << " motors taken from the stack, " << missed << " missed" << std::endl;
}

// A motor that cannot be read, in a thread that is not fault tolerant: the exception
// ends the thread and is kept for the program.
static void test_exception() {
    auto motor = std::make_shared<FlakyMotor>("motor");
    MotorThread thread(1000);
    thread.motor_manager().set_motors({motor});
    thread.set_no_write();
    thread.set_no_controller_dt();
    thread.set_verbose(false);
    thread.set_scheduler(RealtimeThread::NORMAL);
    thread.set_lock_memory(false);
    thread.set_keep_exception();
    thread.init();
    thread.run();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    assert(!thread.failed());
    motor->silent = true;
    for (int i = 0; i < 200 && !thread.failed(); i++) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    assert(thread.failed());
    thread.done();
    std::string what;
    try {
        thread.rethrow_exception();
    } catch (const std::exception& e) {
        what = e.what();
    }
    std::cout << "kept: " << what;   // ends with a new line
    assert(what.find("No data read from: motor") == 0);
}

int main() {
    test_thread();
    test_read_only();
    test_post_init();
    test_exception();
    return 0;
}
