#pragma once
#include <cstdint>
#include <future>
#include <chrono>
#include <functional>
#include <atomic>
#include <exception>
#include <string>
#include <vector>

namespace std {
class thread;
}

namespace obot {

class RealtimeThread {
 public:
    // How the thread gets its time.
    // DEADLINE is the default and what this class has always done: SCHED_DEADLINE, or
    //   plain sleeping until each period where that is not permitted.
    // FIFO is SCHED_FIFO at a fixed priority, sleeping until each period. It is the
    //   choice for a thread pinned to a CPU that is kept free for it (isolcpus), which
    //   SCHED_DEADLINE does not allow: the kernel refuses it for a thread with a
    //   restricted CPU affinity.
    // NORMAL sleeps until each period without any realtime scheduling.
    // With FIFO and NORMAL a cycle that ran past its period is not followed by a burst
    // of cycles to catch up: the periods that were missed are skipped and counted
    // (or see set_skip_missed_periods()).
    enum Scheduler { DEADLINE,
                     FIFO,
                     NORMAL };

    RealtimeThread(uint32_t frequency_hz, std::function<void()> update_fun = []() {}, bool debug = false) :
        update_fun_(update_fun),
        debug_(debug) {
        set_frequency(frequency_hz);
    }
    virtual ~RealtimeThread() {}
    void set_frequency(uint32_t frequency_hz) {
        period_ns_ = static_cast<uint32_t>(1.0e9 / frequency_hz);
        max_jitter_ns_ = static_cast<uint32_t>(.1 * period_ns_);
    }
    uint32_t get_frequency() const {
        return 1.0e9 / period_ns_;
    }
    // For periods that are not a whole number of Hz.
    void set_period_ns(uint32_t period_ns) {
        // not 0, which the periods that were missed are divided by
        period_ns_ = period_ns > 0 ? period_ns : 1;
        max_jitter_ns_ = static_cast<uint32_t>(.1 * period_ns_);
    }
    uint32_t get_period_ns() const { return period_ns_; }
    // These are set before run().
    void set_scheduler(Scheduler scheduler, int fifo_priority = 80) {
        scheduler_ = scheduler;
        fifo_priority_ = fifo_priority;
    }
    // DEADLINE: the part of each period that the thread may run, which is also where its
    // deadline is. The kernel refuses a part that the cpus of the thread have no room
    // for: about .95 of all of them together is to give, less on cpus that are slower
    // than the fastest. The default fits a computer's whole set of cpus; a cpuset of one
    // slow cpu needs less. A thread that waits for an answer in its cycle must get it
    // before the deadline, or the kernel holds it until the next period.
    void set_deadline_runtime(double part_of_period) { deadline_runtime_ = part_of_period; }
    // FIFO and NORMAL: the time that the periods are counted from; the first cycle is one
    // period after it. The default is the time that the thread starts. An earlier time
    // puts the first cycle sooner, for example one period after something that was done
    // before run(). With a time a period back or more, the first cycle is when the thread
    // starts and the periods are counted from that. For the next run() only.
    void set_start_time(std::chrono::steady_clock::time_point start_time) {
        start_time_ = start_time;
        start_time_set_ = true;
    }
    // FIFO and NORMAL: run on this CPU only; -1 (the default) for any.
    void set_cpu(int cpu) { cpu_ = cpu; }
    // FIFO and NORMAL, what follows a cycle that ran past its period. Skipping (the
    // default) leaves out the periods that were missed: the next cycle starts at the
    // next period, as a control loop wants. Without it no period is left out: the
    // cycles follow each other without a wait until they have caught up. That is for a
    // thread that is to run as often as it can, up to its frequency. More than 100
    // periods behind (the program was stopped for a while) is not caught up: the
    // periods are counted again from there. DEADLINE where it is not permitted sleeps
    // until each period and catches up in the same way.
    void set_skip_missed_periods(bool skip_missed_periods) { skip_missed_periods_ = skip_missed_periods; }
    void set_lock_memory(bool lock_memory) { lock_memory_ = lock_memory; }
    // An exception out of update() ends the thread, and as in any thread that ends the
    // program. With this the thread ends alone and keeps the exception: failed() then
    // tells, and rethrow_exception() throws it in the thread that asks.
    void set_keep_exception(bool keep_exception = true) { keep_exception_ = keep_exception; }

    // done() waits this long for the cycle that the thread is in, or 20 periods if that
    // is longer (the default).
    void set_done_wait(std::chrono::nanoseconds done_wait) { done_wait_ = done_wait; }

    // Starts the thread and returns when it has set itself up.
    void run();
    // Ends the thread: after the cycle that it is in, or at once if it sleeps. False if
    // that cycle did not end in the time of set_done_wait(). The thread is then left
    // to itself and still uses this object, which must not be destroyed under it.
    bool done();

    // What the thread could not set up when it started (no permission for the scheduler,
    // memory not locked, ...), in words. Empty if all went well, and before run().
    const std::vector<std::string>& setup_errors() const { return setup_errors_; }
    // Cycles whose period was off by more than 10 %.
    uint32_t jitter_errors() const { return jitter_error_.load(); }
    // FIFO and NORMAL: periods skipped because a cycle ran past its period. Without
    // set_skip_missed_periods(): the cycles that ended late.
    uint32_t overruns() const { return overruns_.load(); }
    // With set_keep_exception(): whether the thread has ended with an exception.
    bool failed() const { return failed_.load(); }
    // Throws that exception, if there is one.
    void rethrow_exception() const {
        if (failed_.load()) {
            std::rethrow_exception(exception_);
        }
    }

 protected:
    virtual void update() { update_fun_(); }
    virtual void jitter_error(int32_t time_jitter_ns);
    std::chrono::steady_clock::time_point start_time_;
    // For update(), with FIFO and NORMAL: how long after its scheduled time this cycle
    // started, and whether the cycle before it ran past its period.
    int64_t wake_latency_ns_ = 0;
    bool overrun_ = false;

 private:
    void thread_main();
    void setup();
    void run_deadline(bool deadline_permissions);
    void run_periodic();
    void run_loop();
    bool sleep_until(std::chrono::steady_clock::time_point time);
    std::thread* thread_ = nullptr;
    uint32_t period_ns_;
    int32_t max_jitter_ns_;
    std::atomic<bool> done_{false};
    std::function<void()> update_fun_;
    std::promise<void> exit_;
    std::promise<void> started_;
    std::atomic<uint32_t> jitter_error_{0};
    std::atomic<uint32_t> overruns_{0};
    std::vector<std::string> setup_errors_;
    Scheduler scheduler_ = DEADLINE;
    int fifo_priority_ = 80;
    int cpu_ = -1;
    double deadline_runtime_ = .9;
    bool start_time_set_ = false;
    std::chrono::nanoseconds done_wait_{0};
    bool left_running_ = false;
    bool skip_missed_periods_ = true;
    bool lock_memory_ = true;
    bool deadline_permissions_ = false;
    bool keep_exception_ = false;
    std::atomic<bool> failed_{false};
    std::exception_ptr exception_;
    bool debug_;
};

}  // namespace obot
