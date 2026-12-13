// RealtimeThread: starting and stopping, and the schedulers other than the default.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "realtime_thread.h"
#include <atomic>
#include <cassert>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

using namespace obot;

static void sleep_ms(int ms) {
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

int main() {
    // done() on a thread that never ran does nothing.
    {
        RealtimeThread thread(1000);
        thread.done();
    }

    // It runs at its rate, stops, can be stopped again and started again.
    {
        std::atomic<int> cycles{0};
        RealtimeThread thread(1000, [&] { cycles++; });
        thread.run();
        sleep_ms(100);
        thread.done();
        int stopped = cycles;
        std::cout << stopped << " cycles in 100 ms at 1000 Hz" << std::endl;
        assert(stopped > 50 && stopped < 150);
        thread.done();
        sleep_ms(10);
        assert(cycles == stopped);

        thread.run();
        sleep_ms(50);
        thread.done();
        assert(cycles > stopped + 20);

        // stopped right after it was started, many times
        for (int i = 0; i < 200; i++) {
            thread.run();
            thread.done();
        }
    }

    // An update that takes longer than done() waits (20 periods): done() gives up on it,
    // says so, and the program goes on.
    {
        std::atomic<bool> block{false}, finished{false};
        RealtimeThread thread(1000, [&] {
            if (block) {
                sleep_ms(100);
                finished = true;
            }
        });
        thread.run();
        sleep_ms(10);
        block = true;
        sleep_ms(10);
        thread.done();
        assert(!finished);
        // (the thread object has to outlive its update)
        sleep_ms(150);
        assert(finished);
    }

    // An exception out of update(), with set_keep_exception(): the thread ends, the
    // program does not, and the exception is there to be thrown again. The thread can be
    // started again after it.
    {
        std::atomic<int> cycles{0};
        std::atomic<bool> fail{true};
        RealtimeThread thread(1000, [&] {
            if (++cycles == 5 && fail) {
                throw std::runtime_error("cycle 5");
            }
        });
        thread.set_keep_exception();
        thread.rethrow_exception();   // nothing to throw
        thread.run();
        for (int i = 0; i < 200 && !thread.failed(); i++) {
            sleep_ms(10);
        }
        assert(thread.failed());
        assert(cycles == 5);
        std::string what;
        try {
            thread.rethrow_exception();
        } catch (const std::runtime_error& e) {
            what = e.what();
        }
        assert(what == "cycle 5");
        thread.done();
        assert(thread.failed());

        fail = false;
        cycles = 0;
        thread.run();
        assert(!thread.failed());
        sleep_ms(50);
        thread.done();
        assert(!thread.failed());
        assert(cycles > 20);
        thread.rethrow_exception();
    }

    // NORMAL: plain sleeping until each period, nothing to set up that could fail.
    {
        std::atomic<int> cycles{0};
        RealtimeThread thread(1000, [&] { cycles++; });
        thread.set_scheduler(RealtimeThread::NORMAL);
        thread.set_lock_memory(false);
        assert(thread.setup_errors().empty());
        thread.run();
        // run() returns when the thread has set itself up
        assert(thread.setup_errors().empty());
        sleep_ms(100);
        thread.done();
        assert(cycles > 50 && cycles < 120);
        assert(thread.overruns() == 0);

        // a period that is not a whole number of Hz
        thread.set_period_ns(400 * 1000);
        assert(thread.get_period_ns() == 400 * 1000);
        cycles = 0;
        thread.run();
        sleep_ms(100);
        thread.done();
        std::cout << cycles << " cycles in 100 ms with a period of 400 us" << std::endl;
        assert(cycles > 120 && cycles < 300);
    }

    // A cycle that runs past its period: the periods it missed are skipped and counted,
    // not caught up with a burst of cycles.
    {
        std::atomic<int> cycles{0}, after_slow{-1};
        std::atomic<bool> slow{false};
        std::chrono::steady_clock::time_point starts[4];
        RealtimeThread thread(1000, [&] {
            cycles++;
            if (after_slow >= 0 && after_slow < 4) {
                starts[after_slow++] = std::chrono::steady_clock::now();
            }
            if (slow.exchange(false)) {
                std::this_thread::sleep_for(std::chrono::microseconds(3500));
                after_slow = 0;
            }
        });
        thread.set_scheduler(RealtimeThread::NORMAL);
        thread.set_lock_memory(false);
        thread.run();
        sleep_ms(20);
        slow = true;
        sleep_ms(100);
        thread.done();
        int spaced = 0;
        for (int i = 1; i < 4; i++) {
            spaced += starts[i] - starts[i - 1] > std::chrono::microseconds(500);
        }
        std::cout << cycles << " cycles in 120 ms with one cycle of 3.5 ms, overruns " << thread.overruns()
                  << ", " << spaced << " of the 3 cycles after it a period apart" << std::endl;
        assert(after_slow == 4);
        assert(thread.overruns() >= 3);
        assert(spaced >= 2);
    }

    // Cycles that all run past their period, without skipping: each starts when the one
    // before it ends, not at the next period after that. And one slow cycle is caught up.
    {
        std::atomic<int> cycles{0};
        RealtimeThread thread(1000, [&] {
            cycles++;
            std::this_thread::sleep_for(std::chrono::microseconds(1300));
        });
        thread.set_scheduler(RealtimeThread::NORMAL);
        thread.set_lock_memory(false);
        // by the time that it took, which is more than was asked for on a busy computer
        auto run_start = std::chrono::steady_clock::now();
        thread.run();
        sleep_ms(200);
        thread.done();
        auto run_ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - run_start).count();
        int skipping = cycles;
        uint32_t skipped = thread.overruns();

        cycles = 0;
        thread.set_skip_missed_periods(false);
        thread.run();
        sleep_ms(200);
        thread.done();
        std::cout << "cycles of 1.3 ms at 1000 Hz, in " << run_ms << " ms: " << skipping << " when the missed periods are skipped, "
                  << cycles << " when not" << std::endl;
        // every 2 ms, or every 1.3 ms and a little
        assert(skipping > 60 && skipping < run_ms / 2 + 10);
        assert(skipped > 60);
        assert(cycles > skipping + 10);
        assert(thread.overruns() > skipped + 60);
    }
    {
        std::atomic<int> cycles{0};
        std::atomic<bool> slow{false};
        RealtimeThread thread(1000, [&] {
            cycles++;
            if (slow.exchange(false)) {
                sleep_ms(30);
            }
        });
        thread.set_scheduler(RealtimeThread::NORMAL);
        thread.set_lock_memory(false);
        thread.set_skip_missed_periods(false);
        auto run_start = std::chrono::steady_clock::now();
        thread.run();
        sleep_ms(20);
        slow = true;
        sleep_ms(180);
        thread.done();
        auto run_ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - run_start).count();
        std::cout << cycles << " cycles in " << run_ms << " ms at 1000 Hz with one cycle of 30 ms that is caught up" << std::endl;
        assert(cycles > 185 && cycles < run_ms + 5);
    }
    // More than 100 periods behind is not caught up: the periods go on from there.
    {
        std::atomic<int> cycles{0};
        RealtimeThread thread(1000, [&] {
            if (cycles++ == 0) {
                sleep_ms(300);
            }
        });
        thread.set_scheduler(RealtimeThread::NORMAL);
        thread.set_lock_memory(false);
        thread.set_skip_missed_periods(false);
        auto run_start = std::chrono::steady_clock::now();
        thread.run();
        sleep_ms(400);
        thread.done();
        auto run_ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - run_start).count();
        std::cout << cycles << " cycles in " << run_ms << " ms at 1000 Hz, of which the first took 300 ms" << std::endl;
        // caught up, they would be as many as the ms
        assert(cycles > 50 && cycles < run_ms - 300 + 50);
    }

    // done(): whether the thread ended. Not when its cycle takes longer than the wait,
    // which is 20 periods or what set_done_wait() says.
    {
        for (bool long_wait : {false, true}) {
            std::atomic<int> cycles{0};
            std::atomic<bool> ended{false};
            RealtimeThread thread(1000, [&] {
                cycles++;
                sleep_ms(150);
                ended = true;
            });
            thread.set_scheduler(RealtimeThread::NORMAL);
            thread.set_lock_memory(false);
            if (long_wait) {
                thread.set_done_wait(std::chrono::seconds(2));
            }
            thread.run();
            sleep_ms(20);
            bool stopped = thread.done();
            assert(stopped == long_wait);
            assert(ended == long_wait);
            // as often as it is asked
            assert(thread.done() == long_wait);
            // the thread that was left to itself uses these until it ends
            sleep_ms(300);
            assert(ended);
            assert(cycles == 1);
        }
    }
    // done() does not wait out a long period that the thread sleeps in. Nor with
    // DEADLINE where that is not permitted, which has its first cycle at once and then
    // sleeps (where it is permitted, the kernel holds the thread until the next period).
    for (auto scheduler : {RealtimeThread::NORMAL, RealtimeThread::DEADLINE}) {
        std::atomic<int> cycles{0};
        RealtimeThread thread(1, [&] { cycles++; });
        thread.set_period_ns(2000 * 1000 * 1000);
        thread.set_scheduler(scheduler);
        thread.set_lock_memory(false);
        thread.run();
        bool sleeps = scheduler == RealtimeThread::NORMAL || !thread.setup_errors().empty();
        sleep_ms(20);
        auto done_start = std::chrono::steady_clock::now();
        bool ended = thread.done();
        auto done_ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - done_start).count();
        std::cout << "done() in a period of 2 s took " << done_ms << " ms" << (sleeps ? "" : " with SCHED_DEADLINE") << std::endl;
        if (sleeps) {
            assert(ended);
            assert(done_ms < 500);
        }
        assert(cycles == (scheduler == RealtimeThread::NORMAL ? 0 : 1));
    }
    // a period of 0 is not taken
    {
        RealtimeThread thread(1000, [] {});
        thread.set_period_ns(0);
        assert(thread.get_period_ns() == 1);
    }

    // FIFO on a CPU: either it is permitted, or setup_errors() says what was not and the
    // thread runs all the same.
    {
        std::atomic<int> cycles{0};
        RealtimeThread thread(1000, [&] { cycles++; });
        thread.set_scheduler(RealtimeThread::FIFO, 10);
        thread.set_cpu(0);
        thread.set_lock_memory(false);
        thread.run();
        for (auto& e : thread.setup_errors()) {
            std::cout << "FIFO: " << e << std::endl;
        }
        sleep_ms(50);
        thread.done();
        assert(cycles > 30);
    }

    // The first cycle is one period after the thread starts, or after a start time that
    // is given: with one a period back, at once.
    {
        for (bool at_once : {false, true}) {
            std::atomic<int> cycles{0};
            RealtimeThread thread(5, [&] { cycles++; }); // a period of 200 ms
            thread.set_scheduler(RealtimeThread::NORMAL);
            thread.set_lock_memory(false);
            if (at_once) {
                thread.set_start_time(std::chrono::steady_clock::now() - std::chrono::milliseconds(200));
            }
            thread.run();
            sleep_ms(60);
            assert(cycles == (at_once ? 1 : 0));
            sleep_ms(200);
            // the second follows a period after the first, not sooner
            assert(cycles == (at_once ? 2 : 1));
            thread.done();
            // the start time was for that run only
            cycles = 0;
            thread.run();
            sleep_ms(60);
            assert(cycles == 0);
            thread.done();
        }
    }

    // The default is as before: SCHED_DEADLINE, or sleeping where that is not permitted.
    {
        std::atomic<int> cycles{0};
        RealtimeThread thread(1000, [&] { cycles++; });
        thread.run();
        for (auto& e : thread.setup_errors()) {
            std::cout << "default: " << e << std::endl;
        }
        sleep_ms(50);
        thread.done();
        assert(cycles > 30);
    }
    return 0;
}
