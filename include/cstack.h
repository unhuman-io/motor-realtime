#pragma once

#include <atomic>
#include <cstdint>
#include <stdexcept>

namespace obot {

// A circular stack. If data is written by one thread and read by one other thread then data is read from the top without worrying about thread safety.
// A reader that wants every value and not only the top asks for them by their number
// with read(): the pushes are counted, the first is 1.
template <class T, int size = 100>
class CStack {
 public:
    void push(T const& t) {
        if (pos_.load(std::memory_order_acquire) == -1) {
            throw std::runtime_error("CStack is closed");
        }
        // The place of a push follows from its number, which is how read() finds it.
        uint32_t count = count_.load(std::memory_order_relaxed) + 1;
        int future_pos = static_cast<int>(count % size);
        data_[future_pos] = t;
        count_.store(count, std::memory_order_release);
        pos_.store(future_pos, std::memory_order_release);
    }
    T top() const { // return a copy of the data
        int pos = pos_.load(std::memory_order_acquire);
        if (pos == -1) {
            throw std::runtime_error("CStack is closed");
        }
        return data_[pos];
    }
    void close() {
        pos_.store(-1, std::memory_order_release);
    }
    // The number of pushes so far, which is the number of the latest one. It wraps to 0
    // after 2^32 - 1, so compare two of them by their difference.
    uint32_t count() const {
        return count_.load(std::memory_order_acquire);
    }
    // Copies the nth push to t. False, with t not to be used, if that push is not there:
    // it has not been made yet, or is so far back that a later push has its place or may
    // be taking it. The latest size - 1 pushes are there (for a moment fewer where the
    // count wraps, unless size is a power of 2).
    bool read(uint32_t n, T& t) const {
        if (!holds(n)) {
            return false;
        }
        t = data_[n % size];
        // Not if it was written to while it was copied. The count is to be read after
        // the copy: a processor may otherwise do the two in the other order (ARM).
        std::atomic_thread_fence(std::memory_order_acquire);
        return holds(n);
    }
    // Sets every place to t, without counting as a push. For a T that has memory of its
    // own (a std::vector): with t the size of what is pushed later, push() then finds
    // the memory already there. Not while another thread uses the stack.
    void fill(T const& t) {
        for (auto& d : data_) {
            d = t;
        }
    }

    // todo: look at adding a non-copy push option
    // e.g. void write(auto&& data_generator){
    // Data& data = s.next();
    // data_generator(data);
    // s.finish();
    //}
 protected:
    // Whether the place of the nth push still has it.
    bool holds(uint32_t n) const {
        // pushes after the nth; a number that is not pushed yet makes this very large
        const uint32_t later = count_.load(std::memory_order_acquire) - n;
        if (later >= static_cast<uint32_t>(size) - 1) {
            return false;
        }
        // One more push may be under way. Pushes share a place when their numbers are
        // size apart, so none of these does, except where the count has wrapped to 0
        // in between.
        const uint32_t last = n + later + 1;
        if (last < n) {
            for (uint32_t m = n + 1; m != last + 1; m++) {
                if (m % size == n % size) {
                    return false;
                }
            }
        }
        return true;
    }
    T data_[size] = {}; // todo: look at separating these by cache lines
                        // e.g. struct alignas(64) { T data_[size] = {}; };
    std::atomic<int> pos_ = {0};
    std::atomic<uint32_t> count_ = {0};
};

}  // namespace obot
