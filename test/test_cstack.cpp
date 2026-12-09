// CStack: the top, and every push by its number, also where the count wraps and with a
// writer that is ahead of the reader.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "cstack.h"
#include <atomic>
#include <cassert>
#include <iostream>
#include <thread>
#include <vector>

using namespace obot;

// a stack that has had count pushes already
template <int size>
class StackAt : public CStack<uint32_t, size> {
 public:
    StackAt(uint32_t count) {
        this->count_ = count;
        this->pos_ = count % size;
    }
};

static void test_read() {
    CStack<uint32_t, 10> stack;
    uint32_t value = 99;
    assert(stack.count() == 0);
    assert(stack.top() == 0);
    assert(!stack.read(1, value));
    for (uint32_t n = 1; n <= 25; n++) {
        stack.push(n * 10);
        assert(stack.count() == n);
        assert(stack.top() == n * 10);
        // the latest 9 are there: the next push may already be at the place of the 10th
        for (uint32_t back = 0; back < 12 && back < n; back++) {
            bool there = stack.read(n - back, value);
            assert(there == (back < 9));
            assert(!there || value == (n - back) * 10);
        }
        assert(!stack.read(n + 1, value));
    }
}

// The count goes from 2^32 - 1 to 0: every push is still found by its number, and one
// that is gone is not mistaken for one that is there.
static void test_wrap() {
    const uint32_t start = 0xffffffff - 20;
    StackAt<10> stack(start);
    uint32_t value = 0;
    int sooner = 0;
    for (uint32_t i = 1; i <= 40; i++) {
        const uint32_t n = start + i;
        stack.push(n ^ 0x5555);
        assert(stack.count() == n);
        assert(stack.top() == (n ^ 0x5555));
        for (uint32_t back = 0; back < 12 && back < i; back++) {
            // there if none of the pushes after it, and the one that may be next, has
            // its place
            bool expected = true;
            for (uint32_t later = 1; later <= back + 1; later++) {
                if ((n - back + later) % 10 == (n - back) % 10) {
                    expected = false;
                }
            }
            bool there = stack.read(n - back, value);
            // never another push than the one asked for
            assert(!there || (expected && value == ((n - back) ^ 0x5555)));
            // and of the latest 9, all that there are
            assert(there == expected || back >= 9);
            sooner += !expected && back < 9;
        }
    }
    // 10 is not a divisor of 2^32, so around 0 some places are used again sooner
    assert(sooner > 0);
}

// A value with memory of its own: after fill() the stack has the memory for it.
static void test_fill() {
    CStack<std::vector<int>, 10> stack;
    stack.fill(std::vector<int>(3));
    std::vector<int> value;
    stack.push({1, 2, 3});
    assert(stack.count() == 1);
    assert(stack.read(1, value) && value[2] == 3);
    // fill() is not a push
    assert(stack.read(0, value) && value.size() == 3 && value[2] == 0);
}

// A reader that takes every push by its number while another thread pushes: what it
// gets is whole and in order, and it can tell what it has missed.
static void test_threads() {
    struct Value {
        uint32_t n, a[30];
    };
    static CStack<Value, 100> stack;
    std::atomic<bool> stop{false};
    std::thread writer([&] {
        Value value;
        for (uint32_t n = 1; !stop; n++) {
            value.n = n;
            for (auto& a : value.a) {
                a = n;
            }
            stack.push(value);
            if (n % 1000 == 0) {
                // bursts, so that the reader both keeps up and falls behind
                std::this_thread::sleep_for(std::chrono::microseconds(100));
            }
        }
    });
    Value value;
    uint32_t next = 1, read = 0, missed = 0;
    while (read < 200000) {
        if (static_cast<int32_t>(stack.count() - next) < 0) {
            continue;
        }
        if (!stack.read(next, value)) {
            uint32_t latest = stack.count();
            missed += latest - next;
            next = latest;
            continue;
        }
        assert(value.n == next);
        for (auto& a : value.a) {
            assert(a == next);
        }
        next++;
        read++;
    }
    stop = true;
    writer.join();
    std::cout << "read " << read << " pushes in order from a thread that pushed " << stack.count() << ", missed " << missed << std::endl;
    assert(read + missed == next - 1);
}

int main() {
    test_read();
    test_wrap();
    test_fill();
    test_threads();
    return 0;
}
