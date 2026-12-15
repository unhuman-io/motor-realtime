// MotorUARTObot against a motor on a pseudo terminal that sends an answer in two parts,
// the second after the request has timed out.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "motor_uart_obot.h"
#include "protocol_parser.h"

#include <atomic>
#include <cassert>
#include <chrono>
#include <poll.h>
#include <pty.h>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>

using namespace obot;

static const int timeout_ms = 100;
static std::atomic<bool> done{false};

// Answers the text "x" with "re:x" and a status request with a status. "split": the
// first bytes of the answer at once, the rest after the timeout.
static void fake_motor(int fd) {
    uint8_t unused[16], out[300];
    figure::ProtocolParser parser(unused, sizeof(unused));
    std::string in;
    while (!done) {
        pollfd p = {fd, POLLIN, 0};
        char bytes[300];
        ssize_t n = ::poll(&p, 1, 10) > 0 ? ::read(fd, bytes, sizeof(bytes)) : 0;
        if (n > 0) {
            in.append(bytes, n);
        }
        while (in.size() >= 6 && in.size() >= 6u + (uint8_t)in[3]) {
            const uint8_t id = in[2], length = in[3];
            const std::string request(in.data() + 4, strnlen(in.data() + 4, length));
            in.erase(0, 6 + length);
            size_t size;
            if (id == 2) {
                const Status status = {};
                size = parser.generatePacketNoCopy(out, sizeof(out), (const uint8_t*)&status, sizeof(status), 2);
            } else {
                // a long one for "split": the parser waits for all of it
                const std::string answer = request == "split" ? std::string(200, 's') : "re:" + request;
                size = parser.generatePacketNoCopy(out, sizeof(out), (const uint8_t*)answer.data(), answer.size(), 5);
            }
            if (request == "split") {
                (void)!::write(fd, out, 5);
                std::this_thread::sleep_for(std::chrono::milliseconds(timeout_ms * 3 / 2));
                (void)!::write(fd, out + 5, size - 5);
            } else {
                (void)!::write(fd, out, size);
            }
        }
    }
}

static std::string ask(MotorUARTObot& motor, const std::string& request) {
    char answer[100] = {};
    ssize_t n = motor.motor_text()->writeread(request.c_str(), request.size(), answer, sizeof(answer) - 1);
    return n < 0 ? "none" : answer;
}

int main() {
    int master, slave;
    char path[100];
    struct termios raw = {};
    cfmakeraw(&raw);
    assert(openpty(&master, &slave, path, &raw, nullptr) == 0);
    std::thread motor_thread(fake_motor, master);
    {
        MotorUARTObot motor(path);
        motor.set_timeout_ms(timeout_ms);
        assert(ask(motor, "a") == "re:a");

        // the first part of an answer is not what the next answers are added to
        assert(ask(motor, "split") == "none");
        std::this_thread::sleep_for(std::chrono::milliseconds(timeout_ms));
        assert(ask(motor, "b") == "re:b");
        assert(motor.read() == sizeof(Status));
        assert(ask(motor, "c") == "re:c");

        // and neither with the status as the next exchange
        assert(ask(motor, "split") == "none");
        std::this_thread::sleep_for(std::chrono::milliseconds(timeout_ms));
        assert(motor.read() == sizeof(Status));
        assert(ask(motor, "d") == "re:d");
    }
    done = true;
    motor_thread.join();
    ::close(master);
    ::close(slave);
    return 0;
}
