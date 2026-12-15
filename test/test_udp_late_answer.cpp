// MotorIP against a motor on this machine whose answer comes late, never, twice or in many packets.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "motor_ip.h"
#include "protocol_parser.h"

#include <arpa/inet.h>
#include <atomic>
#include <cassert>
#include <chrono>
#include <poll.h>
#include <string>
#include <thread>
#include <unistd.h>

using namespace obot;

static const int port = 47770;
static const int timeout_ms = 100;
static std::atomic<bool> done{false};

// Answers the text "x" with "re:x": "late" after the timeout, "never" not, "twice" two times.
static void fake_motor(int fd) {
    uint8_t in[2048], out[2048];
    figure::ProtocolParser parser(in, sizeof(in));
    while (!done) {
        pollfd p = {fd, POLLIN, 0};
        if (::poll(&p, 1, 10) <= 0) {
            continue;
        }
        sockaddr_in from;
        socklen_t from_size = sizeof(from);
        ssize_t n = recvfrom(fd, in, sizeof(in), 0, (sockaddr*)&from, &from_size);
        if (n < 6 || in[2] != 4) {
            continue;
        }
        std::string request((char*)&in[4], strnlen((char*)&in[4], in[3]));
        if (request == "never") {
            continue;
        }
        if (request == "late") {
            std::this_thread::sleep_for(std::chrono::milliseconds(timeout_ms * 3 / 2));
        }
        if (request == "late long") {
            std::this_thread::sleep_for(std::chrono::milliseconds(timeout_ms * 3 / 2));
        }
        if (request == "long" || request == "late long") {
            // 40 packets at once, which come faster than they are read
            for (int i = 0; i < 40; i++) {
                APIControlPacket header = {};
                header.type = LONG_PACKET;
                header.long_packet.total_length = 40 * 50;
                header.long_packet.packet_number = i + 1;
                std::string packet((char*)&header, sizeof(header));
                packet += std::string(50, 'a' + i % 26);
                size_t size = parser.generatePacketNoCopy(out, sizeof(out), (const uint8_t*)packet.data(), packet.size(), 4);
                sendto(fd, out, size, 0, (sockaddr*)&from, from_size);
            }
            continue;
        }
        std::string answer = "re:" + request;
        size_t size = parser.generatePacketNoCopy(out, sizeof(out), (const uint8_t*)answer.data(), answer.size(), 4);
        for (int i = 0; i < (request == "twice" ? 2 : 1); i++) {
            sendto(fd, out, size, 0, (sockaddr*)&from, from_size);
        }
    }
}

static std::string ask(MotorIP& motor, const std::string& request) {
    char answer[MAX_API_LONG_DATA_SIZE] = {};
    ssize_t n = motor.motor_text()->writeread(request.c_str(), request.size(), answer, sizeof(answer) - 1);
    return n < 0 ? "none" : answer;
}

int main() {
    int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(port);
    assert(bind(fd, (sockaddr*)&addr, sizeof(addr)) == 0);
    std::thread motor_thread(fake_motor, fd);
    {
        MotorIP motor("127.0.0.1:" + std::to_string(port), "", false);
        motor.set_timeout_ms(timeout_ms);
        assert(ask(motor, "a") == "re:a");

        // the late answer is not the answer to the next request
        assert(ask(motor, "late") == "none");
        assert(ask(motor, "b") == "re:b");
        assert(ask(motor, "c") == "re:c");

        assert(ask(motor, "never") == "none");
        assert(ask(motor, "d") == "re:d");

        // an answer too many is not the answer to the next request, also when it is
        // still in the socket when that is sent
        for (int i = 0; i < 20; i++) {
            assert(ask(motor, "twice") == "re:twice");
            assert(ask(motor, "e") == "re:e");
        }
        // and one that nothing waits for does not end the reading of the socket
        assert(ask(motor, "twice") == "re:twice");
        std::this_thread::sleep_for(std::chrono::milliseconds(2 * timeout_ms));
        assert(ask(motor, "f") == "re:f");

        std::string expected;
        for (int i = 0; i < 40; i++) {
            expected += std::string(50, 'a' + i % 26);
        }
        assert(ask(motor, "long") == expected);
        assert(ask(motor, "g") == "re:g");

        // none of the packets of a late long answer is the answer to a next request
        assert(ask(motor, "late long") == "none");
        assert(ask(motor, "h") == "re:h");
        assert(ask(motor, "i") == "re:i");
        assert(ask(motor, "long") == expected);
    }
    done = true;
    motor_thread.join();
    ::close(fd);
    return 0;
}
