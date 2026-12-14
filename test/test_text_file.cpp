// TextFile: the exchange and the answer that all the transports share, on a transport
// that hands over packets from a list.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "motor.h"

#include <cassert>
#include <stdexcept>
#include <string>
#include <vector>

using namespace obot;

class ListFile : public TextFile {
 public:
    ssize_t writeread(const char* data_out, unsigned int length_out, char* data_in, unsigned int length_in) override {
        return exchange(data_out, length_out, data_in, length_in);
    }
    void set_control_packets(bool control_packets) { control_packets_ = control_packets; }
    std::vector<std::string> packets; // what the motor sends
    std::vector<unsigned int> more_timeouts; // of each read
    std::string written;
    int locks = 0, unlocks = 0;

 protected:
    ssize_t write_packet(const char* data, unsigned int length) override {
        written.assign(data, length);
        return length;
    }
    ssize_t read_packet(char* data, unsigned int length, unsigned int more_timeout_ms, bool /* continued */) override {
        more_timeouts.push_back(more_timeout_ms);
        if (more_timeouts.size() > packets.size()) {
            throw std::runtime_error("no packet");
        }
        const std::string& packet = packets[more_timeouts.size() - 1];
        unsigned int count = std::min<unsigned int>(length, packet.size());
        std::memcpy(data, packet.data(), count);
        return count;
    }
    void lock_exchange() override { locks++; }
    void unlock_exchange() override { unlocks++; }
};

static std::string long_packet(uint16_t total_length, uint16_t packet_number, const std::string& part) {
    APIControlPacket header = {};
    header.type = LONG_PACKET;
    header.long_packet.total_length = total_length;
    header.long_packet.packet_number = packet_number;
    return std::string(reinterpret_cast<char*>(&header), sizeof(header)) + part;
}

static ssize_t ask(ListFile& file, std::string& answer, unsigned int length = MAX_API_LONG_DATA_SIZE) {
    std::vector<char> data(length);
    ssize_t count = file.writeread("request", 7, data.data(), length);
    answer.assign(data.data(), count > 0 ? count : 0);
    assert(file.locks == 1 && file.unlocks == 1);
    return count;
}

int main() {
    std::string answer;
    {
        // one packet of text
        ListFile file;
        file.packets = {"answer"};
        assert(ask(file, answer) == 6 && answer == "answer");
        assert(file.written == "request");
    }
    {
        // the motor asks for 250 ms more, and the answer after that is read with it
        ListFile file;
        APIControlPacket request = {};
        request.type = TIMEOUT_REQUEST;
        request.timeout_request.timeout_us = 250 * 1000;
        file.packets = {std::string(reinterpret_cast<char*>(&request), sizeof(request)), "answer"};
        assert(ask(file, answer) == 6 && answer == "answer");
        assert(file.more_timeouts == std::vector<unsigned int>({0, 250}));
    }
    // A long answer in three packets, with a 0 in it. The last packet is longer than its
    // part, as a CAN FD frame is: the answer has the length that the motor gave.
    const std::string text = std::string(56, 'a') + std::string(1, '\0') + std::string(55, 'b') + "cde";
    {
        ListFile file;
        file.packets = {long_packet(115, 1, text.substr(0, 56)), long_packet(115, 2, text.substr(56, 56)),
                        long_packet(115, 3, text.substr(112) + std::string(5, '\0'))};
        assert(ask(file, answer) == 115 && answer == text);
        // not if it does not fit
        ListFile file2;
        file2.packets = file.packets;
        assert(ask(file2, answer, 64) == -EINVAL);
    }
    {
        // a packet is missing
        ListFile file;
        file.packets = {long_packet(115, 1, text.substr(0, 56)), long_packet(115, 3, text.substr(112))};
        assert(ask(file, answer) == -EINVAL);
    }
    {
        // a transport that throws: the lock is let go of, see ask()
        ListFile file;
        bool thrown = false;
        try {
            ask(file, answer);
        } catch (std::runtime_error&) {
            thrown = true;
        }
        assert(thrown && file.locks == 1 && file.unlocks == 1);
    }
    {
        // a transport without control packets gets what was sent
        ListFile file;
        file.set_control_packets(false);
        file.packets = {long_packet(3, 1, "abc")};
        assert(ask(file, answer) == sizeof(APIControlPacket) + 3);
    }
    return 0;
}
