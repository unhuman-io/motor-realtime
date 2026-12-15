// TextFile::exchange() and read_response(), on a transport that hands over packets from a list.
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
    // as a motor that takes long requests: the parts of one, and its packets answered
    bool long_requests = false;
    std::string request;
    int packets_written = 0;
    int locks = 0, unlocks = 0;
    bool none_is_0 = false; // as usb, which does not throw

 protected:
    ssize_t write_packet(const char* data, unsigned int length) override {
        written.assign(data, length);
        packets_written++;
        if (long_requests) {
            APIControlPacket header;
            std::memcpy(&header, data, sizeof(header));
            request.append(data + sizeof(header), length - sizeof(header));
            const bool last = request.size() == header.long_packet.total_length;
            // the header comes back as the firmware sends what starts with a 0: in a long packet
            packets.push_back(last ? "answer" : long_packet_of(std::string(data, sizeof(header))));
        }
        return length;
    }
    static std::string long_packet_of(const std::string& part) {
        APIControlPacket header = {};
        header.type = LONG_PACKET;
        header.long_packet.total_length = part.size();
        header.long_packet.packet_number = 1;
        return std::string(reinterpret_cast<char*>(&header), sizeof(header)) + part;
    }
    ssize_t read_packet(char* data, unsigned int length, unsigned int more_timeout_ms, bool /* continued */) override {
        more_timeouts.push_back(more_timeout_ms);
        if (more_timeouts.size() > packets.size()) {
            if (none_is_0) {
                return 0;
            }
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
        // the motor asks for 250 ms more
        ListFile file;
        APIControlPacket request = {};
        request.type = TIMEOUT_REQUEST;
        request.timeout_request.timeout_us = 250 * 1000;
        file.packets = {std::string(reinterpret_cast<char*>(&request), sizeof(request)), "answer"};
        assert(ask(file, answer) == 6 && answer == "answer");
        assert(file.more_timeouts == std::vector<unsigned int>({0, 250}));
    }
    // a long answer in three packets, the last one padded as a CAN FD frame is
    const std::string text = std::string(56, 'a') + std::string(1, '\0') + std::string(55, 'b') + "cde";
    {
        ListFile file;
        file.packets = {long_packet(115, 1, text.substr(0, 56)), long_packet(115, 2, text.substr(56, 56)),
                        long_packet(115, 3, text.substr(112) + std::string(5, '\0'))};
        assert(ask(file, answer) == 115 && answer == text);
        // a buffer of just the answer's length, less than a packet with its header
        ListFile exact;
        exact.packets = file.packets;
        assert(ask(exact, answer, 115) == 115 && answer == text);
        // not if it does not fit
        ListFile small;
        small.packets = file.packets;
        assert(ask(small, answer, 64) == -EINVAL);
    }
    {
        // a packet is missing: in the middle, at the start, at the end
        ListFile file;
        file.packets = {long_packet(115, 1, text.substr(0, 56)), long_packet(115, 3, text.substr(112))};
        assert(ask(file, answer) == -EINVAL);
        ListFile late;
        late.packets = {long_packet(115, 2, text.substr(56, 56)), long_packet(115, 3, text.substr(112))};
        assert(ask(late, answer) == -EINVAL);
        ListFile cut;
        cut.none_is_0 = true;
        cut.packets = {long_packet(115, 1, text.substr(0, 56))};
        errno = 0;
        assert(ask(cut, answer) == -ETIMEDOUT && errno == ETIMEDOUT);
    }
    {
        // a transport that throws: unlocked all the same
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
        // a request of more than a packet goes in three, the first two answered with their headers
        ListFile file;
        file.long_requests = true;
        const std::string request = std::string(100, 'r') + std::string(50, 's');
        std::vector<char> data(64);
        assert(file.writeread(request.data(), request.size(), data.data(), data.size()) == 6);
        assert(std::string(data.data(), 6) == "answer" && file.request == request && file.packets_written == 3);
        assert(file.locks == 1 && file.unlocks == 1);
        // a motor that answers its first packet with text does not take it: that is the answer
        ListFile refused;
        refused.packets = {"error"};
        assert(refused.writeread(request.data(), request.size(), data.data(), data.size()) == 5 && refused.packets_written == 1);
        // a motor that has no answer to the first packet, and a transport that says so with 0 (usb)
        ListFile silent;
        silent.none_is_0 = true;
        assert(silent.writeread(request.data(), request.size(), data.data(), data.size()) == -ETIMEDOUT && silent.packets_written == 1);
        // the answers to the packets do not need the caller's buffer
        ListFile short_buffer;
        short_buffer.long_requests = true;
        assert(short_buffer.writeread(request.data(), request.size(), data.data(), 4) == 4 && short_buffer.request == request);
    }
    {
        // without control packets: what was sent
        ListFile file;
        file.set_control_packets(false);
        file.packets = {long_packet(3, 1, "abc")};
        assert(ask(file, answer) == sizeof(APIControlPacket) + 3);
    }
    return 0;
}
