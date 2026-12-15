#include "motor_eth_l2.h"

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>

#include <net/if.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <arpa/inet.h>
#include <linux/if_packet.h>
#include <net/ethernet.h>
#include <linux/filter.h>
#include <net/if_arp.h>

#include <ifaddrs.h>
#include <array>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <vector>
#include <utility> // for std::pair

#include "poll.h"

namespace obot {

class RuntimeHexDumpException : public RuntimeException {
 public:
    RuntimeHexDumpException(const std::string& msg, uint8_t* data_ptr, int length) :
        RuntimeException(
            msg + "\n" + hex_dump(data_ptr, length)) {}
    static std::string hex_dump(uint8_t* data_ptr, int length) {
        std::stringstream stream;
        stream << "    hex dump length: " << length;
        stream << std::hex << std::setfill('0') << std::setw(2);
        for (int i = 0; i < length; i++) {
            if (i % 16 == 0) {
                stream << "\n    ";
            }
            stream << std::setw(2) << (int)data_ptr[i] << " ";
        }
        return stream.str();
    }
};


// Returns a vector of pairs: {Item, Count}
template <typename T>
std::vector<std::pair<T, int>> get_duplicate_counts(std::vector<T> vec) {
    std::vector<std::pair<T, int>> duplicates;
    if (vec.empty()) return duplicates;
    std::sort(vec.begin(), vec.end());

    T current_item = vec[0];
    int count = 1;

    for (size_t i = 1; i < vec.size(); ++i) {
        if (vec[i] == current_item) {
            count++; // Sequence continues
        } else {
            // Sequence broke. Was it a duplicate?
            if (count > 1) {
                duplicates.push_back({current_item, count});
            }
            // Reset for the new item
            current_item = vec[i];
            count = 1;
        }
    }

    // last run
    if (count > 1) {
        duplicates.push_back({current_item, count});
    }

    return duplicates;
}

enum class L2MessageType {
    OBOT_CMD            = 0x01,
    OBOT_CMD_STATUS     = 0x02,
    OBOT_STATUS         = 0x03,
    OBOT_ASCII_CMD      = 0x04,
    OBOT_ASCII_RESPONSE = 0x05,
    OBOT_ENUM           = 0xF,
};

constexpr int MAX_ETH_L2_PAYLOAD_SIZE = 3000;
constexpr unsigned int MIN_ETH_L2_FRAME_SIZE = 60;
constexpr int MAX_PAYLOAD_LENGTH = 64;
using mac_t = std::array<uint8_t, 6>;
struct L2Frame {
    mac_t dst_mac = {};
    mac_t src_mac = {};
    uint8_t ethertype[2] = {0x88, 0xB5};
    uint8_t reserved[6] = {};
    uint8_t payload[MAX_ETH_L2_PAYLOAD_SIZE] = {};
};
constexpr int L2_HEADER_SIZE = sizeof(L2Frame) - sizeof(L2Frame::payload);
static_assert(L2_HEADER_SIZE == 20);

struct Payload {
    uint16_t topic_id;
    uint16_t length;
    uint8_t* data;
};
constexpr int PAYLOAD_HEADER_SIZE = sizeof(Payload::topic_id) + sizeof(Payload::length);
static_assert(PAYLOAD_HEADER_SIZE == 4);

struct TopicId {
    uint16_t node_id:4;
    uint16_t bus_id:3;
    uint16_t type:4;
};

mac_t str2mac(std::string mac_str) {
    mac_t mac;
    if (sscanf(mac_str.c_str(), "%02hhx:%02hhx:%02hhx:%02hhx:%02hhx:%02hhx",
               &mac[0], &mac[1], &mac[2],
               &mac[3], &mac[4], &mac[5]) == 6) {
    } else {
        throw RuntimeException("Invalid MAC address format (" + mac_str + ")");
    }
    return mac;
}

std::string mac2str(const mac_t& mac) {
    char hex_string[18];
    snprintf(hex_string, sizeof(hex_string), "%02x:%02x:%02x:%02x:%02x:%02x",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return hex_string;
}

mac_t get_interface_mac_address(int fd, std::string interface) {
    mac_t mac{};
    if (interface != "any") {
        struct ifreq ifr = {};
        std::strncpy(ifr.ifr_name, interface.c_str(), IFNAMSIZ - 1);
        if (ioctl(fd, SIOCGIFHWADDR, &ifr) == -1) {
            throw RuntimeErrnoException("ioctl SIOCGIFHWADDR failed for " + interface);
        }
        std::memcpy(mac.data(), ifr.ifr_hwaddr.sa_data, 6);
    }
    return mac;
}

std::string get_primary_ifname(const std::string& input_name) {
    // 1. Get the unique hardware index for whatever name was provided
    unsigned int if_index = if_nametoindex(input_name.c_str());

    if (if_index == 0) {
        // Interface doesn't exist or is down; fallback to the provided name
        return input_name;
    }

    // 2. Map the index back to a name. The kernel always returns the primary
    // name.
    char primary_name[IF_NAMESIZE];
    if (if_indextoname(if_index, primary_name) != nullptr) {
        return std::string(primary_name);
    }

    return input_name; // Fallback
}

std::vector<std::string> get_eth_interfaces() {
    std::vector<std::string> interfaces;
    struct ifaddrs *addrs, *tmp;

    if (getifaddrs(&addrs)) {
        throw RuntimeException("Error getting interfaces: " + std::to_string(errno) + ": " + strerror(errno));
    }
    tmp = addrs;

    while (tmp) {
        //std::cout << "interface: " << tmp->ifa_name << " flags " << tmp->ifa_flags << std::endl;
        // test if interface is ethernet
        if (tmp->ifa_flags & IFF_UP) {
            struct sockaddr_ll* sll = (struct sockaddr_ll*)tmp->ifa_addr;
            if (sll && sll->sll_hatype == ARPHRD_ETHER) {
                //printf("Interface %s is Ethernet-compatible\n", tmp->ifa_name);
                interfaces.push_back(tmp->ifa_name);
            }
        }
        tmp = tmp->ifa_next;
    }
    if (interfaces.empty()) {
        throw RuntimeException("No valid ETH interfaces found");
    } else {
        // std::cout << "Found ETH interfaces: ";
        // for (auto &s : interfaces) {
        //     std::cout << s << " ";
        // }
        // std::cout << std::endl;
    }
    freeifaddrs(addrs);
    return interfaces;
}

class L2File : public TextFile {
 public:
    // lock: of the node, for all that is asked of it. Its text api and its status are
    // not asked at the same time: a status request that comes with a text request is at
    // times not answered. Without one the file has a lock of its own.
    L2File(std::string interface, mac_t dst_mac, L2MessageType cmd_type, L2MessageType cmd_status_type, L2MessageType status_type, NamedLock* lock = nullptr) :
        cmd_type_(cmd_type),
        cmd_status_type_(cmd_status_type),
        status_type_(status_type),
        dst_mac_(dst_mac),
        interface_(interface),
        own_lock_(lock == nullptr ? std::make_unique<NamedLock>(lock_name(interface, dst_mac)) : nullptr) {
        exchange_lock_ = lock == nullptr ? own_lock_.get() : lock;
        // a throw from here on skips ~L2File
        try {
            open();
        } catch (...) {
            close();
            throw;
        }
    }

    void open() {
        fd_ = ::socket(AF_PACKET, SOCK_RAW, htons(0x88b5));
        if (fd_ < 0) {
            throw RuntimeErrnoException("socket failed for " + interface_);
        }

        if (fcntl(fd_, F_SETFL, O_NONBLOCK) < 0) {
            throw RuntimeErrnoException("socket set non-block failed for " + interface_);
        }

        node_id_ = dst_mac_[5];
        TopicId topic_id{
            .node_id = node_id_,
            .bus_id = 0,
            .type = static_cast<uint16_t>(status_type_)};
        uint16_t topic_id_uint = 0;
        if (status_type_ != L2MessageType::OBOT_ENUM) {
            std::memcpy(&topic_id_uint, &topic_id, sizeof(topic_id_uint));
        }

        set_eth_packet_filter(fd_, dst_mac_, htons(topic_id_uint));
        flush();
        // still need to bind in order to send, I guess
        sockaddr_ll server_addr = {};
        server_addr.sll_family = AF_PACKET;
        server_addr.sll_protocol = htons(0x88B5);
        server_addr.sll_ifindex = if_nametoindex(interface_.c_str());

        int retval = bind(fd_, (struct sockaddr*)&server_addr, sizeof(server_addr));
        if (retval < 0) {
            throw RuntimeErrnoException("bind failed for " + interface_);
        }

        std::memcpy(&l2_frame_out_.dst_mac, &dst_mac_, sizeof(dst_mac_));
        mac_t src_mac = get_interface_mac_address(fd_, interface_);
        std::memcpy(&l2_frame_out_.src_mac, &src_mac, sizeof(src_mac));
    }

    void close() {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

    // Without this, every constructed L2File leaks its socket: a long-lived process that
    // probes many addresses exhausts its descriptor table.
    ~L2File() override {
        unlock();
        close();
    }

    void flush() {
        // flush frames received before filter
        char buf[MAX_ETH_L2_PAYLOAD_SIZE];
        while (true) {
            int retval = ::read(fd_, buf, MAX_ETH_L2_PAYLOAD_SIZE);
            if (retval < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    break;
                } else {
                    throw RuntimeErrnoException("read error during flush");
                }
            }
        }
    }

    void set_eth_packet_filter(int fd, mac_t mac, uint16_t topic_id) {
        uint32_t word1;
        std::memcpy(&word1, mac.data(), 4);
        word1 = htonl(word1);
        uint16_t word2;
        std::memcpy(&word2, mac.data() + 4, 2);
        word2 = htons(word2);

        mac_t dst_mac = get_interface_mac_address(fd_, interface_);
        uint32_t dst_word1;
        std::memcpy(&dst_word1, dst_mac.data(), 4);
        dst_word1 = htonl(dst_word1);
        uint16_t dst_word2;
        std::memcpy(&dst_word2, dst_mac.data() + 4, 2);
        dst_word2 = htons(dst_word2);
        // Set Berkeley Packet Filter to only receive packets with mac matching
        if (topic_id != 0) {
            struct sock_filter bpf_code[] = {
                // 0. Load the first 4 bytes of the dst MAC (Offset 0)
                {BPF_LD + BPF_W + BPF_ABS, 0, 0, 0},
                // 1. If it DOES NOT match, jump 11 instructions forward (to reject)
                {BPF_JMP + BPF_JEQ + BPF_K, 0, 11, dst_word1},
                // 2. Load the last 2 bytes of the dst MAC (Offset 4)
                {BPF_LD + BPF_H + BPF_ABS, 0, 0, 4},
                // 3. If it DOES NOT match, jump 9 instructions forward (to reject)
                {BPF_JMP + BPF_JEQ + BPF_K, 0, 9, dst_word2},
                // Load first 4 bytes of Ethernet MAC
                {BPF_LD + BPF_W + BPF_ABS, 0, 0, 6}, // BPF_LD+BPF_W+BPF_ABS = 0x20, offset 6
                // Compare with dst_mac_[0..3]
                {BPF_JMP + BPF_JEQ + BPF_K, 0, 7, word1}, // BPF_JMP+BPF_JEQ+BPF_K = 0x15
                // Load next 2 bytes of Ethernet MAC
                {BPF_LD + BPF_H + BPF_ABS, 0, 0, 10}, // BPF_LD+BPF_H+BPF_ABS = 0x28, offset 10
                // Compare with dst_mac_[4..5]
                {BPF_JMP + BPF_JEQ + BPF_K, 0, 5, word2}, // BPF_JMP+BPF_JEQ+BPF_K = 0x15
                // Check first 4 bytes of payload accept zero
                {BPF_LD + BPF_W + BPF_ABS, 0, 0, 14},
                {BPF_JMP + BPF_JEQ + BPF_K, 0, 3, 0},
                // Check packet type field
                {BPF_LD + BPF_H + BPF_ABS, 0, 0, L2_HEADER_SIZE},
                {BPF_JMP + BPF_JEQ + BPF_K, 0, 1, htons(topic_id)},

                // Accept packet
                {BPF_RET + BPF_K, 0, 0, 0xFFFFFFFF}, // BPF_RET+BPF_K = 0x06, accept
                // Reject packet
                {BPF_RET + BPF_K, 0, 0, 0}, // BPF_RET+BPF_K = 0x06, drop
            };

            struct sock_fprog bpf_prog = {
                .len = sizeof(bpf_code) / sizeof(bpf_code[0]),
                .filter = bpf_code,
            };
            if (int result = setsockopt(fd, SOL_SOCKET, SO_ATTACH_FILTER, &bpf_prog, sizeof(bpf_prog)); result < 0) {
                throw RuntimeErrnoException("Failed to set BPF filter");
            }
        } else {
            // if topic id is 0 (enumeration)
            // check dst_mac is us

            struct sock_filter bpf_code[] = {
                // 0. Load the first 4 bytes of the dst MAC (Offset 0)
                {BPF_LD + BPF_W + BPF_ABS, 0, 0, 0},
                // 1. If it DOES NOT match, jump 6 instructions forward (to reject)
                {BPF_JMP + BPF_JEQ + BPF_K, 0, 6, dst_word1},

                // 2. Load the last 2 bytes of the dst MAC (Offset 4)
                {BPF_LD + BPF_H + BPF_ABS, 0, 0, 4},
                // 3. If it DOES NOT match, jump 4 instructions forward (to reject)
                {BPF_JMP + BPF_JEQ + BPF_K, 0, 4, dst_word2},

                // 4. Load 2 bytes from payload at offset 20
                // (14 bytes eth header + 6 bytes into payload)
                {BPF_LD + BPF_H + BPF_ABS, 0, 0, 20},
                // 5. Apply bitwise AND with 0x0780 mask
                {BPF_ALU + BPF_AND + BPF_K, 0, 0, 0x0780},
                // 6. If the result DOES NOT equal 0x0780, jump 1 instruction forward (to reject)
                {BPF_JMP + BPF_JEQ + BPF_K, 0, 1, 0x0780},

                // 7. Accept packet
                {BPF_RET + BPF_K, 0, 0, 0xFFFFFFFF},

                // 8. Reject packet
                {BPF_RET + BPF_K, 0, 0, 0},
            };

            struct sock_fprog bpf_prog = {
                .len = sizeof(bpf_code) / sizeof(bpf_code[0]),
                .filter = bpf_code,
            };
            if (int result = setsockopt(fd, SOL_SOCKET, SO_ATTACH_FILTER,
                                        &bpf_prog, sizeof(bpf_prog));
                result < 0) {
                throw RuntimeErrnoException("Failed to set BPF filter");
            }
        }
    }

    // The lock of an exchange, which also removes the packets that other programs
    // left. Taken and let go of once, however the functions below are called.
    void lock() {
        if (!held_) {
            TextFile::lock_exchange();
            held_ = true;
        }
    }

    void unlock() {
        if (held_) {
            TextFile::unlock_exchange();
            held_ = false;
        }
    }

    ssize_t _read(char* data, unsigned int length, bool request = false, bool flush = true, unsigned int more_timeout_ms = 0) {
        // a request and its answer are an exchange: unlocked also when this throws
        struct Unlock {
            L2File* file;
            ~Unlock() {
                if (file != nullptr) {
                    file->unlock();
                }
            }
        } unlock_at_end{request ? this : nullptr};
        if (request) {
            lock();
            TopicId topic_id{
                .node_id = node_id_,
                .bus_id = 0,
                .type = static_cast<uint16_t>(status_type_)};
            uint16_t topic_id_uint;
            std::memcpy(&topic_id_uint, &topic_id, sizeof(topic_id));
            Payload payload{
                .topic_id = htons(topic_id_uint),
            };
            std::memset(&l2_frame_out_.payload, 0, 64 - L2_HEADER_SIZE);
            std::memcpy(l2_frame_out_.payload, &payload, PAYLOAD_HEADER_SIZE);
            int length_out = MIN_ETH_L2_FRAME_SIZE;
            int result = send(fd_, &l2_frame_out_, length_out, 0);
            if (result < 0) {
                std::cout << RuntimeHexDumpException::hex_dump((uint8_t*)&l2_frame_out_, length_out) << std::endl;
                throw RuntimeErrnoException("eth write error");
            }
        }
        pollfd poll_fd{
            .fd = fd_,
            .events = POLLIN};

        int nbytes = -1;
        L2Frame frame{};
        // flush but save read frame
        while (flush) {
            L2Frame tmp_frame;
            int tmp_nbytes = ::read(fd_, &tmp_frame, sizeof(tmp_frame));
            if (tmp_nbytes < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    break;
                } else {
                    throw RuntimeErrnoException("read error during flush " + name());
                }
            } else {
                frame = tmp_frame;
                nbytes = tmp_nbytes;
            }
        }

        // if nothing from the no timeout flush/read, then do a timeout read
        if (nbytes < 0) {
            if (int poll_result = poll(&poll_fd, 1, timeout_ms_ + more_timeout_ms); poll_result < 0) {
                throw RuntimeErrnoException("poll error in read " + name());
            } else if (poll_result == 0) {
                throw RuntimeException("poll timeout in read " + name());
            }

            nbytes = ::read(fd_, &frame, sizeof(frame));
        }

        if (nbytes <= 0) {
            throw RuntimeErrnoException("eth read error " + name());
        }

        Payload payload{};
        std::memcpy(&payload, frame.payload, PAYLOAD_HEADER_SIZE);
        payload.topic_id = ntohs(payload.topic_id);
        payload.length = ntohs(payload.length);
        if (payload.length > MAX_PAYLOAD_LENGTH || payload.length > nbytes - L2_HEADER_SIZE - PAYLOAD_HEADER_SIZE) {
            throw RuntimeHexDumpException("payload length error: " + std::to_string(payload.length), reinterpret_cast<uint8_t*>(&frame), nbytes);
        }
        length = std::min(static_cast<unsigned int>(payload.length), length);
        std::memcpy(data, &frame.payload[PAYLOAD_HEADER_SIZE], length);
        return length;
    }

    // Waits for a frame and leaves it to be read. False if none came.
    bool wait_for_frame() {
        pollfd poll_fd{
            .fd = fd_,
            .events = POLLIN};
        return poll(&poll_fd, 1, timeout_ms_) > 0;
    }

    // unlocks what write() locked
    virtual ssize_t read(char* data, unsigned int length) {
        ssize_t retval;
        try {
            retval = read_response(data, length);
        } catch (...) {
            unlock();
            throw;
        }
        unlock();
        return retval;
    }

    virtual ssize_t write(const char* data, unsigned int length, bool writeread = false) {
        lock();
        try {
            return send_packet(data, length, writeread);
        } catch (...) {
            unlock();
            throw;
        }
    }

    virtual ssize_t writeread(const char* data_out, unsigned int length_out, char* data_in, unsigned int length_in) {
        return exchange(data_out, length_out, data_in, length_in);
    }

 protected:
    virtual void lock_exchange() override { lock(); }
    virtual void unlock_exchange() override { unlock(); }
    virtual ssize_t write_packet(const char* data, unsigned int length) override { return send_packet(data, length, true); }

    // the first packet of an answer is the last frame that has come, see _read()
    virtual ssize_t read_packet(char* data, unsigned int length, unsigned int more_timeout_ms, bool continued) override {
        ssize_t retval = _read(data, length, false, !continued, more_timeout_ms);
        const bool control_packet = retval >= static_cast<ssize_t>(sizeof(APIControlPacket)) && data[0] == 0;
        if (!continued && !control_packet && retval > 0) {
            // a string
            retval = strnlen(data, retval);
        }
        return retval;
    }

    ssize_t send_packet(const char* data, unsigned int length, bool writeread) {
        L2MessageType cmd_type = writeread ? cmd_status_type_ : cmd_type_;
        TopicId topic_id{
            .node_id = node_id_,
            .bus_id = 0,
            .type = static_cast<uint16_t>(cmd_type)};
        uint16_t topic_id_uint;
        std::memcpy(&topic_id_uint, &topic_id, sizeof(topic_id));
        Payload payload{
            .topic_id = htons(topic_id_uint),
            .length = htons(length),
        };
        std::memset(&l2_frame_out_.payload, 0, 64 - L2_HEADER_SIZE);
        std::memcpy(l2_frame_out_.payload, &payload, PAYLOAD_HEADER_SIZE);
        length = std::min(length, static_cast<unsigned int>(MAX_ETH_L2_PAYLOAD_SIZE));
        std::memcpy(l2_frame_out_.payload + PAYLOAD_HEADER_SIZE, data, length);
        int length_out = std::max(length + PAYLOAD_HEADER_SIZE + L2_HEADER_SIZE, MIN_ETH_L2_FRAME_SIZE);
        int result = send(fd_, &l2_frame_out_, length_out, 0);
        if (result < 0) {
            std::cout << RuntimeHexDumpException::hex_dump((uint8_t*)&l2_frame_out_, length_out) << std::endl;
            throw RuntimeErrnoException("eth write error " + name());
        }
        return length_out;
    }

 public:
    std::string name() const {
        return interface_ + "-" + mac2str(dst_mac_);
    }

    int fd_ = -1;
    L2MessageType cmd_type_, cmd_status_type_, status_type_;
    std::string interface_;
    mac_t dst_mac_;
    int timeout_ms_ = 10;
    L2Frame l2_frame_out_;
    uint8_t node_id_;

    static std::string lock_name(const std::string& interface, const mac_t& mac) {
        return get_primary_ifname(interface) + "-" + mac2str(mac);
    }

 private:
    std::unique_ptr<NamedLock> own_lock_;
    bool held_ = false;
};

MotorEthL2::MotorEthL2(std::string address, bool identify) {
    std::string interface;
    std::string mac;
    if (int n = address.rfind("-"); n == std::string::npos) {
        interface = "any";
        mac = address;
    } else {
        interface = address.substr(0, n);
        mac = address.substr(n + 1, -1);
    }
    mac_t dst_mac = str2mac(mac);
    devnum_ = dst_mac[5];
    dev_path_ = mac;

    if (interface == "any") {
        auto interfaces = get_eth_interfaces();
        for (auto& tmp_interface : interfaces) {
            L2File motor_txt(tmp_interface, dst_mac, L2MessageType::OBOT_ASCII_CMD, L2MessageType::OBOT_ASCII_CMD, L2MessageType::OBOT_ASCII_RESPONSE);
            try {
                std::string str_out = "messages_version";
                char str_in[64];
                motor_txt.writeread(str_out.c_str(), str_out.length(), str_in, 64);
                interface = tmp_interface;
                break;
            } catch (RuntimeException& e) {}
        }
        if (interface == "any") {
            throw RuntimeException(mac + " not found");
        }
    }

    base_path_ = interface;

    node_lock_ = std::make_unique<NamedLock>(L2File::lock_name(interface, dst_mac));
    realtime_file_ = std::unique_ptr<L2File>(new L2File(interface, dst_mac, L2MessageType::OBOT_CMD, L2MessageType::OBOT_CMD_STATUS, L2MessageType::OBOT_STATUS, node_lock_.get()));
    set_exclusive_lock(L2File::lock_name(interface, dst_mac));
    open();

    motor_txt_ = std::move(std::unique_ptr<L2File>(new L2File(interface, dst_mac, L2MessageType::OBOT_ASCII_CMD, L2MessageType::OBOT_ASCII_CMD, L2MessageType::OBOT_ASCII_RESPONSE, node_lock_.get())));

    if (identify) {
        read_description();
    } else {
        identified_ = false;
        name_ = mac;
    }
    connected_ = true;
}

MotorEthL2::~MotorEthL2() {
    // before the lock that it uses
    motor_txt_.reset();
}

uint32_t MotorEthL2::timeout_ms_ = 10;
void MotorEthL2::set_timeout_ms(int timeout_ms) {
    timeout_ms_ = timeout_ms;
    static_cast<L2File*>(motor_txt_.get())->timeout_ms_ = timeout_ms;
}

void MotorEthL2::open() {
}


ssize_t MotorEthL2::read() {
    L2Frame frame_in;
    int nbytes = 0;
    if (int retval = realtime_file_->_read(reinterpret_cast<char*>(&frame_in), sizeof(frame_in), send_read_request_);
        retval < 0) {
        throw RuntimeErrnoException("Error on EthL2 read");
    } else {
        nbytes = std::min(retval, static_cast<int>(sizeof(status_)));
        std::memcpy(&status_, &frame_in, nbytes);
    }
    return nbytes;
}

ssize_t MotorEthL2::write() {
    if (!write_allowed()) {
        return -1;
    }
    int nbytes = 0;
    if (int retval = realtime_file_->write(reinterpret_cast<const char*>(&command_), sizeof(command_), cmd_status_req_);
        retval < 0) {
        realtime_file_->unlock();
        throw RuntimeErrnoException("Error on EthL2 write");
    } else {
        nbytes = retval;
    }
    if (cmd_status_req_) {
        // The status in answer ends the exchange. It is left for read(), which may come
        // much later or not at all, so the lock is not kept for it.
        realtime_file_->wait_for_frame();
    }
    realtime_file_->unlock();
    return nbytes;
}


std::vector<std::string> MotorEthL2::enumerate_eth_l2_devices(std::string interface) {
    std::vector<std::string> devices;
    std::vector<std::string> interfaces;
    if (interface == "any") {
        interfaces = get_eth_interfaces();
    } else {
        interfaces.push_back(interface);
    }

    std::vector<std::unique_ptr<L2File>> l2_files;
    for (const std::string& interface : interfaces) {
        l2_files.push_back(std::make_unique<L2File>(
            interface,
            mac_t{0x03, 0x00, 0x13, 0x00, 0xff, 0xff},
            L2MessageType::OBOT_ENUM,
            L2MessageType::OBOT_ENUM,
            L2MessageType::OBOT_ENUM));
        int nbytes = l2_files[l2_files.size() - 1]->write(0, 0);
        ;
        if (nbytes < 0) {
            throw RuntimeErrnoException("Error writing broadcast to " + interface);
        }
    }

    std::vector<struct pollfd> pollfds;
    pollfds.reserve(l2_files.size());
    for (const auto& l2_file : l2_files) {
        struct pollfd pfd = {};
        pfd.fd = l2_file->fd_; // Assuming fd_ is accessible, or use l2_file->fd()
        pfd.events = POLLIN;
        pollfds.push_back(pfd);
    }
    Timer t(timeout_ms_ * 1000 * 1000); // 10 ms
    do {
        struct timespec timeout = {};
        uint64_t remaining_ns = t.get_time_remaining_ns();
        if (remaining_ns == 0) {
            break;
        }
        timeout.tv_nsec = remaining_ns % 1'000'000'000;

        // Poll all interfaces simultaneously
        int poll_result = ::ppoll(pollfds.data(), pollfds.size(), &timeout, nullptr /*sigmask*/);

        if (poll_result > 0) {
            // Check which file descriptors have data ready
            for (size_t i = 0; i < pollfds.size(); ++i) {
                if (pollfds[i].revents & POLLIN) {
                    uint8_t buffer[1500]; // Standard Ethernet MTU
                    int nbytes = ::recv(pollfds[i].fd, buffer, sizeof(buffer), 0);
                    if (nbytes >= 14) { // At least a valid Ethernet header
                        // buffer[0-5]:  Destination MAC
                        // buffer[6-11]: Source MAC (The Motor Controller's MAC)
                        // buffer[12-13]: EtherType

                        std::string if_name = l2_files[i]->interface_;
                        obot::mac_t src_mac;
                        std::memcpy(src_mac.data(), &buffer[6], 6);
                        devices.push_back(if_name + "-" + mac2str(src_mac));
                    } else if (nbytes < 0) {
                        throw RuntimeErrnoException("Error reading " + l2_files[i]->interface_);
                    }
                }
            }
        } else if (poll_result < 0) {
            throw RuntimeErrnoException("Error polling interfaces: " + std::to_string(errno) + ": " + strerror(errno));
        }
    } while (t.get_time_remaining_ns() > 0);

    if (auto duplicate_counts = get_duplicate_counts(devices); duplicate_counts.size() > 0) {
        std::string str;
        for (const auto& [item, count] : duplicate_counts) {
            str += "Item " + item + " appeared " + std::to_string(count) + " times\n";
        }
        std::cerr << str;
        throw RuntimeException(str);
    }

    std::sort(devices.begin(), devices.end());
    return devices;
}


}; // namespace obot
