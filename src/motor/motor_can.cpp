#include "motor_can.h"

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#if __has_include(<charconv>)
#include <charconv>
#endif

#include <net/if.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <sys/stat.h>

#include <linux/can.h>
#include <linux/can/raw.h>

#include <ifaddrs.h>

#include "poll.h"
#include <chrono>
#include <fcntl.h>
#include <sys/file.h>

namespace obot {

class CANFile : public TextFile {
 public:
    // lock file to prevent multiple instances at the same time
    CANFile(std::string ifname, uint32_t devnum) :
        devnum_(devnum),
        lock_file_(ifname + ":" + std::to_string(devnum)) {
        ifname_ = ifname;
        open();
    }

    ~CANFile() override {
        close();
    }

    void open() {
        fd_ = MotorCAN::open_socket(ifname_);
        struct can_filter rfilter[1];
        rfilter[0].can_id = 5 << 7 | devnum_;
        rfilter[0].can_mask = 0x7FF | CAN_EFF_FLAG | CAN_RTR_FLAG;

        if (setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter, sizeof(rfilter))) {
            int saved = errno;
            close();
            throw RuntimeException("Error setting filter for " + ifname_ + ":" + std::to_string(devnum_) + ": " + std::to_string(saved) + ": " + strerror(saved));
        }
    }

    void close() {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

    void flush() {
        struct canfd_frame frame;
        pollfd tmp;
        tmp.fd = fd_;
        tmp.events = POLLIN;
        int poll_result;
        do {
            poll_result = ::poll(&tmp, 1, 0);
            if (poll_result > 0) {
                int nbytes = ::read(fd_, &frame, sizeof(struct canfd_frame));
                if (nbytes < 0) {
                    throw RuntimeErrnoException("Read error during flush");
                }
            }
        } while (poll_result > 0);
        if (poll_result < 0) {
            throw RuntimeErrnoException("Poll error durning flush");
        }
    }

    // use a lock file to provide exclusive access to the CAN device during a
    // write followed by read interface to the text api
    int lock() {
        int err = lock_file_.lock();
        // option 1: open and close the socket - throughput at 600 packets/second
        // option 2: flush the socket - throughput at 620 packets/second
        // open();
        flush();
        return err;
    }

    int unlock() {
        return lock_file_.unlock();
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

    virtual ssize_t write(const char* data, unsigned int length) {
        lock();
        try {
            return write_packet(data, length);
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

    virtual ssize_t read_packet(char* data, unsigned int length, unsigned int more_timeout_ms, bool /* continued */) override {
        struct canfd_frame frame;
        pollfd tmp;
        tmp.fd = fd_;
        tmp.events = POLLIN;
        int nbytes = 0;
        int length_recv = 0;
        int poll_result = ::poll(&tmp, 1, timeout_ms_ + more_timeout_ms /* ms */);
        int can_id = 5 << 7 | devnum_;
        if (poll_result > 0) {
            nbytes = ::read(fd_, &frame, sizeof(struct canfd_frame));
            if (nbytes > 0) {
                if (frame.can_id == can_id) {
                    length_recv = std::min(length, (unsigned int)frame.len);
                    if (frame.data[0] != 0) {
                        // an ascii packet, not a special control packet
                        // search for embedded 0 terminator
                        length_recv = strnlen((const char*)frame.data, length_recv);
                    }
                    std::memcpy(data, frame.data, length_recv);
                }
            }
        } else {
            if (poll_result == 0) {
                throw RuntimeException("poll timeout on can id: " + std::to_string(devnum_));
            } else {
                throw RuntimeErrnoException("poll error on can id: " + std::to_string(devnum_));
            }
        }
        return length_recv;
    }

    virtual ssize_t write_packet(const char* data, unsigned int length) override {
        struct canfd_frame frame = {};
        // Text is sent with a 0 after it, which the node ends the request at. Not a
        // control packet, where it would count as a byte, and not text that fills the
        // frame: the node's buffer has the 0 after that.
        const bool control_packet = length > 0 && data[0] == 0;
        length = std::min(length, (unsigned int)CANFD_MAX_DLEN);
        const bool end_with_0 = !control_packet && length < CANFD_MAX_DLEN;
        frame.can_id = 4 << 7 | devnum_;
        frame.len = length + (end_with_0 ? 1 : 0);
        frame.flags = CANFD_BRS;
        std::memcpy(frame.data, data, length);

        int nbytes = ::write(fd_, &frame, sizeof(struct canfd_frame));
        if (nbytes < 0) {
            throw RuntimeException("Error writing canfile " + std::to_string(devnum_) + ": " + std::to_string(errno) + ": " + strerror(errno));
        }
        return nbytes;
    }

 public:
    int fd_ = -1;
    uint32_t devnum_;
    int timeout_ms_ = MotorCAN::get_default_timeout_ms();
    std::string ifname_;
    LockFile lock_file_;
};

// The file of a lock between programs, see MotorCAN::set_lock_requests(). -1, and a
// line on stderr, if there is no having it: the requests then go out as without it.
static int open_lock_file(const std::string& name) {
    const std::string path = "/tmp/obot." + name + ".lock";
    int fd = LockFile::open_file(path);
    if (fd < 0) {
        std::cerr << "No lock for CAN requests, " << path << ": " << strerror(errno) << std::endl;
    }
    return fd;
}

// The lock for as long as this lives; none with fd -1. flock, so it is between any two
// descriptors, those of one program too, and gone with a program that ends.
class RequestLock {
 public:
    explicit RequestLock(int fd) :
        fd_(fd) {
        if (fd_ < 0 || ::flock(fd_, LOCK_EX | LOCK_NB) == 0) {
            return;
        }
        // Another program has it. Asked for again and again, not waited for in flock:
        // that wait has no end if the other program is stopped where it has the lock
        // (ctrl-z), and ctrl-c does not end it either.
        const auto wait_end = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        const struct timespec pause = {0, 20 * 1000};
        while (errno == EWOULDBLOCK || errno == EINTR) {
            if (std::chrono::steady_clock::now() > wait_end) {
                timed_out_ = true;
                break;
            }
            ::nanosleep(&pause, nullptr);
            if (::flock(fd_, LOCK_EX | LOCK_NB) == 0) {
                return;
            }
        }
        fd_ = -1;
    }
    ~RequestLock() {
        if (fd_ >= 0) {
            ::flock(fd_, LOCK_UN);
        }
    }
    RequestLock(const RequestLock&) = delete;
    RequestLock& operator=(const RequestLock&) = delete;
    bool locked() const { return fd_ >= 0; }
    // Another program kept the lock for longer than any request takes: there is none.
    bool timed_out() const { return timed_out_; }

 private:
    int fd_;
    bool timed_out_ = false;
};

static void say_lock_timed_out(const std::string& name) {
    std::cerr << "CAN request lock /tmp/obot." << name << ".lock: another program has kept it for 1 s, going on without it" << std::endl;
}

// The file and the lock of an enumeration, for as long as this lives. One for all
// the interfaces: a program can ask on all of them at once ("any").
class EnumLock {
 public:
    EnumLock() :
        fd_(MotorCAN::get_lock_requests() ? open_lock_file("can.enum") : -1),
        lock_(fd_) {
        if (lock_.timed_out()) {
            say_lock_timed_out("can.enum");
        }
    }
    ~EnumLock() {
        if (fd_ >= 0) {
            // which lets go of the lock as well
            ::close(fd_);
        }
    }

 private:
    int fd_;
    RequestLock lock_;
};

// A node's reply to an enum request that goes to it alone. false without a
// reply, and with the empty reply of firmware from before EnumResponse.
static bool read_enum(const std::string& ifname, uint32_t devnum,
                      int timeout_ms, EnumResponse& response) {
    // the reply has the id of the request
    const EnumLock lock;
    int fd = MotorCAN::open_socket(ifname);
    struct can_filter rfilter[1];
    rfilter[0].can_id = 0xf << 7 | devnum;
    rfilter[0].can_mask = 0x7FF | CAN_EFF_FLAG | CAN_RTR_FLAG;
    struct canfd_frame frame = {};
    frame.can_id = 0xf << 7 | devnum;
    frame.flags = CANFD_BRS;
    bool result = false;
    if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter, sizeof(rfilter)) ==
            0 &&
        ::write(fd, &frame, sizeof(frame)) == sizeof(frame)) {
        pollfd tmp = {};
        tmp.fd = fd;
        tmp.events = POLLIN;
        // Until the reply or the end of the time. Frames of other ids can be here: what
        // came before the filter was set.
        const auto wait_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        const uint32_t enum_id = 0xf << 7 | devnum;
        for (;;) {
            auto left_us = std::chrono::duration_cast<std::chrono::microseconds>(wait_end - std::chrono::steady_clock::now()).count();
            int wait_ms = left_us <= 0 ? 0 : static_cast<int>((left_us + 999) / 1000);
            if (::poll(&tmp, 1, wait_ms) <= 0 || ::read(fd, &frame, sizeof(frame)) <= 0) {
                break;
            }
            if (frame.can_id != enum_id) {
                continue;
            }
            if (frame.len >= sizeof(response)) {
                std::memcpy(&response, frame.data, sizeof(response));
                result = true;
            }
            break;
        }
    }
    ::close(fd);
    return result;
}

MotorCAN::MotorCAN(std::string address, bool identify) {
    int n = address.find(":");
    if (n == std::string::npos) {
        throw RuntimeException("Error parsing address " + address + ": missing ':'");
    } else {
        dev_path_ = address.substr(0, n);
        std::string tmp = address.substr(n + 1, -1);
        if (!tmp.size()) {
            devnum_ = 1;
        } else {
            try {
                // base 0 for auto-detect base
                devnum_ = std::stoi(tmp, nullptr, 0);
            } catch (std::exception& e) {
                throw RuntimeException("Error parsing address " + address + ": " + e.what());
            }
        }
    }
    open();
    struct can_filter rfilter[1];
    rfilter[0].can_id = 3 << 7 | devnum_;
    rfilter[0].can_mask = 0x7FF | CAN_EFF_FLAG | CAN_RTR_FLAG;

    if (setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter, sizeof(rfilter))) {
        throw RuntimeException("Error setting filter for " + dev_path_ + ": " + std::to_string(errno) + ": " + strerror(errno));
    }

    motor_txt_ = std::move(std::unique_ptr<CANFile>(new CANFile(dev_path_, devnum_)));

    // The description is the node's enum reply: nothing is asked through the
    // text api, which a node may not have. Earlier firmware has it only there.
    EnumResponse enum_response;
    if (!identify) {
        identified_ = false;
        name_ = address;
    } else if (read_enum(dev_path_, devnum_, timeout_ms_, enum_response)) {
        parse_enum(enum_response);
    } else {
        read_description();
    }
    // hex in base_path_ for convenience
#if __has_include(<charconv>)
    char buffer[5] = {"0x"};
    std::to_chars(buffer + 2, buffer + 4, devnum_, 16);
    base_path_ = buffer;
#endif
    // last: nothing after it throws, and the destructor, which closes it, is not run
    // for a constructor that throws
    if (lock_requests_) {
        fd_status_lock_ = open_lock_file(dev_path_ + ":" + std::to_string(devnum_) + ".status");
    }
}

MotorCAN::~MotorCAN() {
    if (fd_status_lock_ >= 0) {
        ::close(fd_status_lock_);
    }
}

uint32_t MotorCAN::timeout_ms_ = 10;
bool MotorCAN::lock_requests_ = false;
void MotorCAN::set_timeout_ms(int timeout_ms) {
    timeout_ms_ = timeout_ms;
    static_cast<CANFile*>(motor_txt_.get())->timeout_ms_ = timeout_ms;
}

void MotorCAN::open() {
    fd_ = open_socket(dev_path_);
}

int MotorCAN::open_socket(std::string if_name) {
    struct sockaddr_can addr;
    struct ifreq ifr;
    int canfd_on = 1;

    // ifr_name has room for the name of an interface and no more: what else is given
    // as one (a typo on the command line) is none
    if (if_name.size() >= sizeof(ifr.ifr_name)) {
        throw RuntimeException("No CAN interface " + if_name);
    }

    int fd;
    if ((fd = socket(PF_CAN, SOCK_RAW, CAN_RAW)) == -1) {
        throw RuntimeException("Error opening socket for " + if_name + ": " + std::to_string(errno) + ": " + strerror(errno));
    }
    // an error from here on is with the socket closed
    auto error = [&](const std::string& what) {
        const int e = errno;
        ::close(fd);
        return RuntimeException(what + " " + if_name + ": " + std::to_string(e) + ": " + strerror(e));
    };
    if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &canfd_on, sizeof(canfd_on))) {
        throw error("Error enabling canfd for");
    }

    strcpy(ifr.ifr_name, if_name.c_str());

    if (if_name == "any") {
        ifr.ifr_ifindex = 0;
    } else {
        if (ioctl(fd, SIOCGIFINDEX, &ifr)) {
            throw error("Error getting ifindex for");
        }
    }

    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if (bind(fd, (struct sockaddr*)&addr, sizeof(addr)) == -1) {
        throw error("Error binding");
    }
    return fd;
}

ssize_t MotorCAN::read() {
    int current_timeout = 0;
    // A request and the wait for its answer, one program at a time: see
    // set_lock_requests(). Not for a read that does not wait, which would have to keep
    // the lock until the next one.
    const bool exchange = send_read_request_ && !cmd_status_req_ && !nonblock_;
    const RequestLock lock(exchange ? fd_status_lock_ : -1);
    if (lock.timed_out()) {
        // not a second for every read: no lock from here on
        say_lock_timed_out(dev_path_ + ":" + std::to_string(devnum_) + ".status");
        ::close(fd_status_lock_);
        fd_status_lock_ = -1;
    }
    if (lock.locked()) {
        // What is here already are the requests of the programs that had their turn
        // and the answers to them, which this socket was given too. Without them the
        // status that the wait below ends with is the answer to this request, and the
        // node has nothing left to send when the next program asks.
        struct canfd_frame frame;
        pollfd tmp = {};
        tmp.fd = fd_;
        tmp.events = POLLIN;
        while (::poll(&tmp, 1, 0) > 0 && ::read(fd_, &frame, sizeof(struct canfd_frame)) > 0) {
            if (frame.can_id == ((3 << 7) | devnum_) && frame.len > 0) {
                // a status all the same, if there is no answer
                std::memcpy(&status_, frame.data, std::min((size_t)frame.len, sizeof(status_)));
            }
        }
    }
    if (send_read_request_ && !cmd_status_req_) {
        struct canfd_frame frame = {
            .can_id = (3 << 7) | devnum_,
            .len = 0,
            .flags = CANFD_BRS};
        if (int nbytes = ::write(fd_, &frame, sizeof(struct canfd_frame));
            nbytes < 0) {
            throw RuntimeErrnoException("write read request error");
        }
        // In send_read_request mode allow up to timeout_ms_ for a response
        // This could still be tripped up if an unrequested status message comes in
        // But that should not be the normal case
        current_timeout = timeout_ms_;
    } else if (cmd_status_req_) {
        // also keep the timeout
        current_timeout = timeout_ms_;
    }
    if (nonblock_) {
        // only what has arrived, see set_nonblock()
        current_timeout = 0;
    }

    struct canfd_frame frame;
    pollfd tmp;
    tmp.fd = fd_;
    tmp.events = POLLIN;

    int poll_result;
    int nbytes = 0;
    bool status_received = false;
    const auto wait_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(current_timeout);
    do {
        // The wait is for the first status. After it, and when the time is up, only
        // what else has arrived is taken.
        int wait_ms = 0;
        if (current_timeout > 0 && !status_received) {
            // what is left, a part of a ms as a whole one
            auto left_us = std::chrono::duration_cast<std::chrono::microseconds>(wait_end - std::chrono::steady_clock::now()).count();
            wait_ms = left_us <= 0 ? 0 : static_cast<int>((left_us + 999) / 1000);
        }
        poll_result = ::poll(&tmp, 1, wait_ms /* ms */);
        if (poll_result > 0) {
            int frame_bytes = ::read(fd_, &frame, sizeof(struct canfd_frame));
            if (frame_bytes < 0) {
                // the error is in errno
                return frame_bytes;
            }
            // A status has data. A frame with this id and none is a request for a
            // status, that of another program on this interface: a socket is also
            // given what the other sockets of its host send. It is not the answer, and
            // the wait goes on.
            if (frame_bytes > 0 && frame.can_id == ((3 << 7) | devnum_) && frame.len > 0) {
                int length = std::min((size_t)frame.len, sizeof(status_));
                std::memcpy(&status_, frame.data, length);
                status_received = true;
                nbytes = frame_bytes;
            }
        }
    } while (poll_result > 0);
    if (nonblock_ && !status_received) {
        errno = EAGAIN;
        return -1;
    }
    return nbytes;
}

ssize_t MotorCAN::write() {
    struct canfd_frame frame = {
        // 1 : command, 2: command/req status
        .can_id = ((cmd_status_req_ ? 2 : 1) << 7) | devnum_,
        .len = 48, //sizeof(command_);
        .flags = CANFD_BRS};
    std::memcpy(frame.data, &command_, sizeof(command_));

    int nbytes = ::write(fd_, &frame, sizeof(struct canfd_frame));
    if (nbytes < 0) {
        throw RuntimeException("Error writing can " + dev_path_ + ": " + std::to_string(errno) + ": " + strerror(errno));
    }
    return nbytes;
}


static std::vector<std::string> get_can_interfaces() {
    std::vector<std::string> interfaces;
    struct ifaddrs *addrs, *tmp;

    if (getifaddrs(&addrs)) {
        throw RuntimeException("Error getting interfaces: " + std::to_string(errno) + ": " + strerror(errno));
    }
    tmp = addrs;

    while (tmp) {
        // std::cout << "interface: " << tmp->ifa_name << " flags " << tmp->ifa_flags << std::endl;
        try {
            // test if interface supports can
            if (tmp->ifa_flags & IFF_UP) {
                int fd = MotorCAN::open_socket(tmp->ifa_name);
                interfaces.push_back(tmp->ifa_name);
                ::close(fd);
            }
        } catch (RuntimeException& e) {}

        tmp = tmp->ifa_next;
    }
    if (interfaces.empty()) {
        throw RuntimeException("No valid CAN interfaces found");
    } else {
        std::cout << "Found CAN interfaces: ";
        for (auto& s : interfaces) {
            std::cout << s << " ";
        }
        std::cout << std::endl;
    }
    freeifaddrs(addrs);
    return interfaces;
}

std::vector<std::string> MotorCAN::enumerate_can_devices(std::string interface) {
    // The replies are of the ids that a program asks single nodes with, see read_enum()
    const EnumLock lock;
    std::vector<std::string> devices;
    std::vector<std::string> interfaces;
    if (interface == "any") {
        interfaces = get_can_interfaces();
    } else {
        interfaces.push_back(interface);
    }

    int fd = open_socket(interface);
    struct can_filter rfilter[1];
    rfilter[0].can_id = 0x780;
    rfilter[0].can_mask = 0x780 | CAN_EFF_FLAG | CAN_RTR_FLAG;

    if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter, sizeof(rfilter))) {
        throw RuntimeException("Error setting filter for " + interface + ": " + std::to_string(errno) + ": " + strerror(errno));
    }


    for (std::string& interface : interfaces) {
        int write_fd = open_socket(interface);

        struct canfd_frame frame = {};
        frame.can_id = 0xf << 7 | 0x7f | CAN_RTR_FLAG;
        frame.len = 0;

        int nbytes = ::write(write_fd, &frame, sizeof(struct canfd_frame));
        if (nbytes < 0) {
            throw RuntimeException("Error writing can " + interface + ": " + std::to_string(errno) + ": " + strerror(errno));
        }
    }

    pollfd tmp;
    tmp.fd = fd;
    tmp.events = POLLIN;
    Timer t(timeout_ms_ * 1000 * 1000); // 10 ms
    do {
        struct timespec timeout = {};
        timeout.tv_nsec = t.get_time_remaining_ns();
        if (timeout.tv_nsec == 0) {
            break;
        }
        int poll_result = ::ppoll(&tmp, 1, &timeout, nullptr /*sigmask*/);
        if (poll_result > 0) {
            struct canfd_frame frame;
            struct sockaddr_can addr;
            socklen_t len = sizeof(addr);
            int nbytes = recvfrom(fd, &frame, sizeof(struct can_frame),
                                  0, (struct sockaddr*)&addr, &len);
            struct ifreq ifr = {};
            ifr.ifr_ifindex = addr.can_ifindex;
            ioctl(fd, SIOCGIFNAME, &ifr);
            if (nbytes >= 0) {
                int devnum = frame.can_id & 0x7F;
                devices.push_back(std::string(ifr.ifr_name) + ":" + std::to_string(devnum));
            } else {
                throw RuntimeException("Error reading " + interface + "(" + std::string(ifr.ifr_name) +
                                       ")"
                                       ": " +
                                       std::to_string(errno) + ": " + strerror(errno));
            }
        } else if (poll_result < 0) {
            throw RuntimeException("Error polling " + interface + ": " + std::to_string(errno) + ": " + strerror(errno));
        }
    } while (t.get_time_remaining_ns() > 0);

    std::sort(devices.begin(), devices.end());
    return devices;
}

}; // namespace obot
