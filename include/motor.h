#ifndef MOTOR_H
#define MOTOR_H

#include <fcntl.h>
#include <unistd.h>
#include <iostream>
#include <memory>

#include <libgen.h>
#include <libudev.h>

// user space driver
#include <linux/usb/ch9.h> // todo why not usb.h
#include <linux/usbdevice_fs.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <errno.h>
#include "exception.h"
#include <cstring>
#include "motor_messages.h"
#include <time.h>
#include "motor_util_fun.h"
#include <atomic>
#include <vector>
#include <map>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>

namespace obot {

// A lock that programs share by its name: a System V semaphore, which the kernel gives
// to those that wait in the order they came and takes back from a program that ends.
// Also between the threads of one program.
class NamedLock {
 public:
    explicit NamedLock(const std::string& name);
    NamedLock(const NamedLock&) = delete;
    NamedLock& operator=(const NamedLock&) = delete;
    // Waits its turn. False without the lock: another program has kept it for longer
    // than wait (it is stopped), which is said once. From then on lock() does not wait,
    // until it finds the lock free again.
    bool lock(std::chrono::milliseconds wait = std::chrono::seconds(1));
    void unlock();
    // To keep, for a program's own use of something: taken if it is free, never waited for.
    bool try_lock();
    // Whether another program has it, and which.
    bool locked_by_other(pid_t* pid = nullptr) const;
    const std::string& name() const { return name_; }
    // of its semaphore, as ipcs -s shows it
    static key_t key(const std::string& name);

    // locked for as long as this lives; nothing with no lock
    class Guard {
     public:
        explicit Guard(NamedLock* lock) :
            lock_(lock != nullptr && lock->lock() ? lock : nullptr) {}
        ~Guard() {
            if (lock_ != nullptr) {
                lock_->unlock();
            }
        }
        Guard(const Guard&) = delete;
        Guard& operator=(const Guard&) = delete;
        bool locked() const { return lock_ != nullptr; }

     private:
        NamedLock* lock_;
    };

 private:
    bool take(const struct timespec* limit);
    std::string name_;
    // atomic: one NamedLock is also the lock between the threads of a program
    mutable std::atomic<int> id_{-1};
    std::atomic<bool> waits_{true};
};

// The text api of a motor. A transport gives the packet and lock functions below, and
// exchange() and read_response() are the same for all of them.
class TextFile {
 public:
    virtual ~TextFile();
    virtual void flush() {}
    virtual ssize_t read(char* /* data */, unsigned int /* length */) { return 0; }
    virtual ssize_t write(const char* /* data */, unsigned int /* length */) { return 0; }
    virtual ssize_t writeread(const char* /* *data_out */, unsigned int /* length_out */, char* /* data_in */, unsigned int /* length_in */) { return 0; }
    std::string writeread(const std::string str) {
        char str_in[MAX_API_LONG_DATA_SIZE + 1]; // 3x for some long packets
        ssize_t s = writeread(str.c_str(), str.size(), str_in, MAX_API_LONG_DATA_SIZE);
        if (s < 0) {
            throw RuntimeException("text writeread failure " + std::to_string(errno) + ": " + strerror(errno));
        }
        str_in[s] = 0;
        std::string s_out(str_in, s);
        return s_out;
    }

 protected:
    virtual ssize_t write_packet(const char* /* data */, unsigned int /* length */) { return 0; }
    // The count, or 0 or negative without a packet. continued: a later packet of a long answer.
    virtual ssize_t read_packet(char* /* data */, unsigned int /* length */, unsigned int /* more_timeout_ms */, bool /* continued */) { return 0; }
    // An exchange takes exchange_lock_, if the transport has set one, and then flush()es
    // what other programs left. (Transports that are not there yet have their own.)
    virtual void lock_exchange();
    virtual void unlock_exchange();
    NamedLock* exchange_lock_ = nullptr;

    // The motor's answer, its control packets followed (APIControlPacket). -EINVAL if it
    // does not fit in length or a packet is missing.
    ssize_t read_response(char* data, unsigned int length, unsigned int more_timeout_ms = 0);
    // A request and its answer, under the lock. A request of more than
    // max_packet_size() goes in packets, see long_exchange().
    ssize_t exchange(const char* data_out, unsigned int length_out, char* data_in, unsigned int length_in);
    // what write_packet() sends and the firmware takes as one packet
    virtual unsigned int max_packet_size() const { return MAX_CAN_DATA_SIZE; }
    // false: read_response() is one read_packet()
    bool control_packets_ = true;
    // lockf of a device file that is its own lock (usb). They throw.
    static void lock_fd(int fd);
    static void unlock_fd(int fd);

 private:
    ssize_t long_exchange(const char* data_out, unsigned int length_out, char* data_in, unsigned int length_in);
    bool exchange_locked_ = false;
};

class SimulatedTextFile : public TextFile {
 public:
    virtual ssize_t writeread(const char* data_out, unsigned int length_out, char* data_in, unsigned int length_in) override {
        std::string key = data_out;
        std::string value = dict_[key];
        ssize_t len = std::min(length_in, static_cast<unsigned int>(value.size()));
        std::memcpy(data_in, value.c_str(), len);
        return len;
    }

 private:
    std::map<std::string, std::string> dict_ = {{"cpu_frequency", "1000000000"}, {"error_mask", "0"}, {"log", "log end"}, {"fast log", "ok\ntimestamp,"}, {"messages_version", MOTOR_MESSAGES_VERSION}};
    friend class SimulatedMotor;
};

class SysfsFile : public TextFile {
 public:
    SysfsFile(std::string path) {
        // the kernel driver handles them
        control_packets_ = false;
        path_ = path;
        fd_ = ::open(path_.c_str(), O_RDWR);
        if (fd_ < 0) {
            throw RuntimeException("Sysfs open error " + std::to_string(errno) + ": " + strerror(errno) + ", " + path_.c_str());
        }
    }
    virtual ~SysfsFile() override;
    virtual void flush() override {
        char c[64];
        while (read(c, 64));
        reopen_if_at_end();
    }
    // locked/blocked to one caller so that a read is a response to write
    virtual ssize_t writeread(const char* data_out, unsigned int length_out, char* data_in, unsigned int length_in) override {
        return exchange(data_out, length_out, data_in, length_in);
    }

 protected:
    virtual ssize_t write_packet(const char* data, unsigned int length) override { return write(data, length); }
    virtual ssize_t read_packet(char* data, unsigned int length, unsigned int /* more_timeout_ms */, bool /* continued */) override { return read(data, length); }
    virtual void lock_exchange() override { lock_fd(fd_); }
    virtual void unlock_exchange() override {
        unlock_fd(fd_);
        reopen_if_at_end();
    }

 private:
    virtual ssize_t read(char* data, unsigned int length) override {
        // sysfs file needs to closed and opened or lseek to beginning.
        ::lseek(fd_, 0, SEEK_SET);
        auto retval = ::read(fd_, data, length);

        if (retval < 0) {
            throw RuntimeException("Sysfs read error " + std::to_string(errno) + ": " + strerror(errno));
        }
        if (retval == 0) {
            at_end_ = true;
        }
        return retval;
    }
    // Only does something in a build with SYSFS_REOPEN_AFTER_EMPTY_READ (a cmake option,
    // for Linux before 4.10 such as the Jetson Nano's 4.9), see motor.cpp.
    void reopen_if_at_end();
    bool at_end_ = false;
    virtual ssize_t write(const char* data, unsigned int length) override {
        auto retval = ::write(fd_, data, length);
        if (retval < 0) {
            throw RuntimeException("Sysfs write error " + std::to_string(errno) + ": " + strerror(errno));
        }
        return retval;
    }
    std::string path_;
    int fd_;
};

class USBFile : public TextFile {
 public:
    // file fd should be opened already - it can only have one open reference
    USBFile(int fd, uint8_t ep_num = 1) {
        ep_num_ = ep_num;
        fd_ = fd;
    }
    virtual ~USBFile() override;
    // locked/blocked to one caller so that a read is a response to write
    virtual ssize_t writeread(const char* data_out, unsigned int length_out, char* data_in, unsigned int length_in) override {
        return exchange(data_out, length_out, data_in, length_in);
    }
    uint32_t timeout_ms_ = 100;

 protected:
    virtual ssize_t write_packet(const char* data, unsigned int length) override { return write(data, length); }
    // 0 if nothing came in the time
    virtual ssize_t read_packet(char* data, unsigned int length, unsigned int more_timeout_ms, bool /* continued */) override {
        struct usbdevfs_bulktransfer transfer = {
            .ep = ep_num_ | USB_DIR_IN,
            .len = length,
            .timeout = timeout_ms_ + more_timeout_ms,
            .data = data};

        int retval = ::ioctl(fd_, USBDEVFS_BULK, &transfer);
        if (retval < 0) {
            if (errno == ETIMEDOUT) {
                return 0;
            } else {
                throw RuntimeException("USB read error " + std::to_string(errno) + ": " + strerror(errno));
            }
        }
        // retval is count received
        return retval;
    }
    virtual void lock_exchange() override { lock_fd(fd_); }
    virtual void unlock_exchange() override { unlock_fd(fd_); }

 private:
    ssize_t read(char* data, unsigned int length) override { return read_response(data, length); }
    virtual ssize_t write(const char* data, unsigned int length) override {
        char buf[64];
        length = std::min(length, static_cast<unsigned int>(sizeof(buf)));
        std::memcpy(buf, data, length);
        struct usbdevfs_bulktransfer transfer = {
            .ep = ep_num_ | USB_DIR_OUT,
            .len = length,
            .timeout = timeout_ms_,
            .data = buf};

        int retval = ::ioctl(fd_, USBDEVFS_BULK, &transfer);
        if (retval < 0) {
            throw RuntimeException("USB write error " + std::to_string(errno) + ": " + strerror(errno));
        }
        return retval;
    }
    unsigned int ep_num_;
    int fd_;
};

class TextAPIItem {
 public:
    TextAPIItem(TextFile* motor_txt, std::string name) :
        motor_txt_(motor_txt),
        name_(name) {}

    std::string set(std::string s) {
        std::string s2 = name_ + "=" + s;
        // the answer has the value in it, so it is as long as the request
        char c[MAX_API_LONG_DATA_SIZE + 1];
        auto nbytes = motor_txt_->writeread(s2.c_str(), s2.size(), c, MAX_API_LONG_DATA_SIZE);
        if (nbytes < 0) {
            if (!no_throw_) {
                throw RuntimeException("text api set error " + std::to_string(errno) + ": " + strerror(errno));
            } else {
                return "";
            }
        }
        c[nbytes] = 0;
        return c;
    }
    std::string get() const {
        char c[MAX_API_LONG_DATA_SIZE + 1] = {};
        auto nbytes = motor_txt_->writeread(name_.c_str(), name_.size(), c, MAX_API_LONG_DATA_SIZE);
        if (nbytes < 0) {
            if (!no_throw_) {
                throw RuntimeException("text api get error " + std::to_string(errno) + ": " + strerror(errno));
            } else {
                return "";
            }
        }
        c[nbytes] = 0;

        return c;
    }
    void operator=(const std::string s) {
        set(s);
    }
    bool no_throw_ = true;

 private:
    TextFile* motor_txt_;
    std::string name_;
};

inline std::ostream& operator<<(std::ostream& os, TextAPIItem const& item) {
    os << item.get();
    return os;
}
inline double& operator<<(double& d, TextAPIItem const& item) {
    d = std::stod(item.get());
    return d;
}

static int get_lock_pid(int fd, pid_t* pid) {
    struct flock lock;
    lock.l_type = F_WRLCK;
    lock.l_start = 0;
    lock.l_whence = 0;
    lock.l_len = 0;
    int err = ::fcntl(fd, F_GETLK, &lock);
    if (err == 0) {
        if (lock.l_type == F_UNLCK) {
            // no other program has it
            return -1;
        }
        *pid = lock.l_pid;
    }
    return err;
}

// /tmp/obot.<name>.lock, which programs lock (lockf) to take turns at a device.
class LockFile {
 public:
    explicit LockFile(const std::string& name);
    ~LockFile();
    LockFile(const LockFile&) = delete;
    LockFile& operator=(const LockFile&) = delete;
    int lock();
    int unlock();
    const std::string& path() const { return path_; }
    // for every user; -1 with errno
    static int open_file(const std::string& path);

 private:
    std::string path_;
    int fd_ = -1;
};

class Motor : public MotorDescription {
 public:
    enum MessagesCheck { NONE,
                         MAJOR,
                         MINOR };
    Motor() {}
    Motor(std::string dev_path);
    virtual ~Motor();
    virtual ssize_t read() { return ::read(fd_, &status_, sizeof(status_)); }
    virtual ssize_t write() {
        if (!no_write_) {
            return ::write(fd_, &command_, sizeof(command_));
        } else {
            std::cerr << "motor " + name() + " locked";
            pid_t pid;
            int err = get_lock_pid(fd_, &pid);
            if (err == 0) {
                std::cerr << " by process: " << pid;
            }
            std::cerr << ", not writeable" << std::endl;
            ;
            return -1;
        }
    }
    // 0 if this program now has the motor to itself for commands: write() of another
    // program does nothing and says so. Reads and the text api are not kept from it.
    virtual int lock() {
        ::lseek(fd_, 0, SEEK_SET);
        int err = lockf(fd_, F_TLOCK, 0);
        if (err) {
            std::cerr << "error locking " + name();
            pid_t pid;
            int err2 = get_lock_pid(fd_, &pid);
            if (err2 == 0) {
                std::cerr << ", already locked by process: " << pid;
            }
            std::cerr << std::endl;
        }
        return err;
    }
    virtual int set_nonblock() {
        nonblock_ = true;
        return fcntl(fd_, F_SETFL, fd_flags_ | O_NONBLOCK);
    }
    virtual int clear_nonblock() {
        nonblock_ = false;
        return fcntl(fd_, F_SETFL, fd_flags_ & ~O_NONBLOCK);
    }
    virtual void set_cmd_status_req() { cmd_status_req_ = true; }
    // false for a motor that was opened without asking it who it is (its name, versions,
    // serial number, ...): those are empty, and its messages version cannot be checked.
    bool identified() const { return identified_; }
    bool is_nonblocking() const { return nonblock_; }
    virtual ssize_t aread() {
        int fcntl_error = fcntl(fd_, F_SETFL, fd_flags_ | O_NONBLOCK);
        ssize_t read_error = read();
        int fcntl_error2 = fcntl(fd_, F_SETFL, fd_flags_);
        if (fcntl_error < 0 || fcntl_error2 < 0) {
            std::cout << "Aread fcntl error" << std::endl;
        }
        if (read_error != -1) {
            std::cout << "Nonzero aread" << std::endl;
        } else {
            if (errno != EAGAIN) {
                std::cout << "Aread error " << errno << std::endl;
            }
        }
        return read_error;
    }
    virtual bool check_messages_version(MessagesCheck check = MAJOR) {
        if (check == MAJOR) {
            std::string realtime_messages_version = MOTOR_MESSAGES_VERSION;
            return realtime_messages_version.substr(0, realtime_messages_version.find('.')) == messages_version_.substr(0, messages_version_.find('.'));
        } else if (check == MINOR) {
            return MOTOR_MESSAGES_VERSION == messages_version_;
        } else {
            return true;
        }
    }
    virtual void set_timeout_ms(int timeout_ms);
    virtual int get_timeout_ms() const;
    // note will probably not be the final interface
    TextAPIItem operator[](const std::string s) {
        TextAPIItem t(motor_txt_.get(), s);
        return t;
    }
    int fd() const { return fd_; }
    const Status* status() const { return &status_; }
    Command* command() { return &command_; }
    TextFile* motor_text() { return motor_txt_.get(); }
    std::string get_fast_log();
    std::string get_fast_log2();
    std::string get_log();
    virtual std::vector<std::string> get_api_options();
    uint32_t get_cpu_frequency() { return std::stoi((*this)["cpu_frequency"].get()); }

 protected:
    // The description, from the text api. all: also name, version and serial number.
    // messages_version_needed: false, and nothing more is asked, if that is empty.
    bool read_description(bool all = true, bool messages_version_needed = false);
    int open() {
        fd_ = ::open(dev_path_.c_str(), O_RDWR);
        if (lockf(fd_, F_TEST, 0)) {
            no_write_ = true;
        }
        fd_flags_ = fcntl(fd_, F_GETFL);
        return fd_;
    }
    // Close only a descriptor this Motor actually opened.
    //
    // fd_ defaults to -1 rather than 0 because a Motor whose transport does not use the
    // base descriptor never assigns it. MotorEthL2 is exactly that: its open() is empty and
    // its two L2Files carry their own descriptors, so with a 0 default every eth-L2 Motor
    // closed file descriptor 0 on destruction. MotorManager::get_motors_by_eth_l2 builds one
    // per candidate address, including addresses that do not answer, so a discovery sweep
    // closed fd 0 once per candidate. Where fd 0 was open, that destroyed it and the number
    // was then recycled onto whatever opened next.
    //
    // Clearing the field before closing also makes a second close a no-op rather than a
    // close of a number that may since have been reused.
    int close() {
        int fd = fd_;
        fd_ = -1;
        if (fd < 0) {
            return 0;
        }
        return ::close(fd);
    }
    int fd_ = -1;
    int fd_flags_;
    bool nonblock_ = false;
    bool no_write_ = false;
    bool cmd_status_req_ = false;
    bool identified_ = true;
    Status status_ = {};
    Command command_ = {};
    std::string attr_path_;
    std::unique_ptr<TextFile> motor_txt_;
};

class SimulatedMotor : public Motor {
 public:
    SimulatedMotor(std::string name) {
        name_ = name;
        fd_ = ::open("/dev/zero", O_RDONLY); // so that poll can see something
        motor_txt_ = std::move(std::unique_ptr<SimulatedTextFile>(new SimulatedTextFile()));
        clock_gettime(CLOCK_MONOTONIC, &last_time_);
        board_name_ = "simulated";
        config_ = "simulated";
        messages_version_ = operator[]("messages_version").get();
    }
    virtual ~SimulatedMotor() override;
    virtual ssize_t read() override {
        timespec time;
        clock_gettime(CLOCK_MONOTONIC, &time);
        double dt = clock_diff(time, last_time_);
        status_.mcu_timestamp += dt * 1e9;
        last_time_ = time;
        t_seconds_ += dt;
        switch (active_command_.mode_desired) {
            case VELOCITY:
                status_.motor_position += velocity_ * dt;
                status_.joint_position = status_.motor_position / gear_ratio_;
                status_.motor_velocity = velocity_;
                status_.joint_velocity = velocity_ / gear_ratio_;
                break;
            case CURRENT_TUNING:
                status_.iq = active_command_.current_tuning.bias +
                             active_command_.current_tuning.amplitude * std::sin(active_command_.current_tuning.frequency * 2 * M_PI * t_seconds_);
            case CURRENT:
                status_.torque = kt_ * gear_ratio_ * status_.iq;
                // intentional pass through
            case TORQUE:
                velocity_ += status_.torque / inertia_;
                status_.motor_position += velocity_ * dt;
                status_.joint_position = status_.motor_position / gear_ratio_;
                status_.motor_velocity = velocity_;
                status_.joint_velocity = velocity_ / gear_ratio_;
                break;
        }
        return sizeof(status_);
    }
    virtual ssize_t write() override {
        status_.host_timestamp_received = command_.host_timestamp;
        if (command_.mode_desired == POSITION || command_.mode_desired == CURRENT ||
            command_.mode_desired == TORQUE) {
            status_.iq = command_.current_desired;
        } else {
            status_.iq = 0;
        }
        switch (command_.mode_desired) {
            case POSITION:
                velocity_ = 0;
                status_.motor_position = command_.position_desired;
                status_.joint_position = command_.position_desired / gear_ratio_;
                break;
            case VELOCITY:
                velocity_ = command_.velocity_desired;
                //clock_gettime(CLOCK_MONOTONIC, &last_time_);
                break;
            case TORQUE:
                status_.torque = command_.torque_desired;
                break;
            case CURRENT_TUNING:
                break;
            default:
                break;
        }
        active_command_ = command_;
        return sizeof(command_);
    }
    void set_gear_ratio(double gear_ratio) { gear_ratio_ = gear_ratio; }
    virtual std::vector<std::string> get_api_options() override;
    virtual void set_timeout_ms(int) override {}
    virtual int get_timeout_ms() const override { return 0; }

 private:
    // a - b in seconds
    double clock_diff(timespec& a, timespec& b) {
        return a.tv_sec - b.tv_sec + a.tv_nsec * 1e-9 - b.tv_nsec * 1e-9;
    }
    double gear_ratio_ = 1;
    double kt_ = 1;
    double inertia_ = 1;
    double velocity_ = 0;
    double t_seconds_ = 0;
    Command active_command_;
    timespec last_time_;
};

class UserSpaceMotor : public Motor {
 public:
    UserSpaceMotor(std::string dev_path, uint8_t ep_num = 2) {
        ep_num_ = ep_num;
        aread_transfer_.endpoint |= ep_num;
        dev_path_ = dev_path;
        struct udev* udev = udev_new();
        struct stat st;
        if (stat(dev_path.c_str(), &st) < 0) {
            throw RuntimeException("Motor stat error " + std::to_string(errno) + ": " + strerror(errno));
        }
        struct udev_device* dev = udev_device_new_from_devnum(udev, 'c', st.st_rdev);
        const char* sysname = udev_device_get_sysname(dev);

        std::string interface_name = sysname;
        interface_name += ":1.0/interface";
        const char* name = udev_device_get_sysattr_value(dev, interface_name.c_str());
        if (name != nullptr) {
            name_ = name;
        } else {
            name_ = "";
        }

        // dev = udev_device_get_parent_with_subsystem_devtype(
        //        dev,
        //        "usb",
        //        "usb_device");
        serial_number_ = udev_device_get_sysattr_value(dev, "serial");
        base_path_ = basename(const_cast<char*>(udev_device_get_syspath(dev)));
        const char* version = udev_device_get_sysattr_value(dev, "configuration");
        if (version != nullptr) {
            version_ = version;
        } else {
            version_ = "";
        }
        devnum_ = std::stoi(udev_device_get_sysattr_value(dev, "devnum"));

        udev_device_unref(dev);
        udev_unref(udev);
        open();
        motor_txt_ = std::move(std::unique_ptr<USBFile>(new USBFile(fd_, 1)));

        read_description(false);
    }
    virtual ~UserSpaceMotor() override;
    virtual int lock() override {
        std::cerr << "Locking not supported on user space motor" << std::endl;
        errno = 1;
        return -1;
    }
    virtual ssize_t read() override {
        int retval = -1;
        if (!aread_in_progress_) {
            struct usbdevfs_bulktransfer transfer = {
                .ep = static_cast<uint8_t>(ep_num_ | USB_DIR_IN),
                .len = sizeof(status_),
                .timeout = timeout_ms_,
                .data = &status_};

            retval = ::ioctl(fd_, USBDEVFS_BULK, &transfer);
        } else {
            usbdevfs_urb* transfer = nullptr;
            Timer t(10000000);
            do {
                retval = ::ioctl(fd_, USBDEVFS_REAPURBNDELAY, &transfer);
                if (retval == 0 && transfer->endpoint == static_cast<uint8_t>(ep_num_ | USB_DIR_IN)) {
                    break;
                }
            } while (t.get_time_remaining_ns() && (errno == EAGAIN || retval == 0));
            aread_in_progress_ = false;
        }
        if (retval < 0) {
            throw RuntimeException("Motor read error " + std::to_string(errno) + ": " + strerror(errno));
        }
        return retval;
    }
    virtual ssize_t write() override {
        struct usbdevfs_urb transfer = {
            .type = USBDEVFS_URB_TYPE_BULK,
            .endpoint = static_cast<uint8_t>(ep_num_ | USB_DIR_OUT),
            .status = 0,
            .flags = 0,
            .buffer = &command_,
            .buffer_length = sizeof(command_),
        };

        int retval = ::ioctl(fd_, USBDEVFS_SUBMITURB, &transfer);
        if (retval < 0) {
            throw RuntimeException("Motor write error " + std::to_string(errno) + ": " + strerror(errno));
        }
        return retval;
    }
    virtual ssize_t aread() override {
        int retval = ::ioctl(fd_, USBDEVFS_SUBMITURB, &aread_transfer_);
        if (retval < 0) {
            throw RuntimeException("Motor aread error " + std::to_string(errno) + ": " + strerror(errno));
        }
        aread_in_progress_ = true;
        return retval;
    }
    virtual void set_timeout_ms(int timeout_ms) override {
        timeout_ms_ = timeout_ms;
        static_cast<USBFile*>(motor_txt_.get())->timeout_ms_ = timeout_ms;
    }
    virtual int get_timeout_ms() const override { return timeout_ms_; }

 private:
    int open() {
        int retval = Motor::open();
        struct usbdevfs_disconnect_claim claim = {0, USBDEVFS_DISCONNECT_CLAIM_IF_DRIVER, "usb_rt"};
        int ioval = ::ioctl(fd_, USBDEVFS_DISCONNECT_CLAIM, &claim); // will take control from driver if one is installed
        if (ioval < 0) {
            throw RuntimeException("Motor open error " + std::to_string(errno) + ": " + strerror(errno));
        }
        return retval;
    }
    int close() {
        int interface_num = 0;
        int ioval = ::ioctl(fd_, USBDEVFS_RELEASEINTERFACE, &interface_num);
        if (ioval < 0) {
            throw RuntimeException("Motor release interface error " + std::to_string(errno) + ": " + strerror(errno));
        }
        struct usbdevfs_ioctl connect = {.ifno = 0, .ioctl_code = USBDEVFS_CONNECT};
        ioval = ::ioctl(fd_, USBDEVFS_IOCTL, &connect); // allow kernel driver to reconnect
        if (ioval < 0) {
            throw RuntimeException("Motor close error " + std::to_string(errno) + ": " + strerror(errno));
        }
        // fd_ closed by base
        return 0;
    }
    uint32_t timeout_ms_ = 100;
    uint8_t ep_num_;
    bool aread_in_progress_ = false;
    usbdevfs_urb aread_transfer_{
        .type = USBDEVFS_URB_TYPE_BULK,
        .endpoint = USB_DIR_IN,
        .status = 0,
        .flags = 0,
        .buffer = &status_,
        .buffer_length = sizeof(status_),
    };
};

std::string& mode_color(ModeDesired mode);

}  // namespace obot

#endif
