#include "motor.h"
#include <sys/ipc.h>
#include <sys/sem.h>

namespace obot {

static std::string udev_device_check_and_get_sysattr_value(struct udev_device* dev, const char* name) {
    const char* value = udev_device_get_sysattr_value(dev, name);
    if (value != nullptr) {
        return value;
    }
    return "";
}

Motor::Motor(std::string dev_path) {
    dev_path_ = dev_path;
    set_exclusive_lock(dev_path_);
    struct udev* udev = udev_new();
    struct udev_device* dev = udev_device_new_from_subsystem_sysname(udev, "usbmisc", basename(const_cast<char*>(dev_path.c_str())));
    if (!dev) {
        throw RuntimeException("No device: " + dev_path);
    }
    name_ = udev_device_check_and_get_sysattr_value(dev, "device/interface");

    std::string text_api_path = udev_device_get_syspath(dev);
    attr_path_ = text_api_path + "/device";
    motor_txt_ = std::move(std::unique_ptr<SysfsFile>(new SysfsFile(text_api_path + "/device/text_api")));

    struct udev_device* dev_parent = udev_device_get_parent_with_subsystem_devtype(
        dev,
        "usb",
        "usb_device");
    serial_number_ = udev_device_check_and_get_sysattr_value(dev_parent, "serial");
    base_path_ = basename(const_cast<char*>(udev_device_get_syspath(dev_parent)));
    version_ = udev_device_check_and_get_sysattr_value(dev_parent, "configuration");
    devnum_ = std::stoi(udev_device_check_and_get_sysattr_value(dev_parent, "devnum"));

    udev_device_unref(dev);
    udev_unref(udev);
    open();

    read_description(false);
}

Motor::~Motor() { close(); }

void Motor::set_exclusive_lock(const std::string& device) {
    exclusive_lock_ = std::make_unique<NamedLock>(device + ".exclusive");
}

int Motor::lock() {
    if (!exclusive_lock_ || exclusive_lock_->try_lock()) {
        return 0;
    }
    pid_t pid = 0;
    if (!exclusive_lock_->locked_by_other(&pid)) {
        // this program has it already
        return 0;
    }
    std::cerr << "error locking " << name() << ", already locked by process: " << pid << std::endl;
    errno = EBUSY;
    return -1;
}

bool Motor::write_allowed() {
    pid_t pid = 0;
    const bool refused = exclusive_lock_ && exclusive_lock_->locked_by_other(&pid);
    if (refused && !write_refused_) {
        std::cerr << "motor " << name() << " locked by process: " << pid << ", not writeable" << std::endl;
    }
    write_refused_ = refused;
    if (refused) {
        errno = EBUSY;
    }
    return !refused;
}

bool Motor::read_description(bool all, bool messages_version_needed) {
    messages_version_ = operator[]("messages_version").get();
    if (messages_version_needed && messages_version_ == "") {
        return false;
    }
    if (all) {
        name_ = operator[]("name").get();
        version_ = operator[]("version").get();
    }
    board_name_ = operator[]("board_name").get();
    board_rev_ = operator[]("board_rev").get();
    board_num_ = operator[]("board_num").get();
    config_ = operator[]("config").get();
    if (all) {
        serial_number_ = operator[]("serial").get();
    }
    return true;
}

int LockFile::open_file(const std::string& path) {
    // Without O_CREAT first: in /tmp the kernel refuses that for the file of another
    // user (fs.protected_regular), also when the file lets everyone in.
    int fd = ::open(path.c_str(), O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        fd = ::open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0666);
        if (fd >= 0) {
            // for every user, whatever the umask of the one that made it
            (void)!::fchmod(fd, 0666);
        } else {
            // another user's program made it in between
            fd = ::open(path.c_str(), O_RDWR | O_CLOEXEC);
        }
    }
    return fd;
}

LockFile::LockFile(const std::string& name) :
    path_("/tmp/obot." + name + ".lock") {
    fd_ = open_file(path_);
    if (fd_ < 0) {
        throw RuntimeException("Error opening lock file " + path_ + ": " + std::to_string(errno) + ": " + strerror(errno));
    }
}

LockFile::~LockFile() {
    if (fd_ >= 0) {
        ::close(fd_);
    }
}

static void lock_error(const std::string& what, const std::string& path, int fd, const std::string& locked) {
    std::cerr << "error " << what << " " << path;
    pid_t pid;
    if (get_lock_pid(fd, &pid) == 0) {
        std::cerr << ", " << locked << " by process: " << pid;
    }
    std::cerr << std::endl;
}

int LockFile::lock() {
    int err = lockf(fd_, F_LOCK, 1);
    if (err) {
        lock_error("locking", path_, fd_, "already locked");
    }
    return err;
}

int LockFile::unlock() {
    int err = lockf(fd_, F_ULOCK, 0);
    if (err) {
        lock_error("unlocking", path_, fd_, "locked");
    }
    return err;
}

std::string Motor::get_fast_log() {
    std::string s_read, s_out;
    s_out +=
        "timestamp, electrical_position, command_iq, command_id, measured_iq, measured_id, command_vq, command_vd,"
        " vbus, ibus\n";
    s_read = motor_txt_->writeread("fast_log");
    for (int i = 0; i < FAST_LOG_LENGTH; i++) {
        if (s_read.length() >= (i + 1) * sizeof(FastLog)) {
            FastLog log = *(FastLog*)(s_read.c_str() + i * sizeof(FastLog));
            s_out +=
                std::to_string(log.timestamp) + ", " +
                std::to_string(log.electrical_position) + ", " +
                std::to_string(log.command_iq) + ", " +
                std::to_string(log.command_id) + ", " +
                std::to_string(log.measured_iq) + ", " +
                std::to_string(log.measured_id) + ", " +
                std::to_string(log.command_vq) + ", " +
                std::to_string(log.command_vd) + ", " +
                std::to_string(log.vbus) + ", " +
                std::to_string(log.ibus) + "\n";
        }
    }
    return s_out;
}

std::string Motor::get_fast_log2() {
    std::string s_read, s_out;
    s_out +=
        "timestamp, electrical_position, measured_ia, measured_ib, measured_ic, command_va, command_vb, command_vc,"
        " motor_encoder_flags, mode\n";
    s_read = motor_txt_->writeread("fast_log2");
    for (int i = 0; i < FAST_LOG_LENGTH; i++) {
        if (s_read.length() >= (i + 1) * sizeof(FastLog2)) {
            FastLog2 log = *(FastLog2*)(s_read.c_str() + i * sizeof(FastLog2));
            s_out +=
                std::to_string(log.timestamp) + ", " +
                std::to_string(log.electrical_position) + ", " +
                std::to_string(log.measured_ia) + ", " +
                std::to_string(log.measured_ib) + ", " +
                std::to_string(log.measured_ic) + ", " +
                std::to_string(log.command_va) + ", " +
                std::to_string(log.command_vb) + ", " +
                std::to_string(log.command_vc) + ", " +
                std::to_string(log.motor_encoder_flags) + ", " +
                std::to_string(log.mode) + "\n";
        }
    }
    return s_out;
}

std::string Motor::get_log() {
    std::string s_read{}, s_out{};
    motor_txt_->writeread("log_reset");

    while (true) {
        s_read = motor_txt_->writeread("log");
        if (s_read.length() > 0 && s_read != "log end") {
            s_out += s_read + "\n";
        } else {
            break;
        }
    }
    return s_out;
}


std::vector<std::string> Motor::get_api_options() {
    std::vector<std::string> v;
    uint16_t length = std::stoi((*this)["api_length"].get());
    for (uint16_t i = 0; i < length; i++) {
        v.push_back((*this)["api_name=" + std::to_string(i)].get());
    }
    return v;
}

std::vector<std::string> SimulatedMotor::get_api_options() {
    std::vector<std::string> v;
    std::map<std::string, std::string>& dict = static_cast<SimulatedTextFile*>(motor_txt_.get())->dict_;
    for (std::map<std::string, std::string>::iterator it = dict.begin(); it != dict.end(); ++it) {
        v.push_back(it->first);
    }
    return v;
}

void Motor::set_timeout_ms(int timeout_ms) {
    std::string timeout_path = attr_path_ + "/timeout_ms";
    int fd = ::open(timeout_path.c_str(), O_RDWR);
    if (fd < 0) {
        throw RuntimeException("timeout_ms open error " + std::to_string(errno) + ": " + strerror(errno) + ", " + timeout_path);
    }
    std::string s = std::to_string(timeout_ms);
    int retval = ::write(fd, s.c_str(), s.size());
    if (retval < 0) {
        throw RuntimeException("set timeout error " + std::to_string(errno) + ": " + strerror(errno));
    }
    ::close(fd);
}

int Motor::get_timeout_ms() const {
    std::string timeout_path = attr_path_ + "/timeout_ms";
    int fd = ::open(timeout_path.c_str(), O_RDWR);
    if (fd < 0) {
        throw RuntimeException("timeout_ms open error " + std::to_string(errno) + ": " + strerror(errno) + ", " + timeout_path);
    }
    char c[64];
    int retval = ::read(fd, c, 64);
    if (retval < 0) {
        throw RuntimeException("get timeout error " + std::to_string(errno) + ": " + strerror(errno));
    }
    ::close(fd);
    return std::atoi(c);
}

TextFile::~TextFile() {}

// 'o' and a hash of the name
key_t NamedLock::key(const std::string& name) {
    uint32_t hash = 2166136261u;
    for (unsigned char c : name) {
        hash = (hash ^ c) * 16777619u;
    }
    return 0x6f000000 | ((hash ^ (hash >> 24)) & 0xffffff);
}

NamedLock::NamedLock(const std::string& name) :
    name_(name) {
    id_ = ::semget(key(name), 1, IPC_CREAT | 0666);
    if (id_ < 0) {
        std::cerr << "no lock " << name_ << ": " << strerror(errno) << std::endl;
    }
}

// Free is 0, which is waited for and taken in one operation: a semaphore is free when it
// is made. SEM_UNDO is what the kernel takes back. limit: nullptr to not wait at all.
bool NamedLock::take(const struct timespec* limit) {
    const short no_wait = limit == nullptr ? IPC_NOWAIT : 0;
    struct sembuf take[2] = {{0, 0, no_wait}, {0, 1, static_cast<short>(SEM_UNDO | no_wait)}};
    int id = id_;
    if (id >= 0 && ::semtimedop(id, take, 2, limit) == 0) {
        return true;
    }
    if (id >= 0 && (errno == EINVAL || errno == EIDRM)) {
        // The semaphore is gone: systemd removes those of a user whose last session
        // ends (RemoveIPC in logind.conf), also when a program of that user still runs.
        id = ::semget(key(name_), 1, IPC_CREAT | 0666);
        id_ = id;
        return id >= 0 && ::semtimedop(id, take, 2, limit) == 0;
    }
    return false;
}

bool NamedLock::lock(std::chrono::milliseconds wait) {
    if (!waits_) {
        // gave up on it: only if it is free now
        const bool taken = take(nullptr);
        waits_ = taken;
        return taken;
    }
    const auto wait_end = std::chrono::steady_clock::now() + wait;
    int error;
    do {
        const auto left = std::chrono::duration_cast<std::chrono::nanoseconds>(wait_end - std::chrono::steady_clock::now()).count();
        const struct timespec limit = {static_cast<time_t>(left / 1000000000), static_cast<long>(left % 1000000000)};
        if (left > 0 && take(&limit)) {
            return true;
        }
        error = left > 0 ? errno : EAGAIN;
    } while (error == EINTR);
    if (id_ >= 0) {
        std::cerr << "lock " << name_ << ": " << (error == EAGAIN ? "another program has kept it for " + std::to_string(wait.count()) + " ms" : std::string(strerror(error)))
                  << ", going on without it" << std::endl;
        waits_ = false;
    }
    return false;
}

void NamedLock::unlock() {
    // errno is that of what this was the lock of
    const int locked_errno = errno;
    struct sembuf give = {0, -1, SEM_UNDO};
    ::semop(id_, &give, 1);
    errno = locked_errno;
}

bool NamedLock::try_lock() {
    return take(nullptr);
}

bool NamedLock::locked_by_other(pid_t* pid) const {
    int id = id_;
    int value = id < 0 ? -1 : ::semctl(id, 0, GETVAL);
    if (id >= 0 && value < 0 && (errno == EINVAL || errno == EIDRM)) {
        // gone, see take(): the one that another program has made since is the lock now
        id = ::semget(key(name_), 1, 0);
        if (id >= 0) {
            id_ = id;
            value = ::semctl(id, 0, GETVAL);
        }
    }
    if (value <= 0) {
        return false;
    }
    // of the last operation, which took it
    const pid_t holder = ::semctl(id, 0, GETPID);
    if (pid != nullptr) {
        *pid = holder;
    }
    return holder != ::getpid();
}

void TextFile::lock_exchange() {
    exchange_locked_ = exchange_lock_ != nullptr && exchange_lock_->lock();
    if (exchange_lock_ != nullptr && flush_after_lock_) {
        flush();
    }
}

void TextFile::unlock_exchange() {
    if (exchange_locked_) {
        exchange_lock_->unlock();
        exchange_locked_ = false;
    }
}

ssize_t TextFile::exchange(const char* data_out, unsigned int length_out, char* data_in, unsigned int length_in) {
    lock_exchange();
    ssize_t retval;
    try {
        if (length_out > max_packet_size()) {
            retval = long_exchange(data_out, length_out, data_in, length_in);
        } else {
            retval = write_packet(data_out, length_out);
            if (retval >= 0) {
                retval = read_response(data_in, length_in);
            }
        }
    } catch (...) {
        // or other programs wait for the lock until this one ends
        try {
            unlock_exchange();
        } catch (...) {
        }
        throw;
    }
    const int read_errno = errno;
    unlock_exchange();
    if (retval < 0) {
        errno = read_errno;
    }
    return retval;
}

// A request in packets, each with a LONG_PACKET header as those of a long answer. The
// motor answers every packet: the last with the answer to the request, the others with
// the packet's header, or with text if it does not take the request.
ssize_t TextFile::long_exchange(const char* data_out, unsigned int length_out, char* data_in, unsigned int length_in) {
    const unsigned int header_size = sizeof(APIControlPacket);
    char packet_out[MAX_API_DATA_SIZE];
    const unsigned int packet_size = std::min<unsigned int>(max_packet_size(), sizeof(packet_out));
    if (length_out > UINT16_MAX || packet_size <= header_size) {
        errno = EMSGSIZE;
        return -EMSGSIZE;
    }
    APIControlPacket header = {};
    header.type = LONG_PACKET;
    header.long_packet.total_length = length_out;
    auto no_answer = [&] {
        std::cerr << "no answer to packet " << header.long_packet.packet_number << " of a request of " << length_out
                  << " bytes: firmware that takes only short ones?" << std::endl;
    };
    unsigned int sent = 0;
    while (true) {
        header.long_packet.packet_number++;
        const unsigned int count = std::min(packet_size - header_size, length_out - sent);
        std::memcpy(packet_out, &header, header_size);
        std::memcpy(packet_out + header_size, data_out + sent, count);
        ssize_t retval = write_packet(packet_out, header_size + count);
        if (retval < 0) {
            return retval;
        }
        sent += count;
        if (sent == length_out) {
            return read_response(data_in, length_in);
        }
        // the answer to a packet that is not the last, whatever the caller's length
        char answer[MAX_API_DATA_SIZE];
        try {
            retval = read_response(answer, sizeof(answer));
        } catch (...) {
            no_answer();
            throw;
        }
        if (retval == header_size && std::memcmp(answer, &header, header_size) == 0) {
            continue;
        }
        if (retval <= 0) {
            no_answer();
            if (retval == 0) {
                errno = ETIMEDOUT;
                retval = -ETIMEDOUT;
            }
            return retval;
        }
        // not the header: the motor's word on why not
        retval = std::min<ssize_t>(retval, length_in);
        std::memcpy(data_in, answer, retval);
        return retval;
    }
}

ssize_t TextFile::read_response(char* data, unsigned int length, unsigned int more_timeout_ms) {
    if (!control_packets_) {
        return read_packet(data, length, more_timeout_ms, false);
    }
    const ssize_t header_size = sizeof(APIControlPacket);
    // a packet is read whole, its header too, whatever the length of data
    char buf[MAX_API_LONG_DATA_SIZE + sizeof(APIControlPacket)];
    APIControlPacket packet = {};
    ssize_t retval;
    while (true) {
        retval = read_packet(buf, sizeof(buf), more_timeout_ms, false);
        const bool control_packet = retval >= header_size && buf[0] == 0;
        if (control_packet) {
            std::memcpy(&packet, buf, header_size);
        }
        if (control_packet && packet.type == TIMEOUT_REQUEST && retval == header_size) {
            more_timeout_ms += packet.timeout_request.timeout_us / 1000;
            continue;
        }
        if (control_packet && packet.type == LONG_PACKET) {
            break;
        }
        // text, or no packet
        if (retval > 0) {
            retval = std::min<ssize_t>(retval, length);
            std::memcpy(data, buf, retval);
        }
        return retval;
    }

    // a long answer: each packet is this header and a part of it
    auto error = [](int e) {
        errno = e;
        return -e;
    };
    const unsigned int total_length = packet.long_packet.total_length;
    uint16_t packet_number = packet.long_packet.packet_number;
    if (total_length > length || packet_number != 1) {
        return error(EINVAL);
    }
    unsigned int received = 0;
    while (true) {
        // a CAN FD frame can be longer than its part
        const unsigned int count = std::min<unsigned int>(retval - header_size, total_length - received);
        std::memcpy(data + received, buf + header_size, count);
        received += count;
        if (received >= total_length) {
            return received;
        }
        retval = read_packet(buf, sizeof(buf), more_timeout_ms, true);
        if (retval < 0) {
            return retval;
        }
        if (retval == 0) {
            return error(ETIMEDOUT);
        }
        std::memcpy(&packet, buf, std::min(retval, header_size));
        if (retval <= header_size || packet.type != LONG_PACKET || packet.long_packet.packet_number != ++packet_number) {
            std::cerr << "Error: expected long packet " << packet_number << " of " << total_length << " bytes, got " << retval << " bytes" << std::endl;
            return error(EINVAL);
        }
    }
}

// Linux before 4.10: an empty reply (an unknown name, a value that is an empty string)
// leaves the sysfs file at its end, and seeking back to the start does not undo that when
// nothing was read, because the kernel's seq_file only rewound if the position changed and
// it is still 0. Every later read on the descriptor then returns nothing without the
// device being asked, so that all replies after an empty one look empty too. From 4.10 on
// a read at position 0 rewinds by itself.
// A build for such a kernel (cmake -DSYSFS_REOPEN_AFTER_EMPTY_READ=ON) takes a new
// descriptor after an empty read. (After the lock is released: closing any descriptor of
// a file drops this process's lockf locks on it.) Other builds do nothing here.
void SysfsFile::reopen_if_at_end() {
#ifdef SYSFS_REOPEN_AFTER_EMPTY_READ
    if (!at_end_) {
        return;
    }
    at_end_ = false;
    int fd = ::open(path_.c_str(), O_RDWR);
    if (fd < 0) {
        throw RuntimeException("Sysfs open error " + std::to_string(errno) + ": " + strerror(errno) + ", " + path_.c_str());
    }
    ::close(fd_);
    fd_ = fd;
#endif
}

SysfsFile::~SysfsFile() {
    int retval = ::close(fd_);
    if (retval) {
        std::cerr << "Sysfs close error " + std::to_string(errno) + ": " + strerror(errno) << std::endl;
    }
}

USBFile::~USBFile() {}

UserSpaceMotor::~UserSpaceMotor() { close(); }

SimulatedMotor::~SimulatedMotor() { close(); }

static std::vector<std::string> mode_color_list = MOTOR_MODE_COLORS;
static std::vector<std::string> mode_upper_color_list = MOTOR_MODE_UPPER_COLORS;

std::string& mode_color(ModeDesired mode) {
    if (mode < mode_color_list.size()) {
        return mode_color_list[mode];
    } else if (mode <= 255 && mode > 255 - mode_upper_color_list.size()) {
        return mode_upper_color_list[mode - (255 - mode_upper_color_list.size() + 1)];
    } else {
        return mode_upper_color_list[mode_upper_color_list.size() - 1];
    }
}

}  // namespace obot
