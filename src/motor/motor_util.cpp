#include "motor_manager.h"
#include "motor.h"
#include "motor_uart.h"
#include "motor_can.h"
#include <iostream>
#include <iomanip>
#include <chrono>
#include <thread>
#include "rt_version.h"
#include "CLI11.hpp"
#include <algorithm>
#include <dirent.h>
#include <fstream>
#include <queue>
#include <random>
#include <signal.h>
#include <string>
#include <sstream>
#include "realtime_thread.h"
#include "motor_thread.h"
#include "keyboard.h"
#include "motor_util_fun.h"
#include "motor_util_completion.h"
#include <json.hpp>
#include "protocol_parser.h"
#include <atomic>
#include <cstddef>
#include <string_view>
#include "terminal.h"
#include <cxxabi.h>
#include "gdbserver.h"
#include "can_time_sync.h"
#include "motor_eth_l2.h"

using namespace obot;

std::atomic<bool> signal_exit{false};

struct cstr {
    char s[100];
};
class Statistics {
 public:
    Statistics(int size = 100) :
        size_(size) {}
    void push(double value) {
        double old_value = 0;
        if (queue_.size() >= size_) {
            old_value = queue_.front();
            queue_.pop_front();
        }
        queue_.push_back(value);
        value_sum_ += value - old_value;
        value_squared_sum_ += pow(value, 2) - pow(old_value, 2);
    }
    double get_mean() const {
        return value_sum_ / queue_.size();
        //return std::accumulate(std::begin(queue_), std::end(queue_), 0)/queue_.size();
    }
    double get_stddev() const {
        if (queue_.size() > 1) {
            double variance = value_squared_sum_ - 2 * value_sum_ * get_mean() + pow(get_mean(), 2) * queue_.size();
            return sqrt(variance / (queue_.size() - 1));
        } else {
            return 0;
        }
    }
    double get_min() const {
        return *std::min_element(std::begin(queue_), std::end(queue_));
    }
    double get_max() const {
        return *std::max_element(std::begin(queue_), std::end(queue_));
    }

 private:
    int size_;
    double value_sum_ = 0, value_squared_sum_ = 0;
    std::deque<double> queue_;
};

void raw_packet_printer(bool set_api, bool set, bool ip_option, std::vector<std::string>& set_api_data, Command& command) {
    uint8_t packet_id;
    uint8_t* packet_data;
    uint8_t length;
    if (set_api) {
        // ascii packet
        packet_id = 4;
        packet_data = (uint8_t*)set_api_data[0].c_str();
        length = set_api_data[0].size();
    } else if (set) {
        // command packet
        packet_id = 1;
        packet_data = (uint8_t*)&command;
        length = sizeof(command);
    } else {
        std::cerr << "Error: --print-raw-packet requires set or --set-api" << std::endl;
        exit(1);
    }
    if (ip_option) {
        uint8_t length_out;
        uint8_t buffer[128];
        figure::ProtocolParser parser(buffer, sizeof(buffer));
        packet_data = parser.generatePacket(packet_data, length, packet_id, &length_out);
        length = length_out;
    }
    if (int retval = write(1, packet_data, length); retval < 0) {
        throw RuntimeErrnoException("error writing to stdout");
    }
    exit(0);
}

void raw_packet_parser() {
    uint8_t buffer[128];
    figure::ProtocolParser parser(buffer, sizeof(buffer));
    parser.registerCallback(1, [](const uint8_t* packet, uint16_t length) {
        std::vector<Command> commands;
        commands.push_back(*reinterpret_cast<const Command*>(packet));
        std::cout << "command: " << commands << std::endl;
    });
    parser.registerCallback(2, [](const uint8_t* packet, uint16_t length) {
        std::vector<Status> statuses;
        statuses.push_back(*reinterpret_cast<const Status*>(packet));
        std::cout << "status: " << statuses << std::endl;
    });
    parser.registerCallback(3, [](const uint8_t* packet, uint16_t length) {
        std::vector<Command> commands;
        commands.push_back(*reinterpret_cast<const Command*>(packet));
        std::cout << "command_status: " << commands << std::endl;
    });
    parser.registerCallback(4, [](const uint8_t* packet, uint16_t length) {
        std::string s(reinterpret_cast<const char*>(packet), length);
        std::cout << "api command: " << s << std::endl;
    });
    parser.registerCallback(5, [](const uint8_t* packet, uint16_t length) {
        std::string s(reinterpret_cast<const char*>(packet), length);
        std::cout << "api response: " << s << std::endl;
    });
    int current_idx = 0;
    while (signal_exit == false) {
        // fill and parse a circular buffer
        if (current_idx == sizeof(buffer)) {
            current_idx = 0;
        }
        struct pollfd fds[1];
        fds[0].fd = 0;
        ssize_t retval = poll(fds, 1, 10);
        if (retval < 0) {
            std::cerr << "Error: poll failed" << std::endl;
            exit(1);
        } else if (retval == 0) {
            continue;
        }
        retval = read(0, buffer, sizeof(buffer) - current_idx);
        if (retval < 0) {
            std::cerr << "Error: read failed" << std::endl;
            exit(1);
        } else if (retval == 0) {
            // closed pipe
            break;
        } else {
            current_idx += retval;
            parser.process(current_idx);
        }
    }
    exit(0);
}

struct ReadOptions {
    bool poll;
    bool ppoll;
    bool aread;
    bool nonblock;
    double frequency_hz;
    bool statistics;
    std::vector<std::string> text;
    bool timestamp_in_seconds;
    bool host_time;
    bool csv;
    bool reconnect;
    bool read_write_statistics;
    std::vector<double> bits;
    bool compute_velocity;
    double timestamp_frequency_hz;
    int precision;
    bool mini;
    bool fastlog;
    bool fastlog2;
    bool print_reserved;
    RealtimeThread::Scheduler scheduler = RealtimeThread::FIFO;
    int cpu = -1;
    double deadline_runtime = .9;
};

struct TrajectoryOptions {
    double frequency_hz = 1000;   // commands per second
    TuningMode wave = TuningMode::SINE;
    double amplitude = 0;
    double wave_frequency_hz = 1;   // hz/s for chirp
    double bias = 0;
    bool absolute = false;
    double duration_s = 0;   // 0: until interrupted
    bool fifo = false;
    int cpu = -1;
    // random: noise between two frequencies, see trajectory_prepare()
    std::vector<double> band_hz = {1, 10};
    uint32_t seed = 1;
    std::vector<double> noise_w, noise_phase;   // rad/s and rad of each sine
    double noise_scale = 0;
    double noise_period_s = 0, noise_peak_velocity = 0;
};

static constexpr double noise_fade_in_s = .5;

// Sum of the sines of the noise at t_s, before the scale and the fade in
static void noise_sum(const TrajectoryOptions& opts, double t_s, double& position, double& velocity) {
    position = 0;
    velocity = 0;
    for (size_t i = 0; i < opts.noise_w.size(); i++) {
        const double phase = opts.noise_w[i] * t_s + opts.noise_phase[i];
        position += std::sin(phase);
        velocity += opts.noise_w[i] * std::cos(phase);
    }
}

// The random wave is noise with a flat spectrum from band_hz[0] to band_hz[1] and
// nothing outside: a sum of sines of the same size with random phases (from the seed),
// at multiples of 1/period in the band. So it repeats after the period, which makes it
// possible to find its largest value: it is scaled for that to be the amplitude. Being
// sines, the velocity that goes with the position is exact.
// Throws if the band does not work out.
void trajectory_prepare(TrajectoryOptions& opts) {
    if (opts.wave != TuningMode::RANDOM) {
        return;
    }
    const double low = opts.band_hz[0], high = opts.band_hz[1];
    if (!(low > 0 && high >= low)) {
        throw std::runtime_error("trajectory --band: needs 0 < LOW <= HIGH");
    }
    if (high > opts.frequency_hz / 2) {
        throw std::runtime_error("trajectory --band: HIGH is more than half the frequency of the commands");
    }
    // 10 s, or longer for there to be a few lines in a narrow or low band
    double period = std::max(10., 1 / low);
    if (high > low) {
        period = std::max(period, std::min(8 / (high - low), 1000.));
    }
    long k_low = std::lround(std::ceil(low * period - 1e-9)), k_high = std::lround(std::floor(high * period + 1e-9));
    k_low = std::max(k_low, 1L);
    if (k_high < k_low) {
        k_high = k_low;
    }
    // what a cycle of the thread has time for
    const long max_lines = 256;
    const long lines = std::min(k_high - k_low + 1, max_lines);
    std::mt19937 generator(opts.seed);
    std::uniform_real_distribution<double> uniform(0, 2 * M_PI);
    opts.noise_w.clear();
    opts.noise_phase.clear();
    for (long i = 0; i < lines; i++) {
        // spread over the band if not every multiple is used
        const long k = lines == 1 ? k_low : k_low + std::lround(static_cast<double>(i) * (k_high - k_low) / (lines - 1));
        opts.noise_w.push_back(2 * M_PI * k / period);
        opts.noise_phase.push_back(uniform(generator));
    }
    opts.noise_period_s = period;
    // the largest value in a period
    const double dt = 1 / (20 * opts.noise_w.back() / (2 * M_PI));
    double peak = 0, peak_velocity = 0;
    for (double t = 0; t < period; t += dt) {
        double position, velocity;
        noise_sum(opts, t, position, velocity);
        peak = std::max(peak, std::fabs(position));
        peak_velocity = std::max(peak_velocity, std::fabs(velocity));
    }
    opts.noise_scale = opts.amplitude / peak;
    opts.noise_peak_velocity = opts.noise_scale * peak_velocity;
}

// The trajectory at time t_s from its start: position about 0, and its derivative.
// All but the square wave start at 0. For the random wave after trajectory_prepare().
void trajectory_point(const TrajectoryOptions& opts, double t_s, double& position, double& velocity) {
    const double a = opts.amplitude;
    const double f = opts.wave_frequency_hz;
    switch (opts.wave) {
        default:
        case TuningMode::SINE:
            position = a * std::sin(2 * M_PI * f * t_s);
            velocity = a * 2 * M_PI * f * std::cos(2 * M_PI * f * t_s);
            break;
        case TuningMode::SQUARE:
            position = std::sin(2 * M_PI * f * t_s) >= 0 ? a : -a;
            velocity = 0;
            break;
        case TuningMode::TRIANGLE: {
            double x = f * t_s - std::floor(f * t_s);   // 0 to 1 in each cycle
            if (x < .25) {
                position = a * 4 * x;
                velocity = a * 4 * f;
            } else if (x < .75) {
                position = a * (2 - 4 * x);
                velocity = -a * 4 * f;
            } else {
                position = a * (4 * x - 4);
                velocity = a * 4 * f;
            }
            break;
        }
        case TuningMode::CHIRP: {
            // frequency f*t: f is in hz/s, as for the tuning modes of the firmware
            double phase = M_PI * f * t_s * t_s;
            position = a * std::sin(phase);
            velocity = a * 2 * M_PI * f * t_s * std::cos(phase);
            break;
        }
        case TuningMode::RANDOM: {
            noise_sum(opts, t_s, position, velocity);
            position *= opts.noise_scale;
            velocity *= opts.noise_scale;
            if (t_s < noise_fade_in_s) {
                // from 0 without a step: the noise is somewhere else at its start
                const double x = M_PI * t_s / noise_fade_in_s;
                const double fade = .5 * (1 - std::cos(x));
                velocity = fade * velocity + .5 * std::sin(x) * M_PI / noise_fade_in_s * position;
                position *= fade;
            }
            break;
        }
    }
}

// A trajectory computed on this host: a MotorThread that in every cycle reads the
// statuses and sends every motor a command with the position and the velocity of the
// trajectory at that time. It is fault tolerant (MotorThread::set_fault_tolerant), so a
// motor that is late or gone is counted and does not stop the commands to the others.
class TrajectoryThread : public MotorThread {
 public:
    // command: what is sent, but for position_desired, velocity_desired and
    // host_timestamp (a count of the commands). offsets: added to the position, per motor.
    TrajectoryThread(const std::vector<std::shared_ptr<Motor>>& motors, const TrajectoryOptions& opts, const Command& command,
                     const std::vector<double>& offsets, bool user_space_driver) :
        MotorThread(1000, user_space_driver),
        opts_(opts),
        offsets_(offsets),
        stale_(motors.size(), 0),
        write_failed_(motors.size(), 0) {
        const uint32_t period_ns = static_cast<uint32_t>(1e9 / opts.frequency_hz);
        set_period_ns(period_ns);
        set_poll_timeout(std::min<uint32_t>(poll_timeout_ns_, period_ns / 2));
        if (opts.fifo || opts.cpu >= 0) {
            set_scheduler(opts.fifo ? RealtimeThread::FIFO : RealtimeThread::NORMAL);
            set_cpu(opts.cpu);
        }
        set_fault_tolerant();
        // not used here, and without it init() asks the motors nothing through the text api
        set_no_controller_dt();
        set_verbose(false);
        // motor_util has checked the versions already, as asked for
        motor_manager_.check_messages_version(Motor::MessagesCheck::NONE);
        motor_manager_.set_motors(motors);
        motor_manager_.set_commands(std::vector<Command>(motors.size(), command));
    }
    ~TrajectoryThread() { stop(); }
    void start() {
        init();
        run();
        running_ = true;
    }
    // Ends with a command to stay where the trajectory is, with velocity 0.
    void stop() {
        if (!running_) {
            return;
        }
        running_ = false;
        done();
        if (!finished_ && count_ > 0) {
            set_commands(last_t_s_, true);
            motor_manager_.write_saved_commands();
        }
    }
    uint32_t count() const { return count_; }
    double time_s() const { return last_t_s_; }
    // Per motor, the cycles without a new status and those in which the command could
    // not be written. For after stop().
    const std::vector<uint32_t>& stale() const { return stale_; }
    const std::vector<uint32_t>& write_failed() const { return write_failed_; }

 protected:
    void controller_update() override {
        for (size_t i = 0; i < stale_.size(); i++) {
            // nothing answers a command before the first one
            stale_[i] += count_ > 0 && !data_.status_fresh[i];
            write_failed_[i] += data_.write_failed[i];
        }
        auto now = std::chrono::steady_clock::now();
        if (count_ == 0) {
            trajectory_start_time_ = now;
        }
        if (!finished_) {
            double t_s = std::chrono::duration<double>(now - trajectory_start_time_).count();
            if (opts_.duration_s > 0 && t_s >= opts_.duration_s) {
                // from here on the same command, to stay at the end
                set_commands(opts_.duration_s, true);
                finished_ = true;
                signal_exit = true;
            } else {
                set_commands(t_s, false);
            }
        }
        motor_manager_.set_command_count(count_);
        count_++;
    }

 private:
    void set_commands(double t_s, bool hold) {
        double position, velocity;
        trajectory_point(opts_, t_s, position, velocity);
        auto& commands = motor_manager_.commands();
        for (size_t i = 0; i < commands.size(); i++) {
            commands[i].position_desired = opts_.bias + offsets_[i] + position;
            commands[i].velocity_desired = hold ? 0 : velocity;
        }
        last_t_s_ = t_s;
    }
    TrajectoryOptions opts_;
    std::vector<double> offsets_;
    std::vector<uint32_t> stale_, write_failed_;
    std::chrono::steady_clock::time_point trajectory_start_time_;
    std::atomic<uint32_t> count_{0};
    std::atomic<double> last_t_s_{0};
    std::atomic<bool> finished_{false};
    bool running_ = false;
};

// motor_util read: a MotorThread that in every cycle reads the statuses in the way the
// options ask for, and with --read-write-statistics writes commands too. The main thread
// prints what it has read (MotorThread::cstack()), so the reads keep their timing when
// the printing is slow.
class ReadThread : public MotorThread {
 public:
    // commands: what --read-write-statistics writes, with a count for host_timestamp.
    ReadThread(const std::vector<std::shared_ptr<Motor>>& motors, const ReadOptions& opts, const std::vector<Command>& commands,
               bool user_space_driver) :
        MotorThread(1000, user_space_driver),
        opts_(opts) {
        // The period is a uint32_t of nanoseconds, a little over 4 s. For a lower
        // frequency the thread reads a whole number of times as often, and one status
        // of print_every() is printed.
        if (!(opts.frequency_hz >= 1e-6)) {
            throw RuntimeException("read --frequency: 1e-6 hz or more");
        }
        print_every_ = static_cast<uint32_t>(std::max(1., std::ceil(.25 / opts.frequency_hz)));
        // not less than 1 us: no motor answers faster, and 0 is no period
        set_period_ns(std::max<uint32_t>(1000, static_cast<uint32_t>(1e9 / (opts.frequency_hz * print_every_))));
        // A cycle that waits for motors that do not answer takes the timeout of each
        // of them, which can be more than the 20 periods that done() waits otherwise.
        set_done_wait(std::chrono::seconds(1));
        // SCHED_FIFO unless asked: a cycle here mostly waits for the motors to answer,
        // and SCHED_DEADLINE takes that wait out of the time it gives the thread. Over
        // CAN that cost a third of the cycles at 2000 hz.
        if (opts.scheduler == RealtimeThread::DEADLINE && opts.cpu >= 0) {
            throw RuntimeException("read --cpu: not with --scheduler deadline, which the kernel refuses on one cpu");
        }
        set_scheduler(opts.scheduler);
        set_cpu(opts.cpu);
        set_deadline_runtime(opts.deadline_runtime);
        // At a frequency that the motors can't answer at, as often as they do: a read
        // that is late is followed by the next at once, not at the next period.
        set_skip_missed_periods(false);
        // the reads are as the options say: pre_update()
        set_no_poll();
        if (!opts.read_write_statistics) {
            set_no_write();
        }
        // not needed, and not every motor can tell its clock frequency
        set_no_controller_dt();
        set_verbose(false);
        // an error ends the thread, for motor_util to report
        set_keep_exception();
        // motor_util has checked the versions already, as asked for
        motor_manager_.check_messages_version(Motor::MessagesCheck::NONE);
        motor_manager_.set_motors(motors);
        motor_manager_.set_commands(commands);
        motor_manager_.set_auto_count(opts.read_write_statistics);
        motor_manager_.set_reconnect(opts.reconnect);
        if (opts.nonblock) {
            for (auto& motor : motors) {
                motor->set_nonblock();
            }
        }
    }
    ~ReadThread() {
        if (!done()) {
            // The thread is still in a read and uses this object and the motors:
            // nothing can be destroyed under it. What is printed so far is kept.
            std::cerr << "read: the thread did not end, a read does not return" << std::endl;
            std::cout.flush();
            fflush(nullptr);
            std::_Exit(1);
        }
    }
    // of the statuses that the thread reads, one of this many is for printing
    uint32_t print_every() const { return print_every_; }
    // --ppoll: how often it did not get all the motors, and what it returned the last time
    uint32_t multipoll_errors() const { return multipoll_errors_; }
    int multipoll_error() const { return multipoll_error_; }

 protected:
    void pre_update() override {
        if (opts_.aread) {
            motor_manager_.aread();
        }
        if (opts_.poll) {
            motor_manager_.poll();
        }
        if (opts_.ppoll) {
            int retval = motor_manager_.multipoll(1000 * 1000);
            if (retval < 0) {
                multipoll_error_ = retval;
                multipoll_errors_++;
            }
        }
    }
    void post_update() override {
        if (opts_.nonblock) {
            motor_manager_.start_nonblocking_read();
        }
    }

 private:
    ReadOptions opts_;
    uint32_t print_every_ = 1;
    std::atomic<uint32_t> multipoll_errors_{0};
    std::atomic<int> multipoll_error_{0};
};

// AI generated formatter for fully expanded --help-all
class DeepHelpFormatter : public CLI::Formatter {
 public:
    std::string make_expanded(const CLI::App* sub, CLI::AppFormatMode mode) const override {
        std::string out = std::string(ANSI_YELLOW) + std::string(sub->get_name()) + std::string(ANSI_RESET) + "\n";
        out += make_description(sub);
        out += make_positionals(sub);
        out += make_groups(sub, CLI::AppFormatMode::Sub);

        auto subcommands = sub->get_subcommands(
            [](const CLI::App* app) {
                return !app->get_name().empty() && app->get_group() != "";
            });

        if (!subcommands.empty()) {
            out += "\nSubcommands:\n";
            for (const CLI::App* scom : subcommands) {
                out += "  ---\n";
                out += make_expanded(scom, mode);
            }
        }
        return out;
    }
};

int _main(int argc, char** argv) {
    CLI::App app{
        "Utility for communicating with motor drivers\n"
        "\n"
        "Use the environment variable MOTOR_UTIL_CONFIG_DIR to set the configuration directory\n"
        "Or else the configuration path is checked in order:\n"
        "    ~/.config/motor_util/\n"
        "    /etc/motor_util/\n"
        "    /usr/share/motor-realtime/\n"};
    bool verbose_list = false, no_list = false, version = false, list_names = false, list_path = false, list_devpath = false, list_serial_number = false, list_devnum = false;
    bool list_ethernet_interfaces = false;
    bool no_dfu_list = false;
    bool user_space_driver = false;
    std::vector<std::string> names = {};
    std::vector<std::string> paths = {};
    std::vector<std::string> devpaths = {};
    std::vector<std::string> serial_numbers = {};
    std::vector<std::string> uart_paths = {};
    std::vector<std::string> can_devs = {"any"};
    bool uart_raw = false;
    bool list_api_names = false;
    bool print_raw_packet = false;
    bool parse_raw_packet = false;
    std::vector<std::string> ips = {};
    std::vector<std::string> macs = {};

    std::string config_dir = get_config_dir();
    std::string json_ip_file_default = config_dir + "device_ip_map.json";
    std::string json_ip_file = json_ip_file_default;
    std::string json_mac_file_default = config_dir + "device_mac_map.json";
    std::string json_mac_file = json_mac_file_default;
    bool no_print_unconnected = false;
    Command command = {};
    Completion completion;
    std::vector<std::pair<std::string, ModeDesired>> mode_map;
    for (const std::pair<const ModeDesired, const std::string>& pair : MotorManager::mode_map) {
        mode_map.push_back({pair.second, pair.first});
    }
    std::vector<std::pair<std::string, ModeDesired>> tuning_mode_options_map{
        {"position", ModeDesired::POSITION}, {"velocity", ModeDesired::VELOCITY}, {"torque", ModeDesired::TORQUE}, {"current", ModeDesired::CURRENT}, {"voltage", ModeDesired::VOLTAGE}, {"impedance", ModeDesired::IMPEDANCE}};
    std::vector<std::pair<std::string, TuningMode>> tuning_mode_map{
        {"sine", TuningMode::SINE}, {"square", TuningMode::SQUARE}, {"triangle", TuningMode::TRIANGLE}, {"chirp", TuningMode::CHIRP}, {"random", TuningMode::RANDOM}};
    std::vector<std::pair<std::string, StepperMode>> stepper_mode_map{
        {"current", StepperMode::STEPPER_CURRENT}, {"voltage", StepperMode::STEPPER_VOLTAGE}};
    std::vector<std::string> set_api_data;
    bool api_mode = false;
    bool api_timing = false;
    int run_stats = 100;
    int timeout_ms = 10;
    bool allow_simulated = false;
    bool use_cmd_status_req = false;
    Motor::MessagesCheck check_messages_version = Motor::MessagesCheck::MAJOR;
    std::vector<std::pair<std::string, Motor::MessagesCheck>> messages_check_map{
        {"none", Motor::MessagesCheck::NONE}, {"major", Motor::MessagesCheck::MAJOR}, {"minor", Motor::MessagesCheck::MINOR}};
    bool command_gpio = false;
    bool lock_motors = false;
    ReadOptions read_opts = {.poll = false, .ppoll = false, .aread = false, .nonblock = false, .frequency_hz = 1000, .statistics = false, .text = {"log"}, .timestamp_in_seconds = false, .host_time = false, .csv = false, .reconnect = false, .read_write_statistics = false, .bits = {100, 1}, .compute_velocity = false, .timestamp_frequency_hz = 170e6, .precision = 5};
    bool get_log = false;
    app.formatter(std::make_shared<DeepHelpFormatter>());
    app.set_help_all_flag("--help-all", "Expand all help options and subcommands");
    auto set = app.add_subcommand("set", "Send data to motor(s)");
    set->add_option("--host_time", command.host_timestamp, "Host time");
    completion.choices(set->add_option("--mode", command.mode_desired, "Mode desired"), mode_map);
    set->add_option("--current", command.current_desired, "Current desired");
    set->add_option("--position", command.position_desired, "Position desired");
    set->add_option("--velocity", command.velocity_desired, "Velocity desired");
    set->add_option("--torque", command.torque_desired, "Torque desired");
    set->add_option("--torque_dot", command.torque_dot_desired, "Torque dot desired");
    set->add_option("--reserved", command.reserved, "Reserved command");
    set->add_option("--gpio", command_gpio, "GPIO output");
    set->add_flag("--cmd-status-req", use_cmd_status_req, "Request status on set");
    auto current_command_mode = set->add_subcommand("current", "Current control mode")->final_callback([&]() { command.mode_desired = ModeDesired::CURRENT; })->fallthrough();
    current_command_mode->add_option("--iq", command.current.iq, "Q axis current (A peak)");
    current_command_mode->add_option("--id", command.current.id, "D axis current (A peak)");
    auto motor_torque_mode = set->add_subcommand("motor_torque", "Motor torque control mode")->final_callback([&]() { command.mode_desired = ModeDesired::MOTOR_TORQUE; })->fallthrough();
    motor_torque_mode->add_option("--motor_torque", command.motor_torque.motor_torque, "Motor torque (Nm)");
    // set --mode motor_torque --torque sets the same field
    static_assert(offsetof(Command, torque_desired) == offsetof(Command, motor_torque.motor_torque), "--torque is not the motor torque");
    auto state_mode = set->add_subcommand("state", "State control mode")->final_callback([&]() { command.mode_desired = ModeDesired::STATE; })->fallthrough();
    state_mode->add_option("--kp", command.state.kp, "Position error gain");
    state_mode->add_option("--kd", command.state.kd, "Velocity error gain");
    state_mode->add_option("--kt", command.state.kt, "Torque error gain");
    state_mode->add_option("--ks", command.state.ks, "Torque dot error gain");
    auto impedance_mode = set->add_subcommand("impedance", "Impedance control mode")->final_callback([&]() { command.mode_desired = ModeDesired::IMPEDANCE; })->fallthrough();
    impedance_mode->add_option("--stiffness", command.impedance.stiffness, "Stiffness (Nm/rad)");
    impedance_mode->add_option("--damping", command.impedance.damping, "Damping (Nm/(rad/s))");
    auto stepper_tuning_mode = set->add_subcommand("stepper_tuning", "Stepper tuning mode")->final_callback([&]() { command.mode_desired = ModeDesired::STEPPER_TUNING; });
    stepper_tuning_mode->add_option("--amplitude", command.stepper_tuning.amplitude, "Phase position tuning amplitude");
    stepper_tuning_mode->add_option("--frequency", command.stepper_tuning.frequency, "Phase tuning frequency hz, or hz/s for chirp, or low pass cutoff for random");
    completion.choices(stepper_tuning_mode->add_option("--mode", command.stepper_tuning.mode, "Phase tuning mode"), tuning_mode_map);
    stepper_tuning_mode->add_option("--kv", command.stepper_tuning.kv, "Motor kv (rad/s)");
    completion.choices(stepper_tuning_mode->add_option("--stepper_mode", command.stepper_tuning.stepper_mode, "Current/voltage mode"), stepper_mode_map);
    auto position_tuning_mode = set->add_subcommand("position_tuning", "Position tuning mode")->final_callback([&]() { command.mode_desired = ModeDesired::POSITION_TUNING; });
    position_tuning_mode->add_option("--amplitude", command.position_tuning.amplitude, "Position tuning amplitude");
    position_tuning_mode->add_option("--frequency", command.position_tuning.frequency, "Position tuning frequency hz, or hz/s for chirp, or low pass cutoff for random");
    completion.choices(position_tuning_mode->add_option("--mode", command.position_tuning.mode, "Position tuning mode"), tuning_mode_map);
    position_tuning_mode->add_option("--bias", command.position_tuning.bias, "Position trajectory offset");
    auto current_tuning_mode = set->add_subcommand("current_tuning", "Current tuning mode")->final_callback([&]() { command.mode_desired = ModeDesired::CURRENT_TUNING; });
    current_tuning_mode->add_option("--amplitude", command.current_tuning.amplitude, "Current tuning amplitude");
    current_tuning_mode->add_option("--frequency", command.current_tuning.frequency, "Current tuning frequency hz, or hz/s for chirp, or low pass cutoff for random");
    completion.choices(current_tuning_mode->add_option("--mode", command.current_tuning.mode, "Current tuning mode"), tuning_mode_map);
    current_tuning_mode->add_option("--bias", command.current_tuning.bias, "Current trajectory offset");
    auto stepper_velocity_mode = set->add_subcommand("stepper_velocity", "Stepper velocity mode")->final_callback([&]() { command.mode_desired = ModeDesired::STEPPER_VELOCITY; });
    stepper_velocity_mode->add_option("--voltage", command.stepper_velocity.voltage, "Phase voltage amplitude");
    stepper_velocity_mode->add_option("--velocity", command.stepper_velocity.velocity, "Phase velocity");
    stepper_velocity_mode->add_option("--current", command.stepper_velocity.current, "Current desired");
    completion.choices(stepper_velocity_mode->add_option("--stepper_mode", command.stepper_velocity.stepper_mode, "Current/voltage mode"), stepper_mode_map);
    auto tuning_mode = set->add_subcommand("tuning", "Tuning mode")->final_callback([&]() { command.mode_desired = ModeDesired::TUNING; });
    tuning_mode->add_option("--amplitude", command.tuning_command.amplitude, "Tuning amplitude");
    tuning_mode->add_option("--frequency", command.tuning_command.frequency, "Tuning frequency hz, or hz/s for chirp, or low pass cutoff for random");
    completion.choices(tuning_mode->add_option("--tuning_mode", command.tuning_command.tuning_mode, "Tuning mode"), tuning_mode_map);
    completion.choices(tuning_mode->add_option("--mode", command.tuning_command.mode, "Main Mode"), tuning_mode_options_map);
    tuning_mode->add_option("--bias", command.tuning_command.bias, "Trajectory offset");
    auto voltage_mode = set->add_subcommand("voltage", "Voltage mode")->final_callback([&]() { command.mode_desired = ModeDesired::VOLTAGE; });
    voltage_mode->add_option("--voltage", command.voltage.voltage_desired, "Vq voltage desired");
    TrajectoryOptions trajectory_opts;
    decltype(command.mode_desired) trajectory_mode = ModeDesired::POSITION;
    std::vector<std::pair<std::string, TuningMode>> trajectory_wave_map{
        {"sine", TuningMode::SINE}, {"square", TuningMode::SQUARE}, {"triangle", TuningMode::TRIANGLE}, {"chirp", TuningMode::CHIRP}, {"random", TuningMode::RANDOM}};
    auto trajectory = app.add_subcommand("trajectory", "Send a trajectory generated on this host: commands with its position and velocity, at a fixed frequency until interrupted");
    trajectory->footer(
        "The position is relative to where each motor is at the start, unless --absolute. "
        "It ends with a command to stay at the last position with velocity 0. The commands "
        "are sent by a MotorThread, which also reads a status from each motor in every "
        "cycle: a following read prints those. The other "
        "fields of the commands, and the mode if --mode is not given, are those of set if "
        "it is also given, which then doesn't send a command of its own. The random wave "
        "is noise with a flat spectrum in --band and nothing outside it, that stays "
        "within the amplitude and repeats after 10 s or more. It fades in over half a second.");
    trajectory->add_option("--frequency", trajectory_opts.frequency_hz, "Commands per second")->check(CLI::Range(0.1, 100000.))->capture_default_str();
    auto trajectory_mode_option = completion.choices(trajectory->add_option("--mode", trajectory_mode, "Mode desired"), mode_map)->default_str("position");
    completion.choices(trajectory->add_option("--wave", trajectory_opts.wave, "Trajectory shape"), trajectory_wave_map)->default_str("sine");
    trajectory->add_option("--amplitude", trajectory_opts.amplitude, "Amplitude (rad), for random the largest position")->required();
    trajectory->add_option("--wave-frequency", trajectory_opts.wave_frequency_hz, "Frequency of the wave in hz, or hz/s for chirp")->check(CLI::NonNegativeNumber)->capture_default_str();
    trajectory->add_option("--band", trajectory_opts.band_hz, "Frequency range of the random wave in hz")->type_name("LOW HIGH")->expected(2)->capture_default_str();
    trajectory->add_option("--seed", trajectory_opts.seed, "Another seed is another random wave")->capture_default_str();
    trajectory->add_option("--bias", trajectory_opts.bias, "Position offset (rad)")->capture_default_str();
    trajectory->add_flag("--absolute", trajectory_opts.absolute, "Positions are not relative to the position at the start");
    trajectory->add_option("--duration", trajectory_opts.duration_s, "Stop after this many seconds")->check(CLI::NonNegativeNumber);
    trajectory->add_flag("--fifo", trajectory_opts.fifo, "SCHED_FIFO for the sending thread, the default is SCHED_DEADLINE");
    trajectory->add_option("--cpu", trajectory_opts.cpu, "Run the sending thread on this cpu only, not with SCHED_DEADLINE");
    auto read_option = app.add_subcommand("read", "Print data received from motor(s)");
    read_option->add_flag("-s,--timestamp-in-seconds", read_opts.timestamp_in_seconds, "Report motor timestamp as seconds since start and unwrap");
    read_option->add_flag("--poll", read_opts.poll, "Use poll before read");
    read_option->add_flag("--ppoll", read_opts.ppoll, "Use multipoll before read");
    read_option->add_flag("--aread", read_opts.aread, "Use aread before poll");
    read_option->add_flag("--nonblock", read_opts.nonblock, "Use non-blocking i/o for read");
    read_option->add_option("--frequency", read_opts.frequency_hz, "Read frequency in Hz");
    std::vector<std::pair<std::string, RealtimeThread::Scheduler>> scheduler_map{
        {"fifo", RealtimeThread::FIFO}, {"deadline", RealtimeThread::DEADLINE}, {"normal", RealtimeThread::NORMAL}};
    completion.choices(read_option->add_option("--scheduler", read_opts.scheduler, "Scheduling of the reading thread: SCHED_FIFO, SCHED_DEADLINE, or as any other thread"), scheduler_map)->default_str("fifo");
    read_option->add_option("--cpu", read_opts.cpu, "Run the reading thread on this cpu only, not with deadline");
    read_option->add_option("--deadline-runtime", read_opts.deadline_runtime, "With deadline, the part of a period that the reading thread may run; less for a cpuset of few or slow cpus")->check(CLI::Range(.01, 1.))->capture_default_str();
    read_option->add_flag("--statistics", read_opts.statistics, "Print statistics rather than values");
    read_option->add_flag("--read-write-statistics", read_opts.read_write_statistics, "Perform read then write when doing statistics test");
    auto text_read = read_option->add_option("--text", read_opts.text, "Read the text api for variable")->expected(0, -1)->capture_default_str();
    read_option->add_flag("-t,--host-time-seconds", read_opts.host_time, "Print host read time");
    read_option->add_flag("--csv", read_opts.csv, "Convenience to set --no-list, --host-time-seconds, and --timestamp-in-seconds");
    read_option->add_flag("-r,--reconnect", read_opts.reconnect, "Try to reconnect by usb path");
    read_option->add_flag("-v,--compute-velocity", read_opts.compute_velocity, "Compute velocity from motor and joint position");
    read_option->add_option("-p,--precision", read_opts.precision, "floating point precision output")->expected(1);
    auto read_mini = read_option->add_flag("-m,--short", read_opts.mini, "Shorter output");
    read_option->add_flag("--fast_log", read_opts.fastlog, "Print the fast log");
    read_option->add_flag("--fast_log2", read_opts.fastlog2, "Print the fast log2");
    app.add_flag("--get-log", get_log, "Print the log");
    read_option->add_flag("--print-reserved", read_opts.print_reserved, "Print reserved fields")->excludes(read_mini);
    auto timestamp_frequency_option = read_option->add_option("--timestamp-frequency", read_opts.timestamp_frequency_hz, "Override timestamp frequency in hz");
    auto bits_option = read_option->add_option("--bits", read_opts.bits, "Process noise and display bits, ±3σ window 100 [experimental]")->type_name("NUM_SAMPLES RANGE")->expected(0, 2)->capture_default_str();
    app.add_flag("-l,--list", verbose_list, "Verbose list connected motors");
    auto check_messages_version_option = completion.choices(app.add_flag("-c,--check-messages-version", check_messages_version, "Check motor messages version")->type_name("TYPE"), messages_check_map)->expected(0, 1)->default_str("major");
    app.add_flag("--no-list", no_list, "Do not list connected motors. Motors given by address (--can INTERFACE:ID, --eth-l2 INTERFACE-MAC, --ips IP) are then not asked for their name and versions, and their messages version is not checked unless -c is given");
    app.add_flag("-v,--version", version, "Print version information");
    app.add_flag("--list-names-only", list_names, "Print only connected motor names");
    app.add_flag("--list-path-only", list_path, "Print only connected motor paths");
    app.add_flag("--list-devpath-only", list_devpath, "Print only connected motor devpaths");
    app.add_flag("--list-serial-number-only", list_serial_number, "Print only connected motor serial numbers");
    app.add_flag("--list-devnum-only", list_devnum, "Print only usb device numbers");
    app.add_flag("--list-ethernet-interfaces-only", list_ethernet_interfaces, "Print the system ethernet interfaces");
    app.add_flag("--no-dfu-list", no_dfu_list, "Don't list stm devices in dfu mode");
    app.add_flag("-u,--user-space", user_space_driver, "Connect through user space usb");
    auto name_option = app.add_option("-n,--names", names, "Connect only to NAME(S)")->type_name("NAME")->expected(-1);
    app.add_flag("--allow-simulated", allow_simulated, "Allow simulated motors if not connected")->needs(name_option);
    app.add_option("-p,--paths", paths, "Connect only to PATHS(S)")->type_name("PATH")->expected(-1);
    app.add_option("-d,--devpaths", devpaths, "Connect only to DEVPATHS(S)")->type_name("DEVPATH")->expected(-1);
    app.add_option("-s,--serial_numbers", serial_numbers, "Connect only to SERIAL_NUMBERS(S)")->type_name("SERIAL_NUMBER")->expected(-1);
    auto eth_l2_option = app.add_option("-e,--eth-l2", macs, "Connect to motor eth l2 [INTERFACE-]MAC(S)")->type_name("[INTERFACE-]MAC")->expected(0, -1)->default_str("any");
    app.add_option("--json-mac-file", json_mac_file, "Use json file to map mac addresses")->type_name("JSON_FILE")->expected(1)->capture_default_str();
    auto ip_option = app.add_option("-i,--ips", ips, "Connect to IP(S). If left empty, connect to all ips specified in --json-ip-file")->type_name("IP")->expected(0, -1)->default_str("{}");
    app.add_option("-j,--json-ip-file", json_ip_file, "Use json file to map ip addresses")->type_name("JSON_FILE")->expected(1)->capture_default_str();
    app.add_flag("--no-print-unconnected", no_print_unconnected, "Don't print unconnected motors, currently only used with --ips");
    auto uart_paths_option = app.add_option("-a,--uart-paths", uart_paths, "Connect to UART_PATH(S) [BAUD_RATE]")->type_name("UART_PATH")->expected(-1);
    app.add_flag("--uart-raw", uart_raw, "Use raw protocol for UART")->needs(uart_paths_option);
    app.add_flag("--lock", lock_motors, "Lock write access to motors");
    auto set_api = app.add_option("--set-api", set_api_data, "Send API data (to set parameters)")->expected(1, -1);
    app.add_flag("--list-api", list_api_names, "List all api names of first motor");
    app.add_flag("--api", api_mode, "Enter API mode");
    app.add_flag("--api-timing", api_timing, "Print API response times");
    auto gdbserver = app.add_subcommand("gdbserver", "Use gdb protocol over api");
    int gdb_port = 3293;
    bool gdb_verbose = false;
    gdbserver
        ->add_option("--port", gdb_port, "TCP port for gdb's target remote")
        ->capture_default_str();
    gdbserver->add_flag("--verbose", gdb_verbose, "Print the packets");
    auto time_sync = app.add_subcommand("time_sync", "Send this host's time to the nodes of CAN interface(s), periodically. Doesn't connect to motors");
    time_sync->footer(
        "Each time is two CAN FD frames to all nodes (id 0x07F): a SYNC of one byte, and a "
        "follow up that says when the SYNC was sent. See can_time_sync.h.");
    std::vector<std::string> time_interfaces = {"can0"};
    uint32_t time_frequency_hz = 1;
    bool time_verbose = false;
    time_sync->add_option("--interface", time_interfaces, "CAN interface(s)")->expected(1, -1)->capture_default_str();
    time_sync->add_option("--frequency", time_frequency_hz, "Times per second")->check(CLI::PositiveNumber)->capture_default_str();
    time_sync->add_flag("--verbose", time_verbose, "Print each time sent");
    auto run_stats_option = app.add_option("--run-stats", run_stats, "Check firmware run timing")->type_name("NUM_SAMPLES")->expected(0, 1)->capture_default_str();
    auto set_timeout_option = app.add_option("--set-timeout", timeout_ms, "Set timeout in ms")->expected(0, 1)->capture_default_str();
    auto can_option = app.add_option("-f,--can", can_devs, "Connect to CAN_DEVS(S)")->type_name("CAN_DEV")->expected(0, -1)->capture_default_str();
    bool no_can_lock = false;
    app.add_flag("--no-can-lock", no_can_lock, "Don't wait for other programs that ask the same CAN node: saves a read a few system calls, and two programs on one node can then take it off the bus")->needs(can_option);
    app.add_flag("--print-raw-packet", print_raw_packet, "Print raw packet only. Doesn't connect to motors");
    app.add_flag("--parse-raw-packet", parse_raw_packet, "Parse raw packet only from stdin. Doesn't connect to motors")->needs(ip_option);
    if (argc > 1 && (std::string(argv[1]) == "--complete" || std::string(argv[1]) == "--complete-value")) {
        using Line = Completion::Line;
        const CLI::Option* user_space_option = app.get_option("--user-space");
        const auto motors_text = [&](std::string (Motor::*text)() const) {
            return [text, user_space_option](const Line& line) {
                std::vector<std::string> texts;
                // not connected: a motor with another messages version is listed too
                for (const auto& motor : MotorManager(line.has(user_space_option)).get_connected_motors(false)) {
                    texts.push_back((motor.get()->*text)());
                }
                return texts;
            };
        };
        const auto json_keys = [](const std::string& file) {
            std::vector<std::string> keys;
            try {
                const auto json = nlohmann::ordered_json::parse(std::ifstream(file));
                for (const auto& item : json.items()) {
                    keys.push_back(item.key());
                }
            } catch (const std::exception&) {
            }
            return keys;
        };
        // interfaces of one kind (ARPHRD_ in if_arp.h), also those that are down
        const auto interfaces = [](const std::string& type, const std::string& end) {
            std::vector<std::string> names;
            if (DIR* directory = opendir("/sys/class/net")) {
                while (const dirent* entry = readdir(directory)) {
                    std::string interface_type;
                    std::ifstream(std::string("/sys/class/net/") + entry->d_name + "/type") >> interface_type;
                    if (interface_type == type) {
                        names.push_back(entry->d_name + end);
                    }
                }
                closedir(directory);
            }
            std::sort(names.begin(), names.end());
            return names;
        };
        const auto json_file = [](const Line&) { return std::vector<std::string>{"@files json"}; };
        CLI::Option* json_ip_option = app.get_option("--json-ip-file");
        CLI::Option* json_mac_option = app.get_option("--json-mac-file");
        // the api names are those of the motor that the line selects: the shell runs
        // motor_util for them, once for a command line
        const std::vector<const CLI::Option*> motor_options{
            name_option, app.get_option("--paths"), app.get_option("--devpaths"), app.get_option("--serial_numbers"),
            eth_l2_option, json_mac_option, ip_option, json_ip_option, uart_paths_option, app.get_option("--uart-raw"),
            can_option, user_space_option, app.get_option("--allow-simulated"), check_messages_version_option};
        const auto api_names = [&](const Line& line) {
            std::string run = "@run";
            for (const auto& given : line.given) {
                if (std::find(motor_options.begin(), motor_options.end(), given.first) != motor_options.end()) {
                    run += "\t--" + given.first->get_lnames().front();
                    for (const std::string& value : given.second) {
                        run += "\t" + value;
                    }
                }
            }
            return std::vector<std::string>{run + "\t--no-list\t--list-api"};
        };
        completion.values[name_option] = motors_text(&Motor::name);
        completion.values[app.get_option("--paths")] = motors_text(&Motor::base_path);
        completion.values[app.get_option("--devpaths")] = motors_text(&Motor::dev_path);
        completion.values[app.get_option("--serial_numbers")] = motors_text(&Motor::serial_number);
        completion.values[json_ip_option] = json_file;
        completion.values[json_mac_option] = json_file;
        completion.values[ip_option] = [&](const Line& line) { return json_keys(line.value(json_ip_option, json_ip_file)); };
        completion.lists["eth-interfaces"] = [&] { return interfaces("1", "-"); };
        completion.lists["can-interfaces"] = [&] { return interfaces("280", ":"); };
        completion.values[eth_l2_option] = [&](const Line& line) {
            std::vector<std::string> offers = interfaces("1", "-");
            const std::vector<std::string> names = json_keys(line.value(json_mac_option, json_mac_file));
            offers.insert(offers.end(), names.begin(), names.end());
            return offers;
        };
        completion.values[can_option] = [&](const Line&) { return interfaces("280", ":"); };
        completion.values[time_sync->get_option("--interface")] = [&](const Line&) { return interfaces("280", ""); };
        completion.values[set_api] = api_names;
        completion.values[text_read] = api_names;
        return completion.run(app, std::string(argv[1]) == "--complete-value", std::vector<std::string>(argv + 2, argv + argc));
    }
    CLI11_PARSE(app, argc, argv);

    signal(SIGINT, [](int /* signum */) { signal_exit = true; });

    if (*time_sync) {
        std::vector<std::unique_ptr<obot::CANTimeSync>> syncs;
        for (const std::string& interface : time_interfaces) {
            syncs.push_back(std::make_unique<obot::CANTimeSync>(interface));
        }
        RealtimeThread thread(time_frequency_hz, [&]() {
            for (auto& sync : syncs) {
                try {
                    const auto time = sync->send().time_since_epoch();
                    if (time_verbose) {
                        const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(time);
                        std::cout << sync->interface() << " " << seconds.count() << "." << std::setw(9) << std::setfill('0')
                                  << (time - seconds).count() << std::setfill(' ')
                                  << (sync->hardware() ? " hardware" : " software") << std::endl;
                    }
                } catch (const std::runtime_error& e) {
                    std::cerr << e.what() << std::endl;
                }
            }
        });
        thread.run();
        while (!signal_exit) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        thread.done();
        return 0;
    }

    if (command_gpio) {
        command.misc.gpio = 1;
    }

    // Nothing is printed about the motors, so they need not be asked who they are, unless
    // for the check of the messages version when that is asked for. (Not for read --csv,
    // which sets no_list below: it is not the user's --no-list.)
    const bool identify_motors = !no_list || (*check_messages_version_option && check_messages_version != Motor::MessagesCheck::NONE);

    if (*read_option && read_opts.csv) {
        read_opts.timestamp_in_seconds = true;
        read_opts.host_time = true;
        no_list = true;
        no_print_unconnected = true;
    }

    if (print_raw_packet) {
        // todo move ip specific stuff to motor_ip.cpp
        raw_packet_printer(static_cast<bool>(*set_api), static_cast<bool>(*set), static_cast<bool>(*ip_option),
                           set_api_data, command);
    }

    if (parse_raw_packet) {
        // only makes sense with the ip option
        if (!*ip_option) {
            std::cerr << "Error: --parse-raw-packet requires --ips" << std::endl;
            exit(1);
        }
        raw_packet_parser(); // doesn't exit without signal
        exit(1);
    }

    if (list_ethernet_interfaces) {
        auto e = get_eth_interfaces();
        for (auto& i : e) {
            std::cout << i << " ";
        }
        std::cout << std::endl;
        return 0;
    }

    MotorManager m(user_space_driver, check_messages_version);
    m.set_identify(identify_motors);
    // with --ips and no ip, the motors of the json file that answer are the ones used
    const bool identify_ips = identify_motors || (*ip_option && ips.empty());
    std::vector<std::shared_ptr<Motor>> motors;
    if (names.size()) {
        motors = m.get_motors_by_name(names, true, allow_simulated);
    }
    if (paths.size()) {
        auto tmp_motors = m.get_motors_by_path(paths);
        motors.insert(motors.end(), tmp_motors.begin(), tmp_motors.end());
    }
    if (devpaths.size()) {
        auto tmp_motors = m.get_motors_by_devpath(devpaths);
        motors.insert(motors.end(), tmp_motors.begin(), tmp_motors.end());
    }
    if (serial_numbers.size()) {
        auto tmp_motors = m.get_motors_by_serial_number(serial_numbers);
        motors.insert(motors.end(), tmp_motors.begin(), tmp_motors.end());
    }
    if (*ip_option) {
        std::vector<std::string> ip_aliases;
        // translate name aliases to ips via json file
        if (access(json_ip_file.c_str(), F_OK) == 0) {
            try {
                auto motor_ips = nlohmann::ordered_json::parse(std::ifstream(json_ip_file));
                if (ips.size() == 0) {
                    // connect to all ips
                    for (auto& ip : motor_ips.items()) {
                        ips.push_back(ip.key());
                    }
                }
                for (auto& address : ips) {
                    if (motor_ips.find(address) != motor_ips.end()) {
                        ip_aliases.push_back(address);
                        address = motor_ips[address].get<std::string>();

                    } else {
                        ip_aliases.push_back("");
                    }
                }

            } catch (nlohmann::json::parse_error& e) {
                std::cerr << "Error: json file " << json_ip_file << " could not be parsed: " << e.what() << std::endl;
            }
        } else {
            if (json_ip_file != json_ip_file_default) {
                std::cerr << "Error: json file " << json_ip_file << " not accessible" << std::endl;
            }
        }

        m.set_identify(identify_ips);
        auto tmp_motors = m.get_motors_by_ip(ips, true, !no_print_unconnected, false, ip_aliases);
        motors.insert(motors.end(), tmp_motors.begin(), tmp_motors.end());
        // for these only, not for the motors of the other options
        m.set_identify(identify_motors);
    }
    if (*eth_l2_option) {
        std::vector<std::string> mac_aliases;
        // translate name aliases to macs via json file
        if (access(json_mac_file.c_str(), F_OK) == 0) {
            try {
                auto motor_macs = nlohmann::ordered_json::parse(std::ifstream(json_mac_file));
                for (auto& address : macs) {
                    if (motor_macs.find(address) != motor_macs.end()) {
                        address = motor_macs[address].get<std::string>();
                    }
                }

            } catch (nlohmann::json::parse_error& e) {
                std::cerr << "Error: json file " << json_mac_file << " could not be parsed: " << e.what() << std::endl;
            }
        } else {
            if (json_mac_file != json_mac_file_default) {
                std::cerr << "Error: json file " << json_mac_file << " not accessible" << std::endl;
            }
        }

        auto tmp_motors = m.get_motors_by_eth_l2(macs, true, !no_print_unconnected);
        motors.insert(motors.end(), tmp_motors.begin(), tmp_motors.end());
    }
    if (uart_paths.size()) {
        uint32_t baud_rate = 0;
        if (uart_paths.size() > 1) {
            char* p;
            long i = std::strtol(uart_paths.back().c_str(), &p, 10);
            if (*p == 0) {
                baud_rate = i;
                uart_paths.pop_back();
            }
        }
        std::vector<std::shared_ptr<Motor>> tmp_motors;
        if (baud_rate) {
            tmp_motors = m.get_motors_uart_by_devpath(uart_paths, uart_raw, baud_rate);
        } else {
            tmp_motors = m.get_motors_uart_by_devpath(uart_paths, uart_raw);
        }
        motors.insert(motors.end(), tmp_motors.begin(), tmp_motors.end());
    }

    if (*can_option) {
        // enumerate_can_devices() and the identity queries in MotorCAN's constructor run
        // before there are any motors to apply --set-timeout to, so set the default here.
        MotorCAN::set_lock_requests(!no_can_lock);
        if (*set_timeout_option) {
            MotorCAN::set_default_timeout_ms(timeout_ms);
        }
        std::vector<std::shared_ptr<Motor>> tmp_motors;
        tmp_motors = m.get_motors_can(can_devs);
        motors.insert(motors.end(), tmp_motors.begin(), tmp_motors.end());
    }

    bool messages_mismatch = false;
    std::string messages_mismatch_error;
    // remove null motors
    {
        auto i = std::begin(motors);
        while (i != std::end(motors)) {
            if (!*i) {
                i = motors.erase(i);
            } else {
                ++i;
            }
        }
        if (motors.size() > 0) {
            try {
                m.set_motors(motors);
            } catch (RuntimeException& e) {
                messages_mismatch = true;
                messages_mismatch_error = e.what();
                m.check_messages_version(Motor::MessagesCheck::NONE);
                m.set_motors(motors);
            }
        }
    }

    if (!names.size() && !paths.size() && !devpaths.size() && !serial_numbers.size() && !uart_paths.size() && !*ip_option && !*can_option && !*eth_l2_option) {
        try {
            motors = m.get_connected_motors();
        } catch (RuntimeException& e) {
            messages_mismatch = true;
            messages_mismatch_error = e.what();
            m.check_messages_version(Motor::MessagesCheck::NONE);
            motors = m.get_connected_motors();
        }
    } else {
        no_dfu_list = true;
    }

    if (lock_motors) {
        m.lock();
    }

    if (*set_timeout_option) {
        for (auto m : motors) {
            m->set_timeout_ms(timeout_ms);
        }
    }

    if (version) {
        std::cout << "motor_util version: " << RT_VERSION_STRING << std::endl;
    }

    if (!no_list) {
        std::vector<std::shared_ptr<MotorDescription>> motor_list;
        for (auto m : motors) {
            motor_list.emplace_back(m);
        }
        std::vector<std::string> dfu_devices;
        if (!no_dfu_list) {
            dfu_devices = udev_list_dfu();
            if (dfu_devices.size() > 0) {
                for (int i = 0; i < dfu_devices.size(); i++) {
                    motor_list.emplace_back(std::make_unique<DFUDevice>(dfu_devices[i]));
                }
            }
        }

        int name_width = 6;
        int serial_number_width = 15;
        int version_width = 9;
        int path_width = 6;
        int dev_path_width = 5;
        int device_num_width = 8;
        int board_name_width = verbose_list ? 12 : 0;
        int board_rev_width = verbose_list ? 11 : 0;
        int board_num_width = verbose_list ? 11 : 0;
        int config_width = verbose_list ? 7 : 0;
        if (motor_list.size() > 0) {
            for (auto m : motor_list) {
                name_width = std::max(name_width, (int)m->name().size() + 3);
                path_width = std::max(path_width, (int)m->base_path().size() + 3);
                dev_path_width = std::max(dev_path_width, (int)m->dev_path().size());
                version_width = std::max(version_width, (int)(verbose_list ? m->version() : m->short_version()).size() + 3);
                if (verbose_list) {
                    board_name_width = std::max(board_name_width, (int)m->board_name().size() + 3);
                    board_rev_width = std::max(board_rev_width, (int)m->board_rev().size() + 3);
                    board_num_width = std::max(board_num_width, (int)m->board_num().size() + 3);
                    config_width = std::max(config_width, (int)m->config().size() + 3);
                }
            }
        }
        if (list_names || list_path || list_devpath || list_serial_number || list_devnum) {
            if (motor_list.size() > 0) {
                for (auto m : motors) {
                    if (list_names) {
                        std::cout << m->name();
                    } else if (list_path) {
                        std::cout << m->base_path();
                    } else if (list_devpath) {
                        std::cout << m->dev_path();
                    } else if (list_serial_number) {
                        std::cout << m->serial_number();
                    } else if (list_devnum) {
                        std::cout << +m->devnum();
                    }
                    std::cout << std::endl;
                }
            }
        } else {
            std::cout << (motors.size() == 0 ? ANSI_YELLOW : ANSI_GREEN);
            std::cout << motors.size() << " connected motor" << (motors.size() == 1 ? "" : "s");
            std::cout << ANSI_RESET;
            if (dfu_devices.size() > 0) {
                std::cout << ", " << dfu_devices.size() << " connected dfu device" << (dfu_devices.size() == 1 ? "" : "s");
            }
            std::cout << std::endl;
            if (motor_list.size() > 0) {
                std::cout << ANSI_BOLD;
                std::cout << std::setw(dev_path_width) << "Dev" << std::setw(name_width) << "Name"
                          << std::setw(serial_number_width) << " Serial number"
                          << std::setw(version_width) << "Version" << std::setw(path_width) << std::left << "  Path" << std::right << std::setw(device_num_width) << "Devnum";
                if (verbose_list) {
                    std::cout << std::setw(board_name_width) << "Board name"
                              << std::setw(board_rev_width) << "Board rev"
                              << std::setw(board_num_width) << "Board num"
                              << std::setw(config_width) << "Config";
                }
                std::cout << ANSI_RESET << std::endl;
                std::cout << std::setw(dev_path_width + name_width + serial_number_width + version_width + path_width + device_num_width + board_name_width + board_rev_width + board_num_width + config_width) << std::setfill('-') << "" << std::setfill(' ') << std::endl;
                for (auto m : motor_list) {
                    std::cout << std::setw(dev_path_width) << m->dev_path()
                              << std::setw(name_width) << m->name()
                              << std::setw(serial_number_width) << m->serial_number()
                              << std::setw(version_width) << (verbose_list ? m->version() : m->short_version())
                              << std::setw(path_width) << std::left << "  " + m->base_path() << std::right
                              << std::setw(device_num_width) << (int)m->devnum();
                    if (verbose_list) {
                        std::cout << std::setw(board_name_width) << m->board_name()
                                  << std::setw(board_rev_width) << m->board_rev()
                                  << std::setw(board_num_width) << m->board_num()
                                  << std::setw(config_width) << m->config();
                    }
                    std::cout << std::endl;
                }
            }
        }
    }


    if (messages_mismatch) {
        std::cerr << messages_mismatch_error << std::endl;
        return 1;
    }

    if (*run_stats_option && motors.size()) {
        std::cout << "name, max_fast_loop_cycles, max_fast_loop_period, max_main_loop_cycles, max_main_loop_period, " << "mean_fast_loop_cycles, mean_fast_loop_period, mean_main_loop_cycles, mean_main_loop_period" << std::endl;
        for (auto m : motors) {
            auto max_api_val = [run_stats](TextAPIItem a) {
                int out = 0;
                for (int i = 0; i < run_stats; i++) {
                    out = std::max(std::atoi(a.get().c_str()), out);
                }
                return out;
            };
            auto mean_api_val = [run_stats](TextAPIItem a) {
                double out = 0;
                for (int i = 0; i < run_stats; i++) {
                    out += static_cast<double>(std::atoi(a.get().c_str())) / run_stats;
                }
                return out;
            };
            std::cout << m->name() << ", ";
            std::cout << max_api_val((*m)["t_exec_fastloop"]) << ", ";
            std::cout << max_api_val((*m)["t_period_fastloop"]) << ", ";
            std::cout << max_api_val((*m)["t_exec_mainloop"]) << ", ";
            std::cout << max_api_val((*m)["t_period_mainloop"]) << ", ";
            std::cout << mean_api_val((*m)["t_exec_fastloop"]) << ", ";
            std::cout << mean_api_val((*m)["t_period_fastloop"]) << ", ";
            std::cout << mean_api_val((*m)["t_exec_mainloop"]) << ", ";
            std::cout << mean_api_val((*m)["t_period_mainloop"]) << std::endl;
        }
    }

    if (*set && !*trajectory && motors.size()) {
        m.set_commands(std::vector<Command>(motors.size(), command));
        std::cout << ANSI_BOLD << "Writing commands: \n"
                  << m.command_headers() << ANSI_RESET << std::endl
                  << m.commands() << std::endl;
        if (use_cmd_status_req) {
            for (auto& m : motors) {
                m->set_cmd_status_req();
            }
        }
        m.write_saved_commands();
    }

    if (api_mode || (*read_option && *text_read || (*read_option && (read_opts.fastlog || read_opts.fastlog2)))) {
        if (motors.size() != 1) {
            std::cout << "Select one motor to use api mode" << std::endl;
            return 1;
        }
    }

    if (list_api_names && motors.size()) {
        std::vector<std::string> api_names = motors[0]->get_api_options();
        for (auto& api_str : api_names) {
            std::cout << api_str << " ";
        }
        std::cout << std::endl;
    }

    if (*set_api && motors.size()) {
        char c[MAX_API_LONG_DATA_SIZE + 1];
        for (auto& api_str : set_api_data) {
            if (!no_list) {
                std::cout << ANSI_BOLD << api_str << ANSI_RESET << std::endl;
            }
            for (auto motor : m.motors()) {
                auto tstart = std::chrono::steady_clock::now();
                auto nbytes = motor->motor_text()->writeread(api_str.c_str(), api_str.size(), c, MAX_API_LONG_DATA_SIZE);
                auto tend = std::chrono::steady_clock::now();
                if (api_timing) {
                    std::cout << "(" << std::chrono::duration_cast<std::chrono::microseconds>(tend - tstart).count() << " us) ";
                }
                if (no_list) {
                    // a motor that was not asked who it is may not be there at all
                    if (nbytes < 0) {
                        std::cerr << motor->name() << ": api_error" << std::endl;
                    } else {
                        std::cout << std::string_view(c, nbytes);
                    }
                } else {
                    if (nbytes < 0) {
                        std::cout << motor->name() << ": api_error" << std::endl;
                    } else {
                        c[nbytes] = 0;
                        std::cout << motor->name() << ": " << std::string_view(c, nbytes) << std::endl;
                    }
                }
            }
        }
    }

    std::unique_ptr<TrajectoryThread> trajectory_thread;
    if (*trajectory) {
        if (motors.size() == 0) {
            std::cerr << "No motors connected" << std::endl;
            return 1;
        }
        if (*read_option && read_opts.read_write_statistics) {
            std::cerr << "trajectory can't be used with read --read-write-statistics, which sends commands too" << std::endl;
            return 1;
        }
        if (*trajectory_mode_option || !*set || command.mode_desired == ModeDesired::OPEN) {
            command.mode_desired = trajectory_mode;
        }
        try {
            trajectory_prepare(trajectory_opts);
        } catch (const std::runtime_error& e) {
            std::cerr << e.what() << std::endl;
            return 1;
        }
        std::vector<double> offsets(motors.size(), 0);
        if (!trajectory_opts.absolute) {
            auto statuses = m.read();
            for (int i = 0; i < motors.size(); i++) {
                offsets[i] = command.mode_desired == ModeDesired::JOINT_POSITION ? statuses[i].joint_position : statuses[i].motor_position;
            }
        }
        trajectory_thread = std::make_unique<TrajectoryThread>(motors, trajectory_opts, command, offsets, user_space_driver);
        if (!no_list) {
            std::string wave_name;
            for (auto& w : trajectory_wave_map) {
                if (w.second == trajectory_opts.wave) {
                    wave_name = w.first;
                }
            }
            std::cout << ANSI_BOLD << "Trajectory: " << ANSI_RESET << wave_name << ", amplitude " << trajectory_opts.amplitude << ", ";
            if (trajectory_opts.wave == TuningMode::RANDOM) {
                std::cout << trajectory_opts.band_hz[0] << " to " << trajectory_opts.band_hz[1] << " hz in " << trajectory_opts.noise_w.size()
                          << " sines, velocity up to " << trajectory_opts.noise_peak_velocity << ", repeats after " << trajectory_opts.noise_period_s << " s";
            } else {
                std::cout << trajectory_opts.wave_frequency_hz << (trajectory_opts.wave == TuningMode::CHIRP ? " hz/s" : " hz");
            }
            std::cout << ", mode " << MotorManager::mode_name(command.mode_desired)
                      << ", commands at " << trajectory_opts.frequency_hz << " hz, about position:";
            for (int i = 0; i < motors.size(); i++) {
                std::cout << " " << trajectory_opts.bias + offsets[i];
            }
            std::cout << std::endl;
        }
        trajectory_thread->start();
        for (auto& e : trajectory_thread->setup_errors()) {
            std::cerr << "trajectory thread: " << e << std::endl;
        }
    }
    // stops the trajectory, if any, and says how it went
    auto trajectory_finish = [&]() {
        if (!trajectory_thread) {
            return 0;
        }
        trajectory_thread->stop();
        if (!no_list) {
            std::cout << "Trajectory: " << trajectory_thread->count() << " commands in " << trajectory_thread->time_s() << " s, "
                      << trajectory_thread->jitter_errors() << " periods off by more than 10 %, "
                      << trajectory_thread->overruns() << " periods skipped" << std::endl;
        }
        int retval = 0;
        for (int i = 0; i < motors.size(); i++) {
            const uint32_t stale = trajectory_thread->stale()[i], write_failed = trajectory_thread->write_failed()[i];
            if (stale || write_failed) {
                std::cerr << "trajectory: " << motors[i]->name() << ": " << stale << " cycles without a new status, "
                          << write_failed << " commands not written" << std::endl;
            }
            if (write_failed) {
                retval = 1;
            }
        }
        return retval;
    };

    if (api_mode) {
        Keyboard k;
        char data[MAX_API_LONG_DATA_SIZE + 1];
        while (!signal_exit) {
            if (k.new_key()) {
                char c = k.get_char();
                auto tstart = std::chrono::steady_clock::now();
                auto nbytes = m.motors()[0]->motor_text()->writeread(&c, 1, data, MAX_API_LONG_DATA_SIZE);
                auto tend = std::chrono::steady_clock::now();
                if (api_timing && c == '\n') {
                    std::cout << "(" << std::chrono::duration_cast<std::chrono::microseconds>(tend - tstart).count() << " us) ";
                }
                if (nbytes < 0) {
                    std::cout << "api_error : " << nbytes << std::endl;
                } else {
                    data[nbytes] = 0;
                    std::cout << data << std::flush;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }

    if (*gdbserver) {
        if (motors.size() != 1) {
            std::cout << "Select one motor to use gdbserver" << std::endl;
            return 1;
        }
        GDBServer gdb(
            [motor_text = motors[0]->motor_text()](std::string_view s) mutable {
                return motor_text->writeread(std::string(s));
            },
            signal_exit, gdb_port, gdb_verbose);
        gdb.start();
    }

    if (get_log) {
        for (auto& m : m.motors()) {
            std::cout << "Log for motor " << m->name() << std::endl;
            std::cout << m->get_log();
        }
    }

    try {

        if (*read_option) {
            if (m.motors().size() == 0) {
                throw RuntimeException("No motors connected");
            }

            if (read_opts.fastlog) {
                std::cout << m.motors()[0]->get_fast_log();
                return 0;
            }

            if (read_opts.fastlog2) {
                std::cout << m.motors()[0]->get_fast_log2();
                return 0;
            }

            if (*text_read) {
                std::vector<TextAPIItem> log;
                for (auto& s : read_opts.text) {
                    if (s == "log") {
                        // issue a log reset command
                        (*m.motors()[0])["log_reset"].get();

                        // only log
                        log = {(*m.motors()[0])[s]};
                        break;
                    }
                    log.push_back((*m.motors()[0])[s]);
                    std::cout << s;
                    if (&s == &read_opts.text.back()) {
                        std::cout << std::endl;
                    } else {
                        std::cout << ", ";
                    }
                }
                RealtimeThread text_thread(static_cast<uint32_t>(read_opts.frequency_hz), [&]() {
                    for (auto& l : log) {
                        auto tstart = std::chrono::steady_clock::now();
                        auto str = l.get();
                        auto tend = std::chrono::steady_clock::now();
                        if (str != "log end") {
                            if (api_timing) {
                                std::cout << "(" << std::chrono::duration_cast<std::chrono::microseconds>(tend - tstart).count() << " us) ";
                            }
                            std::cout << str;
                            if (*bits_option) {
                                static std::map<TextAPIItem*, Statistics> s;
                                s.insert({&l, read_opts.bits[0]});
                                double range = read_opts.bits[1];
                                s[&l].push(fabs(std::stod(str)));
                                std::cout << ", " << log2(range / 6 / s[&l].get_stddev());
                            }
                            if (&l == &log.back()) {
                                std::cout << std::endl;
                            } else {
                                std::cout << ", ";
                            }
                        }
                    }
                });
                text_thread.run();
                while (!signal_exit) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
                text_thread.done();
            } else {
                if (read_opts.print_reserved) {
                    std::cout << reserved_print_on;
                }
                std::cout << ANSI_BOLD;
                std::vector<double> cpu_frequency_hz(motors.size());
                if (read_opts.statistics || read_opts.read_write_statistics) {
                    std::cout << "host_time_ns period_avg_ns period_std_dev_ns period_min_ns period_max_ns read_time_avg_ns read_time_std_dev_ns read_time_min_ns read_time_max_ns";
                    if (read_opts.read_write_statistics) {
                        std::cout << " avg_hops";
                    }
                } else if (*bits_option) {
                    std::cout << "motor_encoder, output_encoder, iq" << std::endl;
                } else {
                    if (read_opts.host_time) {
                        std::cout << "t_host, ";
                    }
                    if (read_opts.timestamp_in_seconds || read_opts.compute_velocity) {
                        for (int i = 0; i < motors.size(); i++) {
                            if (*timestamp_frequency_option) {
                                cpu_frequency_hz[i] = read_opts.timestamp_frequency_hz;
                            } else {
                                cpu_frequency_hz[i] = motors[i]->get_cpu_frequency();
                            }
                        }
                    }
                    if (read_opts.timestamp_in_seconds) {
                        int length = motors.size();
                        for (int i = 0; i < length; i++) {
                            std::cout << "t_seconds" << i << ", ";
                        }
                    }
                    std::cout << m.status_headers(read_opts.mini, read_opts.print_reserved);
                    if (read_opts.compute_velocity) {
                        for (int i = 0; i < motors.size(); i++) {
                            std::cout << "motor_velocity_computed" << i << ", ";
                        }
                        for (int i = 0; i < motors.size(); i++) {
                            std::cout << "joint_velocity_computed" << i << ", ";
                        }
                    }
                }
                std::cout << ANSI_RESET << std::endl;

                // The statuses are read by a realtime thread: the one of the trajectory,
                // if there is one, or else one for this. They are printed here as they
                // come out of it, so the reads keep their timing when printing is slow.
                std::unique_ptr<ReadThread> read_thread;
                MotorThread* thread = trajectory_thread.get();
                // of the statuses of the thread, every one of this many is printed
                uint32_t every = 1;
                if (thread) {
                    // its frequency is that of the commands
                    if (read_opts.frequency_hz > 0) {
                        every = static_cast<uint32_t>(std::max(1L, std::lround(1e9 / thread->get_period_ns() / read_opts.frequency_hz)));
                    }
                } else {
                    read_thread = std::make_unique<ReadThread>(motors, read_opts, m.commands(), user_space_driver);
                    read_thread->init();
                    thread = read_thread.get();
                    every = read_thread->print_every();
                }
                const auto& stack = thread->cstack();
                // the number, in the stack, of the next status to print: the first new one
                uint32_t next = stack.count() + 1;
                if (read_thread) {
                    const bool plain_read = !(read_opts.poll || read_opts.ppoll || read_opts.aread || read_opts.nonblock || read_opts.read_write_statistics);
                    if (plain_read && read_opts.scheduler != RealtimeThread::DEADLINE) {
                        // The status that init() read is the first line, with no wait for
                        // the thread, and the cycles follow it a period apart.
                        next = stack.count();
                        read_thread->set_start_time(stack.top().time_start);
                    } else {
                        // the first cycle when the thread starts, not a period after
                        read_thread->set_start_time(std::chrono::steady_clock::now() - std::chrono::nanoseconds(read_thread->get_period_ns()));
                    }
                    read_thread->run();
                    for (auto& e : read_thread->setup_errors()) {
                        std::cerr << "read thread: " << e << std::endl;
                    }
                }

                Statistics exec(100), period(100), hops(100 * motors.size());
                bool first = true;
                // statuses were left out before this one: the time since the last is no period
                bool after_gap = false;
                std::chrono::steady_clock::time_point start_time, last_time;
                // data: one cycle of the thread
                auto print = [&](const Data& data) {
                    const std::vector<Status>& status = data.statuses;
                    if (first) {
                        start_time = data.time_start;
                    }

                    if (*bits_option) {
                        static Statistics motor_encoder(read_opts.bits[0]), output_encoder(read_opts.bits[0]), iq(read_opts.bits[0]);
                        static double mcpr = fabs(std::stod((*m.motors()[0])["mcpr"].get()));
                        static double irange = fabs(std::stod((*m.motors()[0])["irange"].get()));
                        motor_encoder.push(status[0].motor_encoder);
                        output_encoder.push(status[0].joint_position);
                        iq.push(status[0].iq);
                        std::cout << log2(mcpr / 6 / motor_encoder.get_stddev()) << ", "
                                  << log2(2 * M_PI / 6 / output_encoder.get_stddev()) << ", "
                                  << log2(irange / 6 / iq.get_stddev()) << std::endl;
                    } else if (read_opts.statistics || read_opts.read_write_statistics) {
                        static int i = 0;
                        i++;
                        // the read and what the options have before it
                        auto last_exec = std::chrono::duration_cast<std::chrono::nanoseconds>(data.read_time - data.time_start).count();
                        auto last_start = std::chrono::duration_cast<std::chrono::nanoseconds>(data.time_start - start_time).count();
                        exec.push(last_exec);
                        if (!first && !after_gap) {
                            period.push(std::chrono::duration_cast<std::chrono::nanoseconds>(data.time_start - last_time).count());
                        }
                        if (i > 100) {
                            i = 0;
                            auto width = 12;
                            std::cout << std::fixed << std::setprecision(0) << std::setw(width) << last_start << std::setw(width) << floor(period.get_mean()) << std::setw(width) << period.get_stddev() << std::setw(width) << period.get_min() << std::setw(width) << period.get_max() << std::setw(width) << floor(exec.get_mean()) << std::setw(width) << exec.get_stddev() << std::setw(width) << exec.get_min() << std::setw(width) << exec.get_max();
                            if (read_opts.read_write_statistics) {
                                std::cout << std::setprecision(3) << std::setw(width) << hops.get_mean();
                            }
                            std::cout << std::endl;
                        }
                        if (read_opts.read_write_statistics) {
                            // The commands of a cycle are written after its read, with
                            // their count: the one before it is the latest that these
                            // statuses can be an answer to.
                            const uint32_t count_before = data.commands[0].host_timestamp - 1;
                            for (auto& s : status) {
                                hops.push(count_before - s.host_timestamp_received);
                            }
                        }
                    } else {
                        std::cout << std::fixed;
                        std::cout << std::setprecision(9);
                        if (read_opts.host_time) {
                            std::cout << std::chrono::duration_cast<std::chrono::nanoseconds>(data.time_start - start_time).count() / 1e9 << ", ";
                        }
                        if (read_opts.timestamp_in_seconds) {
                            static auto last_status = status;
                            static double* t_seconds = new double[status.size()]();
                            for (int i = 0; i < status.size(); i++) {
                                uint32_t dt = status[i].mcu_timestamp - last_status[i].mcu_timestamp;
                                t_seconds[i] += dt / cpu_frequency_hz[i];
                                std::cout << t_seconds[i] << ", ";
                            }
                            last_status = status;
                        }
                        std::cout << std::setprecision(read_opts.precision);
                        if (read_opts.mini) {
                            std::cout << short_status(status);
                        } else {
                            std::cout << status;
                        }
                        if (read_opts.compute_velocity) {
                            static auto last_status = status;
                            for (int i = 0; i < status.size(); i++) {
                                double dt = (status[i].mcu_timestamp - last_status[i].mcu_timestamp) / cpu_frequency_hz[i];
                                double velocity = (status[i].motor_position - last_status[i].motor_position) / dt;
                                std::cout << std::setw(8) << velocity << ", ";
                            }
                            for (int i = 0; i < status.size(); i++) {
                                double dt = (status[i].mcu_timestamp - last_status[i].mcu_timestamp) / cpu_frequency_hz[i];
                                double velocity = (status[i].joint_position - last_status[i].joint_position) / dt;
                                std::cout << std::setw(8) << velocity << ", ";
                            }
                            last_status = status;
                        }
                        std::cout << std::endl;
                    }
                    first = false;
                    after_gap = false;
                    last_time = data.time_start;
                };

                Data data;
                uint32_t seen = 0, not_printed = 0, multipoll_errors = 0;
                // everything that the thread has read since the last time
                auto print_new = [&] {
                    // next is at most one more than the count; by the difference, as the count wraps
                    while (static_cast<int32_t>(stack.count() - next) >= 0) {
                        if (!stack.read(next, data)) {
                            // So far behind that the stack no longer has it: on from the latest.
                            // Counted as printed lines, and seen as if they were read:
                            // the lines stay every that many statuses apart.
                            const uint32_t latest = stack.count();
                            not_printed += (seen + (latest - next) + every - 1) / every - (seen + every - 1) / every;
                            seen += latest - next;
                            next = latest;
                            after_gap = true;
                            continue;
                        }
                        next++;
                        if (seen++ % every == 0) {
                            print(data);
                        }
                    }
                    if (read_thread) {
                        for (; multipoll_errors != read_thread->multipoll_errors(); multipoll_errors++) {
                            std::cerr << "multipoll time out " << read_thread->multipoll_error() << std::endl;
                        }
                    }
                };
                // often enough for a line to be printed soon after it is read, and for ctrl-c
                const auto wait = std::chrono::nanoseconds(std::min<uint32_t>(thread->get_period_ns(), 10 * 1000 * 1000));
                // until the first line, more often: it is there soon after the thread starts
                const auto first_wait = std::min<std::chrono::nanoseconds>(wait, std::chrono::microseconds(200));
                while (!signal_exit && !thread->failed()) {
                    print_new();
                    std::this_thread::sleep_for(seen ? wait : first_wait);
                }
                if (read_thread) {
                    read_thread->done();
                }
                // what was read up to the end
                print_new();
                if (not_printed) {
                    std::cerr << "read: " << not_printed << " statuses not printed, they came faster than they were printed" << std::endl;
                }
                thread->rethrow_exception();
            }
        }

    } catch (std::exception& e) {
        std::cerr << e.what() << std::endl;
    }

    if (trajectory_thread && !*read_option && !api_mode && !*gdbserver) {
        while (!signal_exit) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
    return trajectory_finish();
}

int main(int argc, char** argv) {
    try {
        return _main(argc, argv);
    } catch (const RuntimeException& e) {
        std::cerr << "Caught RuntimeException" << std::endl;
        std::cerr << " what(): " << e.what() << std::endl;
        std::cerr << e.location_print() << std::endl;
        return 1;
    } catch (const std::exception& e) {
        int status;
        std::cerr << "Caught exception of type " << abi::__cxa_demangle(typeid(e).name(), NULL, NULL, &status) << std::endl;
        std::cerr << "  what():  " << e.what() << std::endl;
        return 1;
    }
}
