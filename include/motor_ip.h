#pragma once

#include "motor.h"

#include <netdb.h>
#include "protocol_parser.h"
#include <thread>
#include <atomic>
#include <condition_variable>

namespace obot {

class UDPFile : public TextFile {
 public:
    /*
    * [ Start bytes (2) ] = {0xCA, 0xFE}
    * [ Frame ID (1) ]
    * [ Payload Length (1) ]
    * [ Payload (n) ]
    * [ CRC (2) ]
    */
    struct ObotPacket {
        ObotPacket() :
            start_bytes{0xCA, 0xFE} {}
        uint8_t start_bytes[2];
        uint8_t frame_id;
        uint8_t length;
        uint8_t data[1024];
    };
    UDPFile(figure::ProtocolParser& parser) :
        parser_(parser) {
        // not for the statuses: see set_api_mode()
        control_packets_ = false;
        // flush() asks the motor, which is no way to start an exchange
        flush_after_lock_ = false;
        register_parser_callbacks();
    }
    int poll();
    virtual void flush();
    virtual ssize_t read(char* /* data */, unsigned int /* length */, bool write_read = false);
    virtual ssize_t write(const char* /* data */, unsigned int /* length */, bool write_read = false);
    virtual ssize_t writeread(const char* /* *data_out */, unsigned int /* length_out */, char* /* data_in */, unsigned int /* length_in */);

    void set_api_mode() {
        control_packets_ = true;
        waits_for_late_answer_ = true;
    }
    // The lock of the MotorIP, for both of its files: a motor answers one request at a
    // time, of the text api or for its status.
    void set_lock(NamedLock* lock) { exchange_lock_ = lock; }
    uint8_t send_frame_id_ = 1; // command
    uint8_t recv_frame_id_ = 2; // status
    uint8_t send_recv_frame_id_ = 3; // command_status
    int fd_;
    int timeout_ms_ = 50;

    void register_parser_callbacks() {
        parser_.registerCallback(recv_frame_id_, [this](const uint8_t* buf, uint16_t len) { this->rx_callback(buf, len); });
        parser_.registerCallback(send_recv_frame_id_, [this](const uint8_t* buf, uint16_t len) { this->rx_callback(buf, len); });
    }
    void rx_callback(const uint8_t*, uint16_t);
    sockaddr_in addr_ = {};
    // when the kernel got the packet that rx_callback() is called with
    const int64_t* received_ns_ = nullptr;

 protected:
    virtual ssize_t write_packet(const char* data, unsigned int length) override {
        // the motor answers this: read_packet() does not ask
        read_asks_ = false;
        return send_packet(data, length, true);
    }
    virtual ssize_t read_packet(char* data, unsigned int length, unsigned int more_timeout_ms, bool continued) override;

 private:
    ssize_t send_packet(const char* data, unsigned int length, bool write_read);
    figure::ProtocolParser& parser_;
    // What has come before a request is no answer to it.
    void discard_answers();
    std::condition_variable rx_data_cv_;
    std::mutex rx_data_cv_m_; // protects the members down to request_ns_
    uint8_t rx_buf_[1024];
    size_t rx_len_ = 0;
    bool rx_received_ = false;
    bool timed_out_ = false;
    int64_t request_ns_ = 0; // when the last request was sent, CLOCK_REALTIME
    // after a timeout, the next request waits for the late answer before it is sent
    bool waits_for_late_answer_ = false;
    // read_packet() first asks the motor for the packet
    bool read_asks_ = true;
};

class MotorIP : public Motor {
 public:
    // identify: ask the motor who it is, which is also how it is found to be connected.
    // Without, nothing is sent to it here, its description is empty but for the address
    // (see Motor::identified()) and it counts as connected whether it is there or not.
    MotorIP(std::string address, std::string ip_alias = "", bool identify = true) :
        realtime_communication_(parser_) {

        int n = address.find(":");
        if (n == std::string::npos) {
            ip_ = address;
            port_ = "7770";
        } else {
            ip_ = address.substr(0, n);
            port_ = address.substr(n + 1, -1);
            if (!port_.size()) {
                port_ = "7770";
            }
        }

        ip_alias_ = ip_alias;

        motor_txt_ = std::move(std::unique_ptr<UDPFile>(new UDPFile(parser_)));
        UDPFile* motor_txt = static_cast<UDPFile*>(motor_txt_.get());
        motor_txt->send_recv_frame_id_ = 4;
        motor_txt->recv_frame_id_ = 5;
        motor_txt->send_frame_id_ = 4;
        motor_txt->register_parser_callbacks();
        realtime_communication_.register_parser_callbacks();
        open();
        motor_txt->fd_ = fd_;
        motor_txt->set_lock(communication_lock_.get());
        motor_txt->addr_ = addr_;
        motor_txt->received_ns_ = &rx_received_ns_;
        motor_txt->set_api_mode();
        realtime_communication_.fd_ = fd_;
        realtime_communication_.addr_ = addr_;
        realtime_communication_.received_ns_ = &rx_received_ns_;
        realtime_communication_.set_lock(communication_lock_.get());
        rx_thread_ = std::thread([this] { this->rx_data(); });
        connected_ = connect(identify);
    }
    virtual ~MotorIP();

    virtual void set_timeout_ms(int timeout_ms) override;
    void open();
    bool connect(bool identify = true);
    bool connected() const { return connected_; }

    std::string ip() const { return ip_; }
    uint32_t port() const { return std::atol(port_.c_str()); }
    virtual ssize_t read() override;
    virtual ssize_t write() override;

    void rx_data();

    std::string port_;
    std::string ip_;
    std::string ip_alias_;
    std::string addrstr_;
    sockaddr_in addr_ = {};
    char hostname_[64];

 private:
    static const int kProtocolOverheadBytes = 6;
    UDPFile::ObotPacket read_buffer_;
    UDPFile::ObotPacket write_buffer_;

    const static uint32_t RX_BUFFER_SIZE = 2048;
    uint8_t rx_buffer_[RX_BUFFER_SIZE];
    uint8_t rx_lin_buffer_[RX_BUFFER_SIZE];
    figure::ProtocolParser parser_{rx_buffer_, RX_BUFFER_SIZE};
    std::atomic<uint32_t> current_read_idx_{0};
    int64_t rx_received_ns_ = 0; // of the thread that reads the socket
    std::thread rx_thread_;
    std::atomic<bool> terminate_{false};
    bool connected_ = false;
    UDPFile realtime_communication_; // relies on parser_
    // lock file to prevent multiple instances from using the same port
    std::unique_ptr<NamedLock> communication_lock_;
};

}; // namespace obot
