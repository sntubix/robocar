/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#pragma once

#include <quiche.h>

#include <string>
#include <vector>
#include <unordered_map>
#include <functional>
#include <mutex>
#include <deque>

namespace robocar::tod
{
    class SockAddr
    {
    public:
        SockAddr() = default;

        struct sockaddr* ptr() { return reinterpret_cast<struct sockaddr*>(&_addr); }
        const struct sockaddr* ptr() const { return reinterpret_cast<const struct sockaddr*>(&_addr); }

        socklen_t len() const { return _len; }
        socklen_t* len_ptr() { return &_len; }
        void set_len(socklen_t len) { _len = len; }

        static constexpr socklen_t capacity() { return sizeof(struct sockaddr_storage); }

    private:
        struct sockaddr_storage _addr = {};
        socklen_t _len = 0;
    };

    struct QuicStats
    {
        bool connected = false;
        uint64_t delivery_rate = 0; // bytes per second
        uint64_t rtt = 0; // ns
    };

    class QuicServer
    {
    public:
        QuicServer(const std::string& cert_path, const std::string& key_path,
                   int port, const std::string& proto);
        ~QuicServer();

        QuicServer(const QuicServer&) = delete;
        QuicServer& operator=(const QuicServer&) = delete;

        QuicStats stats();
        bool add_streams(uint64_t type, bool uni, size_t count);
        bool send(uint64_t type, const std::vector<uint8_t>& payload);
        void set_recv_callback(std::function<void(uint64_t, std::vector<uint8_t>)> callback);
        void spin_once();

    private:
        // UDP
        static constexpr size_t BUF_SIZE = 65535;
        static constexpr size_t INITIAL_DATAGRAM_SIZE = 1200;
        static constexpr size_t MAX_DATAGRAM_SIZE = 1400;
        // protocol
        static constexpr uint8_t STX = 0x02;
        static constexpr uint8_t ETX = 0x03;
        static constexpr size_t HEADER_SIZE = 2 * sizeof(uint64_t);
        static constexpr uint64_t MAX_PAYLOAD_LEN = 1 * 1024 * 1024;
        static constexpr uint64_t MAX_MSG_LEN = sizeof(STX) + HEADER_SIZE + MAX_PAYLOAD_LEN + sizeof(ETX);
        // token
        static constexpr size_t TOKEN_KEY_SIZE = 32;
        static constexpr size_t TOKEN_MAC_SIZE = 32;
        static constexpr size_t TOKEN_TS_SIZE = sizeof(uint64_t);
        static constexpr uint64_t TOKEN_LIFETIME_S = 10;
        // quiche
        static constexpr size_t CONN_ID_LEN = 16;
        static constexpr size_t MAX_STREAMS = 16;
        static constexpr uint64_t STREAM_WINDOW = 2 * MAX_MSG_LEN;
        static constexpr uint64_t CONN_WINDOW = STREAM_WINDOW * 2 * MAX_STREAMS;

        // socket
        int _sock = -1;
        int _wake_fd = -1;
        uint8_t _buf[BUF_SIZE];
        size_t _buf_len = BUF_SIZE;
        SockAddr _local_addr;

        // quiche
        std::vector<uint8_t> _token_key;
        quiche_config* _config = nullptr;
        quiche_conn* _conn = nullptr;
        std::function<void(uint64_t, const std::vector<uint8_t>&)> _on_data;
        std::mutex _m_sb;

        // streams
        static constexpr uint64_t FIRST_U_STREAM = 3;
        static constexpr uint64_t FIRST_B_STREAM = 1;
        uint64_t _next_u_stream = FIRST_U_STREAM;
        uint64_t _next_b_stream = FIRST_B_STREAM;
        std::unordered_map<uint64_t, std::vector<uint64_t>> _streams;

        // buffers
        std::unordered_map<uint64_t, std::vector<uint8_t>> _send_buffers;
        std::unordered_map<uint64_t, std::vector<uint8_t>> _recv_buffers;

        // stats
        std::mutex _m_stats;
        QuicStats _stats;

        std::vector<uint8_t> token_mac(const std::vector<uint8_t>& key,
                                       uint64_t ts, const SockAddr& peer,
                                       const std::vector<uint8_t>& odcid,
                                       const std::vector<uint8_t>& scid);
        std::vector<uint8_t> generate_token(const SockAddr& peer,
                                            const std::vector<uint8_t>& odcid,
                                            const std::vector<uint8_t>& scid);
        std::vector<uint8_t> validate_token(const SockAddr& peer,
                                            const std::vector<uint8_t>& token,
                                            const std::vector<uint8_t>& dcid);

        int poll(int timeout);
        void new_connection(size_t nb_recv, const SockAddr& peer_addr);
        void recv(size_t nb_recv, SockAddr& peer_addr);
        void flush_sb();
        void flush_egress();
        void update_stats();
    };
}