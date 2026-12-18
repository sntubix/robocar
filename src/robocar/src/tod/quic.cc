/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#include "robocar/tod/quic.hpp"

#include <chrono>
#include <system_error>
#include <unistd.h>
#include <cstring>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/poll.h>
#include <sys/eventfd.h>
#include <sys/random.h>

#include <openssl/hmac.h>

using namespace robocar::tod;

static uint64_t now_seconds()
{
    using namespace std::chrono;
    return static_cast<uint64_t>(
        duration_cast<seconds>(system_clock::now().time_since_epoch()).count());
}

std::vector<uint8_t> QuicServer::token_mac(const std::vector<uint8_t>& key,
                                           uint64_t ts, const SockAddr& peer,
                                           const std::vector<uint8_t>& odcid,
                                           const std::vector<uint8_t>& scid)
{
    // check IPv4
    if (peer.ptr()->sa_family != AF_INET)
    {
        return {};
    }

    // check original DCID and new SCID lengths
    if ((odcid.size() > QUICHE_MAX_CONN_ID_LEN) || (scid.size() > QUICHE_MAX_CONN_ID_LEN))
    {
        return {};
    }
    if ((odcid.size() > 255) || (scid.size() > 255))
    {
        return {};
    }

    // peer socket address
    auto* peer_sa = reinterpret_cast<const sockaddr_in*>(peer.ptr());

    constexpr size_t TS_SIZE = sizeof(ts);
    constexpr size_t IP_SIZE = sizeof(peer_sa->sin_addr.s_addr);
    constexpr size_t PORT_SIZE = sizeof(peer_sa->sin_port);
    const size_t DATA_SIZE = (
        TS_SIZE
        + IP_SIZE
        + PORT_SIZE
        + 1
        + odcid.size()
        + 1
        + scid.size()
    );

    std::vector<uint8_t> data;
    data.reserve(DATA_SIZE);

    // add timestamp
    const auto ts_b = reinterpret_cast<const uint8_t*>(&ts);
    data.insert(data.end(), ts_b, ts_b + TS_SIZE);

    // add IP
    const auto ip_b = reinterpret_cast<const uint8_t*>(&peer_sa->sin_addr.s_addr);
    data.insert(data.end(), ip_b, ip_b + IP_SIZE);

    // add port
    const auto port_b = reinterpret_cast<const uint8_t*>(&peer_sa->sin_port);
    data.insert(data.end(), port_b, port_b + PORT_SIZE);

    // add original DCID length
    data.push_back(static_cast<uint8_t>(odcid.size()));

    // add original DCID
    data.insert(data.end(), odcid.begin(), odcid.end());

    // add new SCID length
    data.push_back(static_cast<uint8_t>(scid.size()));

    // add new SCID
    data.insert(data.end(), scid.begin(), scid.end());

    // compute MAC
    unsigned int mac_len = TOKEN_MAC_SIZE;
    uint8_t mac[TOKEN_MAC_SIZE];
    if (HMAC(EVP_sha256(), key.data(), key.size(), data.data(), data.size(), mac, &mac_len) == nullptr)
    {
        return {};
    }
    if (mac_len != TOKEN_MAC_SIZE)
    {
        return {};
    }

    return std::vector<uint8_t>(mac, mac + TOKEN_MAC_SIZE);
}

std::vector<uint8_t> QuicServer::generate_token(const SockAddr& peer,
                                                const std::vector<uint8_t>& odcid,
                                                const std::vector<uint8_t>& scid)
{
    // check original DCID and new SCID lengths
    if ((odcid.size() > QUICHE_MAX_CONN_ID_LEN) || (scid.size() > QUICHE_MAX_CONN_ID_LEN))
    {
        return {};
    }
    if ((odcid.size() > 255) || (scid.size() > 255))
    {
        return {};
    }

    // compute MAC
    uint64_t ts = now_seconds();
    auto mac = token_mac(_token_key, ts, peer, odcid, scid);
    if (mac.empty())
    {
        return {};
    }

    const size_t token_size = (
        TOKEN_TS_SIZE
        + 1 + odcid.size()
        + 1 + scid.size()
        + mac.size()
    );

    std::vector<uint8_t> token;
    token.reserve(token_size);

    // add timestamp
    const auto ts_b = reinterpret_cast<const uint8_t*>(&ts);
    token.insert(token.end(), ts_b, ts_b + TOKEN_TS_SIZE);

    // add original DCID length and original DCID
    token.push_back(static_cast<uint8_t>(odcid.size()));
    token.insert(token.end(), odcid.begin(), odcid.end());

    // add new SCID length and new SCID
    token.push_back(static_cast<uint8_t>(scid.size()));
    token.insert(token.end(), scid.begin(), scid.end());

    // add MAC
    token.insert(token.end(), mac.begin(), mac.end());

    return token;
}

std::vector<uint8_t> QuicServer::validate_token(const SockAddr& peer,
                                                const std::vector<uint8_t>& token,
                                                const std::vector<uint8_t>& dcid)
{
    // check partial token length
    if (token.size() < (TOKEN_TS_SIZE + 1))
    {
        return {};
    }

    // check token expiry
    uint64_t t_ts;
    memcpy(&t_ts, token.data(), TOKEN_TS_SIZE);
    uint64_t now = now_seconds();
    if ((t_ts > now) || ((now - t_ts) > TOKEN_LIFETIME_S))
    {
        return {};
    }

    // retrieve original DCID length
    size_t n = TOKEN_TS_SIZE;
    const size_t t_odcid_len = token[n];
    if (t_odcid_len > QUICHE_MAX_CONN_ID_LEN)
    {
        return {};
    }
    n++;

    // check DCID and SCID length bytes present
    if (token.size() < (n + t_odcid_len + 1))
    {
        return {};
    }

    // retrieve original DCID
    const auto t_odcid = std::vector<uint8_t>(token.begin() + n, token.begin() + n + t_odcid_len);
    n += t_odcid_len;

    // retrieve server issued SCID length
    const size_t t_scid_len = token[n];
    n++;

    // check exact token length
    if (token.size() != (n + t_scid_len + TOKEN_MAC_SIZE))
    {
        return {};
    }

    // retrieve server issued SCID
    const auto t_scid = std::vector<uint8_t>(token.begin() + n, token.begin() + n + t_scid_len);
    n += t_scid_len;

    // check server issued SCID against DCID
    if (t_scid.size() != dcid.size())
    {
        return {};
    }
    if (CRYPTO_memcmp(t_scid.data(), dcid.data(), t_scid.size()) != 0)
    {
        return {};
    }

    // retrieve and check MAC
    const auto t_mac = std::vector<uint8_t>(token.begin() + n, token.begin() + n + TOKEN_MAC_SIZE);
    auto mac = token_mac(_token_key, t_ts, peer, t_odcid, t_scid);
    if ((t_mac.size() != TOKEN_MAC_SIZE) || (mac.size() != TOKEN_MAC_SIZE))
    {
        return {};
    }
    if (CRYPTO_memcmp(t_mac.data(), mac.data(), TOKEN_MAC_SIZE) != 0)
    {
        return {};
    }

    return t_odcid;
}

QuicServer::QuicServer(const std::string &cert_path, const std::string &key_path,
                       int port, const std::string &proto)
{
    // generate token key
    uint8_t token_key[TOKEN_KEY_SIZE];
    if (getrandom(token_key, TOKEN_KEY_SIZE, 0) != static_cast<ssize_t>(TOKEN_KEY_SIZE))
    {
        throw std::system_error(errno, std::system_category(), "getrandom");
    }
    _token_key = std::vector(token_key, token_key + TOKEN_KEY_SIZE);

    // init UDP socket
    _sock = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    if (_sock < 0)
    {
        throw std::system_error(errno, std::system_category(), "socket");
    }

    // bind socket
    struct sockaddr_in bind_addr{};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_addr.s_addr = INADDR_ANY;
    bind_addr.sin_port = htons(static_cast<uint16_t>(port));

    if (bind(_sock, reinterpret_cast<struct sockaddr*>(&bind_addr), sizeof(bind_addr)) < 0)
    {
        throw std::system_error(errno, std::system_category(), "bind");
    }
    memcpy(_local_addr.ptr(), &bind_addr, sizeof(bind_addr));
    _local_addr.set_len(sizeof(bind_addr));

    // init poll wake
    _wake_fd = eventfd(0, EFD_NONBLOCK);
    if (_wake_fd < 0)
    {
        throw std::system_error(errno, std::system_category(), "eventfd");
    }

    // init proto
    std::string alpn_proto;
    alpn_proto.push_back(static_cast<char>(proto.size()));
    alpn_proto += proto;

    // init config
    _config = quiche_config_new(QUICHE_PROTOCOL_VERSION);
    if (!_config)
    {
        throw std::runtime_error("failed to create quiche config");
    }
    quiche_config_set_application_protos(_config, reinterpret_cast<const uint8_t*>(alpn_proto.data()), alpn_proto.size());
    quiche_config_set_max_idle_timeout(_config, 5000);
    quiche_config_set_max_recv_udp_payload_size(_config, MAX_DATAGRAM_SIZE);
    quiche_config_set_max_send_udp_payload_size(_config, MAX_DATAGRAM_SIZE);
    quiche_config_set_initial_max_data(_config, CONN_WINDOW);
    quiche_config_set_initial_max_stream_data_bidi_local(_config, STREAM_WINDOW);
    quiche_config_set_initial_max_stream_data_bidi_remote(_config, STREAM_WINDOW);
    quiche_config_set_initial_max_stream_data_uni(_config, STREAM_WINDOW);
    quiche_config_set_initial_max_streams_bidi(_config, MAX_STREAMS);
    quiche_config_set_initial_max_streams_uni(_config, MAX_STREAMS);
    quiche_config_set_cc_algorithm(_config, QUICHE_CC_BBR2_GCONGESTION);

    // certificate
    if (quiche_config_load_cert_chain_from_pem_file(_config, cert_path.c_str()) < 0)
    {
        throw std::runtime_error("failed to load cert chain from " + cert_path);
    }
    if (quiche_config_load_priv_key_from_pem_file(_config, key_path.c_str()) < 0)
    {
        throw std::runtime_error("failed to load private key from " + key_path);
    }

    fprintf(stdout, "listening on UDP port %d (QUIC)\n", port);
}

QuicServer::~QuicServer()
{
    if (_conn)
    {
        quiche_conn_free(_conn);
    }
    if (_config)
    {
        quiche_config_free(_config);
    }
    if (_sock >= 0)
    {
        close(_sock);
    }
    if (_wake_fd >= 0)
    {
        close(_wake_fd);
    }
}

QuicStats QuicServer::stats()
{
    auto lock = std::lock_guard<std::mutex>(_m_stats);
    return _stats;
}

bool QuicServer::add_streams(uint64_t type, bool uni, size_t count)
{
    auto lock = std::lock_guard<std::mutex>(_m_sb);

    if (_streams.count(type) > 0)
    {
        fprintf(stderr, "add_streams failed, stream type %lu already exists\n", type);
        return false;
    }

    if (count < 1)
    {
        fprintf(stderr, "add_streams failed, stream count must be > 0\n");
        return false;
    }

    const size_t nb_streams = uni ? (_next_u_stream - FIRST_U_STREAM) / 4
                                  : (_next_b_stream - FIRST_B_STREAM) / 4;
    if (count > MAX_STREAMS - nb_streams)
    {
        fprintf(stderr, "add_streams failed, %s pool exhausted (%zu created, %zu requested, max %zu)\n",
                uni ? "uni" : "bidi", nb_streams, count, MAX_STREAMS);
        return false;
    }

    std::vector<uint64_t> stream_ids;
    stream_ids.reserve(count);
    for (size_t i = 0; i < count; i++)
    {
        if (uni)
        {
            stream_ids.push_back(_next_u_stream);
            _next_u_stream += 4;
        }
        else
        {
            stream_ids.push_back(_next_b_stream);
            _next_b_stream += 4;
        }
    }
    _streams.insert({type, std::move(stream_ids)});

    return true;
}

bool QuicServer::send(uint64_t type, const std::vector<uint8_t>& payload)
{
    // init payload
    auto q_payload = std::vector<uint8_t>();
    q_payload.reserve(sizeof(STX) + sizeof(type) + sizeof(payload.size()) + payload.size() + sizeof(ETX));

    // add STX
    q_payload.push_back(STX);

    // add payload type
    const auto payload_type = htole64(type);
    const auto payload_type_b = reinterpret_cast<const uint8_t*>(&payload_type);
    q_payload.insert(q_payload.end(), payload_type_b, payload_type_b + sizeof(payload_type));

    // add payload length
    const auto payload_size = htole64(payload.size());
    const auto payload_size_b = reinterpret_cast<const uint8_t*>(&payload_size);
    q_payload.insert(q_payload.end(), payload_size_b, payload_size_b + sizeof(payload_size));

    // add payload
    q_payload.insert(q_payload.end(), payload.begin(), payload.end());

    // add ETX
    q_payload.push_back(ETX);

    // push to a free send buffer or drop if none are available
    bool queued = false;
    {
        auto lock = std::lock_guard<std::mutex>(_m_sb);

        // check stream type
        if (_streams.count(type) < 1)
        {
            return false;
        }

        // find a free send buffer
        for (auto& stream_id : _streams[type])
        {
            if (_send_buffers[stream_id].empty())
            {
                _send_buffers[stream_id] = std::move(q_payload);
                queued = true;
                break;
            }
        }
    }

    if (queued)
    {
        // wake poll loop
        uint64_t wake = 1;
        auto ret = write(_wake_fd, &wake, sizeof(wake));
        (void)ret;

        return true;
    }

    return false;
}

void QuicServer::set_recv_callback(std::function<void(uint64_t, std::vector<uint8_t>)> callback)
{
    _on_data = std::move(callback);
}

void QuicServer::spin_once()
{
    // process all pending UDP datagrams
    while (true)
    {
        flush_sb();
        flush_egress();

        // get QUIC event timeout
        uint64_t q_timeout = 100;
        if (_conn)
        {
            q_timeout = quiche_conn_timeout_as_millis(_conn);
        }

        // poll UDP socket
        auto poll_ret = poll(q_timeout);

        // QUIC timeout
        if (_conn && ((poll_ret == 0) || (q_timeout == 0)))
        {
            quiche_conn_on_timeout(_conn);
            flush_egress();
        }
        // no data
        if (poll_ret < 1)
        {
            break;
        }

        // receive UDP packet
        auto peer_addr = SockAddr();
        peer_addr.set_len(peer_addr.capacity());
        ssize_t nb_recv = recvfrom(_sock, _buf, _buf_len, 0, peer_addr.ptr(), peer_addr.len_ptr());
        if (nb_recv < 0)
        {
            if (errno == EAGAIN || errno == EWOULDBLOCK)
            {
                break;
            }
            perror("recvfrom");
            continue;
        }

        // new QUIC connection
        if (!_conn)
        {
            new_connection(nb_recv, peer_addr);
        }

        // recv QUIC packet
        recv(nb_recv, peer_addr);
    }

    // check QUIC connection
    if (_conn)
    {
        if (quiche_conn_is_closed(_conn))
        {
            // clear buffers and remote streams
            _recv_buffers.clear();
            {
                auto lock = std::lock_guard<std::mutex>(_m_sb);

                _send_buffers.clear();

                for (auto& [_, stream_ids] : _streams)
                {
                    for (auto stream_id = stream_ids.begin(); stream_id != stream_ids.end();)
                    {
                        if ((*stream_id & 0x1) == 0)
                        {
                            stream_id = stream_ids.erase(stream_id);
                        }
                        else
                        {
                            ++stream_id;
                        }
                    }
                }
            }

            // clear connection
            quiche_conn_free(_conn);
            _conn = nullptr;

            fprintf(stderr, "quiche_conn_is_closed\n");
        }
    }

    // update QUIC connection stats
    update_stats();
}

int QuicServer::poll(int timeout)
{
    struct pollfd poll_fds[2];
    poll_fds[0] = {_sock, POLLIN, 0};
    poll_fds[1] = {_wake_fd, POLLIN, 0};
    int poll_ret = ::poll(poll_fds, 2, timeout);

    // error
    if (poll_ret < 0)
    {
        perror("poll");
        return -2;
    }

    // wake
    if (poll_fds[1].revents & POLLIN)
    {
        uint64_t val;
        auto ret = read(_wake_fd, &val, sizeof(val));
    }

    // data
    if (poll_fds[0].revents & POLLIN)
    {
        return 1;
    }

    // return timeout or wake
    return (poll_ret == 0) ? 0 : -1;
}

void QuicServer::new_connection(size_t nb_recv, const SockAddr& peer_addr)
{
    // check buffer
    if (nb_recv > _buf_len)
    {
        return;
    }

    uint8_t type = 0;
    uint32_t version = 0;

    uint8_t scid[QUICHE_MAX_CONN_ID_LEN];
    size_t scid_len = sizeof(scid);

    uint8_t dcid[QUICHE_MAX_CONN_ID_LEN];
    size_t dcid_len = sizeof(dcid);

    uint8_t token[128];
    size_t token_len = sizeof(token);

    // extract info from packet
    int rc = quiche_header_info(_buf, nb_recv, CONN_ID_LEN,
                                &version, &type, scid, &scid_len, dcid,
                                &dcid_len, token, &token_len);
    if (rc < 0)
    {
        fprintf(stderr, "quiche_header_info failed: %d (dropping)\n", rc);
        return;
    }

    // check initial size
    if (nb_recv < INITIAL_DATAGRAM_SIZE)
    {
        return;
    }

    // check initial type
    if (type != 1)
    {
        return;
    }

    // negociate version
    if (!quiche_version_is_supported(version))
    {
        uint8_t payload[MAX_DATAGRAM_SIZE];
        ssize_t written = quiche_negotiate_version(scid, scid_len, dcid, dcid_len, payload, sizeof(payload));

        if (written > 0)
        {
            sendto(_sock, payload, written, 0, peer_addr.ptr(), peer_addr.len());
        }

        return;
    }

    // stateless retry
    if (token_len == 0)
    {
        // generate new server SCID
        uint8_t new_scid[CONN_ID_LEN];
        if (getrandom(new_scid, sizeof(new_scid), 0) != static_cast<ssize_t>(sizeof(new_scid)))
        {
            return;
        }

        // generate new token
        auto new_token = generate_token(peer_addr,
                                        std::vector<uint8_t>(dcid, dcid + dcid_len),
                                        std::vector<uint8_t>(new_scid, new_scid + sizeof(new_scid)));
        if (new_token.empty())
        {
            return;
        }

        // write retry packet
        uint8_t payload[MAX_DATAGRAM_SIZE];
        ssize_t written = quiche_retry(scid, scid_len, dcid, dcid_len,
                                       new_scid, sizeof(new_scid),
                                       new_token.data(), new_token.size(), version, payload, sizeof(payload));
        if (written > 0)
        {
            sendto(_sock, payload, written, 0, peer_addr.ptr(), peer_addr.len());
        }

        return;
    }

    // validate token
    std::vector<uint8_t> odcid = validate_token(peer_addr,
                                                std::vector<uint8_t>(token, token + token_len),
                                                std::vector<uint8_t>(dcid, dcid + dcid_len));
    if (odcid.empty())
    {
        return;
    }

    // accept connection
    _conn = quiche_accept(dcid, dcid_len, odcid.data(), odcid.size(),
                          _local_addr.ptr(), _local_addr.len(),
                          peer_addr.ptr(), peer_addr.len(), _config);
    if (_conn)
    {
        fprintf(stderr, "accepting new connection, client_scid=");
        for (size_t i = 0; i < scid_len; i++)
        {
            fprintf(stderr, "%02x", scid[i]);
        }
        fprintf(stderr, "\n");
    }
}

void QuicServer::recv(size_t nb_recv, SockAddr& peer_addr)
{
    // check buffer
    if (nb_recv > _buf_len)
    {
        return;
    }

    // check connection
    if (!_conn)
    {
        return;
    }

    // receive QUIC packets
    const quiche_recv_info recv_info = {
        peer_addr.ptr(), peer_addr.len(), _local_addr.ptr(), _local_addr.len()
    };
    ssize_t done = quiche_conn_recv(_conn, _buf, nb_recv, &recv_info);
    if (done < 0)
    {
        fprintf(stderr, "quiche_conn_recv failed: %zd\n", done);
        return;
    }

    // check connection handshake
    if (!quiche_conn_is_established(_conn))
    {
        return;
    }

    // retrieve QUIC stream data
    quiche_stream_iter* readable = quiche_conn_readable(_conn);
    if (readable)
    {
        uint64_t stream_id = 0;

        while (quiche_stream_iter_next(readable, &stream_id))
        {
            bool fin = false;
            uint64_t err = 0;
            ssize_t recv_len = 0;

            do
            {
                recv_len = quiche_conn_stream_recv(_conn, stream_id, _buf, _buf_len, &fin, &err);

                if (recv_len > 0)
                {
                    auto& recv_buf = _recv_buffers[stream_id];
                    recv_buf.insert(recv_buf.end(), _buf, _buf + recv_len);

                    // process as many complete messages as are buffered
                    while (true)
                    {
                        // find the next STX
                        if (!recv_buf.empty() && recv_buf[0] != STX)
                        {
                            auto it = std::find(recv_buf.begin() + 1, recv_buf.end(), STX);
                            recv_buf.erase(recv_buf.begin(), it);
                        }
                        // wait for the header
                        if (recv_buf.size() < sizeof(STX) + HEADER_SIZE)
                        {
                            break;
                        }

                        // unpack payload type and length
                        uint64_t type_le = 0;
                        uint64_t len_le = 0;
                        memcpy(&type_le, recv_buf.data() + sizeof(STX), sizeof(type_le));
                        memcpy(&len_le, recv_buf.data() + sizeof(STX) + sizeof(type_le), sizeof(len_le));

                        const uint64_t payload_type = le64toh(type_le);
                        const uint64_t payload_len = le64toh(len_le);

                        // check message length and skip STX accordingly
                        if (payload_len > MAX_PAYLOAD_LEN)
                        {
                            recv_buf.erase(recv_buf.begin(), recv_buf.begin() + sizeof(STX));
                            continue;
                        }

                        // check if all data arrived
                        const size_t msg_len = sizeof(STX) + HEADER_SIZE + payload_len + sizeof(ETX);
                        if (recv_buf.size() < msg_len)
                        {
                            break;
                        }

                        // check ETX and skip STX accordingly
                        if (recv_buf[msg_len - 1] != ETX)
                        {
                            recv_buf.erase(recv_buf.begin(), recv_buf.begin() + sizeof(STX));
                            continue;
                        }

                        // update streams
                        {
                            auto lock = std::lock_guard<std::mutex>(_m_sb);

                            if ((_streams.count(payload_type) < 1) && (_streams.size() < (2 * MAX_STREAMS)))
                            {
                                _streams.insert({payload_type, std::vector<uint64_t>{stream_id}});
                            }
                        }

                        // unpack payload
                        std::vector<uint8_t> payload(recv_buf.begin() + sizeof(STX) + HEADER_SIZE,
                                                     recv_buf.begin() + sizeof(STX) + HEADER_SIZE + payload_len);
                        recv_buf.erase(recv_buf.begin(), recv_buf.begin() + msg_len);

                        if (_on_data)
                        {
                            _on_data(payload_type, payload);
                        }
                    }
                }
            }
            while (recv_len > 0);
        }

        quiche_stream_iter_free(readable);
    }
}

void QuicServer::flush_sb()
{
    // check connection
    if (!_conn || !quiche_conn_is_established(_conn))
    {
        return;
    }

    // snapshot streams
    std::unordered_map<uint64_t, std::vector<uint64_t>> streams = {};
    {
        auto lock = std::lock_guard<std::mutex>(_m_sb);
        streams = _streams;
    }

    // iterate over all streams of a given type (one send buffer per stream)
    for (const auto& [type, stream_ids] : streams)
    {
        for (const auto& stream_id : stream_ids)
        {
            std::vector<uint8_t> q_payload;
            {
                auto lock = std::lock_guard<std::mutex>(_m_sb);

                // check buffer
                if (_send_buffers.count(stream_id) < 1)
                {
                    continue;
                }
                if (_send_buffers[stream_id].empty())
                {
                    continue;
                }

                // grab payload
                q_payload = std::move(_send_buffers[stream_id]);
                _send_buffers[stream_id] = std::vector<uint8_t>({0});
            }

            size_t offset = 0;
            while (offset < q_payload.size())
            {
                uint64_t err = 0;
                ssize_t written = quiche_conn_stream_send(_conn, stream_id, q_payload.data() + offset,
                                                          q_payload.size() - offset, false, &err);

                if (written > 0)
                {
                    offset += static_cast<size_t>(written);
                }
                else
                {
                    if (written != QUICHE_ERR_DONE)
                    {
                        fprintf(stderr, "quiche_conn_stream_send failed on stream type %llu: %zd\n",
                                (unsigned long long)type, written);
                    }
                    break;
                }
            }
            flush_egress();

            // update send buffer
            q_payload.erase(q_payload.begin(), q_payload.begin() + offset);
            {
                auto lock = std::lock_guard<std::mutex>(_m_sb);

                if (q_payload.size() == 0)
                {
                    _send_buffers[stream_id].clear();
                }
                else
                {
                    _send_buffers[stream_id] = std::move(q_payload);
                }
            }
        }
    }
}

void QuicServer::flush_egress()
{
    // check connection
    if (!_conn)
    {
        return;
    }

    uint8_t payload[MAX_DATAGRAM_SIZE];

    while (true)
    {
        ssize_t written = 0;
        quiche_send_info send_info;

        written = quiche_conn_send(_conn, payload, sizeof(payload), &send_info);

        if (written == QUICHE_ERR_DONE)
        {
            break;
        }

        if (written < 0)
        {
            fprintf(stderr, "quiche_conn_send failed: %zd\n", written);
            break;
        }

        ssize_t sent = sendto(_sock, payload, written, 0,
                              reinterpret_cast<struct sockaddr *>(&send_info.to),
                              send_info.to_len);
        if (sent != written)
        {
            perror("sendto");
            break;
        }
    }
}

void QuicServer::update_stats()
{
    QuicStats stats;
    if (_conn && quiche_conn_is_established(_conn))
    {
        stats.connected = true;

        quiche_path_stats path_stats;
        if (quiche_conn_path_stats(_conn, 0, &path_stats) == 0)
        {
            stats.delivery_rate = path_stats.delivery_rate;
            stats.rtt = path_stats.rtt;
        }
    }

    auto lock = std::lock_guard<std::mutex>(_m_stats);
    _stats = stats;
}