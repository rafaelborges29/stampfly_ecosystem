/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 * Part of StampFly Ecosystem (SILS host bench — ESP-IDF host platform).
 */

/**
 * @file net_host.cpp
 * @brief Opt-in localhost network for the SILS (SILS_EMU_NET=1).
 *        SILS の任意のローカルホスト網（SILS_EMU_NET=1）。
 *
 * By default the socket shim (lwip/sockets.h) is inert: the SILS has no network.
 * With SILS_EMU_NET set, the shim hands every socket call to this file, which
 * runs it on a real host socket bound to 127.0.0.1. The firmware's own UDP
 * servers then talk to programs on this PC exactly as they would over the
 * drone's WiFi: the Tello API on 8889, the Data Stream on 8890, the 50 Hz
 * telemetry broadcast to 5005 (sent to 127.0.0.1), the TCP CLI. A ground
 * station such as `sf log wifi` or Hangar connects to 127.0.0.1 instead of
 * 192.168.10.1.
 *
 * Only for real-time sessions (SILS_EMU_REALTIME): datagrams arrive on the wall
 * clock, so a run with the network is not deterministic, and the regression
 * scenarios never set it. What the WiFi radio does (loss, latency, airtime) is
 * not modelled; the bytes and the firmware code that makes and reads them are
 * the real ones.
 *
 * The host sockets are always non-blocking. A call the firmware made blocking
 * (no O_NONBLOCK, no MSG_DONTWAIT) waits by yielding one tick at a time, so it
 * never holds the cooperative scheduler's run token.
 *
 * 既定ではソケットシムは inert（SILS に網は無い）。SILS_EMU_NET を設定すると、
 * シムは全ソケット呼び出しをこのファイルに渡し、127.0.0.1 に bind した本物の
 * ホストソケットで実行する。ファーム自身の UDP サーバ（8889 API、8890 Data
 * Stream、5005 への 50 Hz テレメトリ＝127.0.0.1 宛て、TCP CLI）が、機体の WiFi
 * 越しと同じように PC 上のプログラムと通信する。地上局（`sf log wifi`、Hangar）
 * は 192.168.10.1 の代わりに 127.0.0.1 へ接続する。実時間セッション専用
 * （データグラムは壁時計で届くため決定論ではなく、再確認試験は設定しない）。
 * 電波（損失・遅延）はモデル化しない。ホストソケットは常にノンブロッキングで、
 * ブロッキング呼び出しは 1 tick ずつ yield して待つ。
 *
 * @design docs/architecture/simulation-policy.md — SILS fidelity / tooling  [--]
 */

#if !defined(_WIN32)

#include <arpa/inet.h>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

extern "C" void vTaskDelay(uint32_t ticks);

namespace {

// The shim's (lwip) constants, as lwip/sockets.h defines them.
// シム（lwip）側の定数（lwip/sockets.h と同値）。
constexpr int kLwipSockStream = 1;
constexpr int kLwipSolSocket  = 0xfff;
constexpr int kLwipIpprotoTcp = 6;
constexpr int kLwipReuseAddr  = 0x0004;
constexpr int kLwipBroadcast  = 0x0020;
constexpr int kLwipKeepAlive  = 0x0008;
constexpr int kLwipRcvTimeo   = 0x1006;
constexpr int kLwipSndTimeo   = 0x1005;
constexpr int kLwipTcpNoDelay = 0x01;
constexpr int kLwipGetFl      = 3;
constexpr int kLwipSetFl      = 4;
constexpr int kLwipNonBlock   = 0x0004;
constexpr int kLwipDontWait   = 0x08;

// Privileged ports move up by this much (port 23 → 10023), since the emulator
// does not run as root.
// 特権ポートはこの分だけ上げる（23 → 10023。エミュレータは root で動かない）。
constexpr uint16_t kPrivilegedOffset = 10000;

constexpr int kMaxFd = 4096;
bool g_nonblocking[kMaxFd];   // the firmware asked for O_NONBLOCK

uint32_t loopback() { return htonl(INADDR_LOOPBACK); }

bool firmwareNonBlocking(int fd)
{
    return fd >= 0 && fd < kMaxFd && g_nonblocking[fd];
}

sockaddr_in hostAddress(uint32_t ip_be, uint16_t port_be)
{
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = port_be;
    a.sin_addr.s_addr = ip_be;
    return a;
}

}  // namespace

extern "C" {

int sils_net_enabled(void)
{
    static int enabled = -1;
    if (enabled < 0) {
        enabled = std::getenv("SILS_EMU_NET") != nullptr ? 1 : 0;
        if (enabled) {
            std::fprintf(stderr, "[SILS] network on: firmware sockets serve 127.0.0.1 "
                                 "(API 8889, Data Stream 8890, telemetry to 5005)\n");
        }
    }
    return enabled;
}

int sils_net_socket(int type)
{
    const int host_type = (type == kLwipSockStream) ? SOCK_STREAM : SOCK_DGRAM;
    const int fd = ::socket(AF_INET, host_type, 0);
    if (fd < 0) return -1;
    ::fcntl(fd, F_SETFL, ::fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
    if (fd < kMaxFd) g_nonblocking[fd] = false;
    return fd;
}

int sils_net_bind(int fd, uint32_t ip_be, uint16_t port_be)
{
    // Only this PC can reach the emulated drone: a wildcard bind is loopback.
    // 擬似機体に届くのはこの PC だけ: ワイルドカード bind はループバックにする。
    if (ip_be == htonl(INADDR_ANY)) ip_be = loopback();
    int yes = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    uint16_t port = ntohs(port_be);
    if (port != 0 && port < 1024) {
        const uint16_t moved = static_cast<uint16_t>(port + kPrivilegedOffset);
        std::fprintf(stderr, "[SILS] network: port %u is privileged, serving it on %u\n",
                     static_cast<unsigned>(port), static_cast<unsigned>(moved));
        port = moved;
    }
    const sockaddr_in a = hostAddress(ip_be, htons(port));
    const int result = ::bind(fd, reinterpret_cast<const sockaddr*>(&a), sizeof(a));
    if (result < 0) {
        std::fprintf(stderr, "[SILS] network: bind 127.0.0.1:%u failed (%s)\n",
                     static_cast<unsigned>(port), std::strerror(errno));
    }
    return result;
}

int sils_net_connect(int fd, uint32_t ip_be, uint16_t port_be)
{
    const sockaddr_in a = hostAddress(ip_be, port_be);
    const int result = ::connect(fd, reinterpret_cast<const sockaddr*>(&a), sizeof(a));
    return (result < 0 && errno == EINPROGRESS) ? 0 : result;
}

int sils_net_listen(int fd, int backlog) { return ::listen(fd, backlog); }

int sils_net_setsockopt(int fd, int level, int option, const void* value, uint32_t length)
{
    int host_level = level, host_option = option;
    if (level == kLwipSolSocket) {
        host_level = SOL_SOCKET;
        switch (option) {
        case kLwipReuseAddr: host_option = SO_REUSEADDR; break;
        case kLwipBroadcast: host_option = SO_BROADCAST; break;
        case kLwipKeepAlive: host_option = SO_KEEPALIVE; break;
        // Timeouts would make a host call block; the waits are done by yielding.
        // タイムアウトはホスト呼び出しをブロックさせるので無視（待ちは yield で行う）。
        case kLwipRcvTimeo:
        case kLwipSndTimeo: return 0;
        default: return 0;
        }
    } else if (level == kLwipIpprotoTcp && option == kLwipTcpNoDelay) {
        host_level = IPPROTO_TCP;
        host_option = TCP_NODELAY;
    } else {
        return 0;   // an option the host bench has no use for / 不要なオプション
    }
    return ::setsockopt(fd, host_level, host_option, value, static_cast<socklen_t>(length));
}

int sils_net_fcntl(int fd, int command, int argument)
{
    if (fd < 0 || fd >= kMaxFd) return 0;
    if (command == kLwipGetFl) return g_nonblocking[fd] ? kLwipNonBlock : 0;
    if (command == kLwipSetFl) g_nonblocking[fd] = (argument & kLwipNonBlock) != 0;
    return 0;
}

int sils_net_close(int fd)
{
    if (fd >= 0 && fd < kMaxFd) g_nonblocking[fd] = false;
    return ::close(fd);
}

int sils_net_shutdown(int fd, int how) { return ::shutdown(fd, how); }

long sils_net_recvfrom(int fd, void* buffer, size_t length, int flags,
                       uint32_t* ip_be, uint16_t* port_be)
{
    const bool wait = !(flags & kLwipDontWait) && !firmwareNonBlocking(fd);
    while (true) {
        sockaddr_in from{};
        socklen_t from_length = sizeof(from);
        const ssize_t n = ::recvfrom(fd, buffer, length, MSG_DONTWAIT,
                                     reinterpret_cast<sockaddr*>(&from), &from_length);
        if (n >= 0) {
            if (ip_be) *ip_be = from.sin_addr.s_addr;
            if (port_be) *port_be = from.sin_port;
            return n;
        }
        if (errno != EAGAIN && errno != EWOULDBLOCK) return -1;
        if (!wait) return -1;
        vTaskDelay(1);
    }
}

long sils_net_sendto(int fd, const void* buffer, size_t length, int flags,
                     int has_destination, uint32_t ip_be, uint16_t port_be)
{
    (void)flags;
    if (!has_destination) {
        return ::send(fd, buffer, length, MSG_DONTWAIT | MSG_NOSIGNAL);
    }
    // Everything the drone would send over the air (the telemetry broadcast,
    // a reply to 192.168.10.x) goes to this PC.
    // 機体が電波で送るもの（テレメトリのブロードキャスト、192.168.10.x への返信）
    // はすべてこの PC 宛てにする。
    if ((ntohl(ip_be) >> 24) != 127) ip_be = loopback();
    const sockaddr_in to = hostAddress(ip_be, port_be);
    const ssize_t n = ::sendto(fd, buffer, length, MSG_DONTWAIT | MSG_NOSIGNAL,
                               reinterpret_cast<const sockaddr*>(&to), sizeof(to));
    // Nobody listening on a UDP port is not the firmware's problem (over the
    // air the datagram would just be lost).
    // UDP の受信者不在はファームの問題ではない（電波越しなら失われるだけ）。
    if (n < 0 && errno == ECONNREFUSED) return static_cast<long>(length);
    return n;
}

int sils_net_accept(int fd, uint32_t* ip_be, uint16_t* port_be)
{
    while (true) {
        sockaddr_in peer{};
        socklen_t peer_length = sizeof(peer);
        const int client = ::accept(fd, reinterpret_cast<sockaddr*>(&peer), &peer_length);
        if (client >= 0) {
            ::fcntl(client, F_SETFL, ::fcntl(client, F_GETFL, 0) | O_NONBLOCK);
            if (client < kMaxFd) g_nonblocking[client] = false;
            if (ip_be) *ip_be = peer.sin_addr.s_addr;
            if (port_be) *port_be = peer.sin_port;
            return client;
        }
        if (errno != EAGAIN && errno != EWOULDBLOCK) return -1;
        if (firmwareNonBlocking(fd)) return -1;
        vTaskDelay(10);
    }
}

// --- WiFi events -------------------------------------------------------------

namespace {
using EventHandler = void (*)(void* arg, const char* base, int32_t id, void* data);
struct Registration { const char* base; int32_t id; EventHandler handler; void* arg; };
constexpr int kMaxRegistrations = 16;
Registration g_registrations[kMaxRegistrations];
int g_registration_count = 0;
int g_wifi_mode = 0;
constexpr int kWifiModeAp = 2, kWifiModeApSta = 3;   // wifi_mode_t
constexpr int32_t kWifiEventAny = -1;                // ESP_EVENT_ANY_ID
constexpr int32_t kWifiEventApStart = 12;            // WIFI_EVENT_AP_START
}  // namespace

void sils_net_event_register(const char* base, int32_t id, void* handler, void* arg)
{
    if (g_registration_count >= kMaxRegistrations || handler == nullptr) return;
    g_registrations[g_registration_count++] =
        {base, id, reinterpret_cast<EventHandler>(handler), arg};
}

void sils_net_wifi_mode(int mode) { g_wifi_mode = mode; }

// The SoftAP is up the moment it starts (it owns its address): tell whoever
// waits for WIFI_EVENT_AP_START, as the ESP-IDF event loop would.
// SoftAP は起動した瞬間に使える（自分のアドレスを持つ）: ESP-IDF のイベント
// ループと同じく、WIFI_EVENT_AP_START を待つハンドラに知らせる。
void sils_net_wifi_start(void)
{
    if (g_wifi_mode != kWifiModeAp && g_wifi_mode != kWifiModeApSta) return;
    for (int i = 0; i < g_registration_count; ++i) {
        const Registration& r = g_registrations[i];
        if (std::strcmp(r.base, "WIFI_EVENT") != 0) continue;
        if (r.id != kWifiEventAny && r.id != kWifiEventApStart) continue;
        r.handler(r.arg, r.base, kWifiEventApStart, nullptr);
    }
}

}  // extern "C"

#endif  // !_WIN32
