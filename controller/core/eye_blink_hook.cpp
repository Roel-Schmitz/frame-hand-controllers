#include "core/eye_blink_hook.h"

#include <algorithm>
#include <cstring>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace fh {

static void CloseOscSocket(intptr_t &s) {
    if (s == -1) return;
#ifdef _WIN32
    closesocket(static_cast<SOCKET>(s));
#else
    close(static_cast<int>(s));
#endif
    s = -1;
}

EyeBlinkHook::~EyeBlinkHook() {
    CloseOscSocket(sock_);
}

void EyeBlinkHook::SetEnabled(bool enabled, uint16_t oscPort) {
    if (enabled == enabled_ && oscPort == port_) return;
    CloseOscSocket(sock_);
    enabled_ = enabled;
    port_ = oscPort;
    if (!enabled_) return;

#ifdef _WIN32
    WSADATA wsa{};
    WSAStartup(MAKEWORD(2, 2), &wsa);
    SOCKET fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd == INVALID_SOCKET) return;
    u_long nonblock = 1;
    ioctlsocket(fd, FIONBIO, &nonblock);
    BOOL reuse = TRUE;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char *>(&reuse), sizeof(reuse));
#else
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return;
    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    int reuse = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
#endif
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port_);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
#ifdef _WIN32
        closesocket(fd);
#else
        close(fd);
#endif
        return;
    }
    sock_ = static_cast<intptr_t>(fd);
}

static float ReadBigEndianFloat(const uint8_t *p) {
    uint32_t u = (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]);
    float f = 0.f;
    std::memcpy(&f, &u, sizeof(f));
    return f;
}

// Minimal OSC single-message / bundle parser for SteamVR & frameeyeosc eyelid addresses
bool EyeBlinkHook::FeedOscPacket(const uint8_t *data, size_t len, double nowSec) {
    if (!data || len < 12) return false;
    if (std::memcmp(data, "#bundle", 7) == 0 && len >= 20) {
        size_t pos = 16;
        bool any = false;
        while (pos + 4 <= len) {
            uint32_t elemLen = (uint32_t(data[pos]) << 24) | (uint32_t(data[pos + 1]) << 16) |
                               (uint32_t(data[pos + 2]) << 8) | uint32_t(data[pos + 3]);
            pos += 4;
            if (elemLen == 0 || pos + elemLen > len) break;
            if (FeedOscPacket(data + pos, elemLen, nowSec)) any = true;
            pos += elemLen;
        }
        return any;
    }

    size_t nul = 0;
    while (nul < len && data[nul] != 0) ++nul;
    if (nul == 0 || nul >= len) return false;
    const char *addr = reinterpret_cast<const char *>(data);
    size_t pos = (nul + 4) & ~size_t(3);
    if (pos >= len || data[pos] != ',') return false;
    size_t tagEnd = pos;
    while (tagEnd < len && data[tagEnd] != 0) ++tagEnd;
    if (tagEnd >= len) return false;
    const char *tags = reinterpret_cast<const char *>(data + pos + 1);
    size_t argPos = (tagEnd + 4) & ~size_t(3);

    if (tags[0] == 'f' && argPos + 4 <= len) {
        const float val = ReadBigEndianFloat(data + argPos);
        if (std::strstr(addr, "LeftEyeLid") || std::strstr(addr, "EyeOpennessLeft") || std::strstr(addr, "/eye/left/open")) {
            left_open_ = std::clamp(val, 0.f, 1.f);
            last_packet_sec_ = nowSec;
            return true;
        }
        if (std::strstr(addr, "RightEyeLid") || std::strstr(addr, "EyeOpennessRight") || std::strstr(addr, "/eye/right/open")) {
            right_open_ = std::clamp(val, 0.f, 1.f);
            last_packet_sec_ = nowSec;
            return true;
        }
        if (std::strstr(addr, "EyesClosedAmount")) {
            const float open = std::clamp(1.0f - val, 0.f, 1.f);
            left_open_ = right_open_ = open;
            last_packet_sec_ = nowSec;
            return true;
        }
    }
    return false;
}

BlinkEvents EyeBlinkHook::Evaluate(float leftOpen, float rightOpen, double nowSec) {
    BlinkEvents ev{};
    ev.valid_stream = (nowSec - last_packet_sec_) <= 1.0;
    ev.left_openness = leftOpen;
    ev.right_openness = rightOpen;
    if (!ev.valid_stream) {
        left_winking_ = right_winking_ = false;
        left_fired_ = right_fired_ = false;
        return ev;
    }

    // Distinguish deliberate single-eye wink (one closed < 0.22 while opposite eye clearly open > 0.58)
    // from natural bilateral blinks (< 150 ms, both eyes closing together).
    const bool lClosedOnly = (leftOpen < 0.22f && rightOpen > 0.58f);
    const bool rClosedOnly = (rightOpen < 0.22f && leftOpen > 0.58f);

    if (lClosedOnly) {
        if (!left_winking_) { left_winking_ = true; left_wink_since_ = nowSec; left_fired_ = false; }
        else if (!left_fired_ && (nowSec - left_wink_since_) >= 0.19) {
            ev.left_wink_click = true;
            left_fired_ = true;
        }
    } else if (leftOpen > 0.42f || rightOpen < 0.35f) {
        left_winking_ = false;
        left_fired_ = false;
    }

    if (rClosedOnly) {
        if (!right_winking_) { right_winking_ = true; right_wink_since_ = nowSec; right_fired_ = false; }
        else if (!right_fired_ && (nowSec - right_wink_since_) >= 0.19) {
            ev.right_wink_click = true;
            right_fired_ = true;
        }
    } else if (rightOpen > 0.42f || leftOpen < 0.35f) {
        right_winking_ = false;
        right_fired_ = false;
    }

    return ev;
}

BlinkEvents EyeBlinkHook::Step(double nowSec) {
    if (!enabled_) return BlinkEvents{};
    if (sock_ != -1) {
        uint8_t buf[1024];
        for (int i = 0; i < 16; ++i) {
#ifdef _WIN32
            const int n = recv(static_cast<SOCKET>(sock_), reinterpret_cast<char *>(buf), sizeof(buf), 0);
#else
            const ssize_t n = recv(static_cast<int>(sock_), buf, sizeof(buf), 0);
#endif
            if (n <= 0) break;
            FeedOscPacket(buf, static_cast<size_t>(n), nowSec);
        }
    }
    return Evaluate(left_open_, right_open_, nowSec);
}

}  // namespace fh
