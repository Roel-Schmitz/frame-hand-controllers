#include "core/hand_protocol.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

using namespace fh;

static void FillHand(WireHand &h, bool right, double phase, bool pinch) {
    h = {};
    h.tracked = 1;
    h.stereo = 1;
    h.id = right ? 200 : 100;
    h.confidence = 0.99f;
    const double sx = (right ? 0.16 : -0.16) + 0.04 * std::sin(phase);
    const double sy = -0.14 + 0.02 * std::cos(phase * 0.7);

    auto set = [&](int i, double x, double y, double z) {
        h.pts[i][0] = float(x); h.pts[i][1] = float(y); h.pts[i][2] = float(z);
    };
    set(0, sx, sy - 0.04, -0.30);
    set(1, sx - 0.02, sy - 0.03, -0.32);
    set(2, sx - 0.03, sy - 0.01, -0.35);
    set(3, sx - 0.03, sy + 0.00, -0.38);
    set(4, sx - (pinch ? 0.005 : 0.04), sy + (pinch ? 0.015 : 0.00), -0.43);

    set(5, sx, sy + 0.01, -0.36);
    set(6, sx, sy + 0.015, -0.40);
    set(7, sx, sy + 0.018, -0.43);
    set(8, sx, sy + 0.020, -0.455);

    for (int f = 0; f < 3; ++f) {
        const int base = 9 + f * 4;
        const double ox = sx + (f + 1) * (right ? 0.02 : -0.02);
        set(base + 0, ox, sy + 0.01, -0.36);
        set(base + 1, ox, sy + 0.01, -0.40);
        set(base + 2, ox, sy + 0.01, -0.425);
        set(base + 3, ox, sy + 0.01, -0.445);
    }
    h.pinch_d[0] = pinch ? 0.018f : 0.070f;
    h.pinch_d[1] = 0.080f;
}

int main(int argc, char **argv) {
    std::string host = "127.0.0.1";
    uint16_t port = kDefaultDataPort;
    double durationSec = 5.0;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--host") == 0 && i + 1 < argc) host = argv[++i];
        else if (std::strcmp(argv[i], "--port") == 0 && i + 1 < argc) port = static_cast<uint16_t>(std::atoi(argv[++i]));
        else if (std::strcmp(argv[i], "--seconds") == 0 && i + 1 < argc) durationSec = std::atof(argv[++i]);
    }

#ifdef _WIN32
    WSADATA wsa{};
    WSAStartup(MAKEWORD(2, 2), &wsa);
    SOCKET fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
#else
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
#endif
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(port);
    inet_pton(AF_INET, host.c_str(), &dst.sin_addr);

    std::printf("fh-sim: streaming synthetic hands to %s:%u for %.1fs...\n", host.c_str(), port, durationSec);
    uint64_t seq = 1;
    const auto start = std::chrono::steady_clock::now();
    while (true) {
        const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        if (t >= durationSec) break;
        WireFrame wf{};
        wf.seq = seq++;
        wf.capture_age_us = 11000;
        const bool pinch = std::fmod(t, 2.0) > 1.3;
        FillHand(wf.hands[0], false, t, false);
        FillHand(wf.hands[1], true, t, pinch);
#ifdef _WIN32
        sendto(fd, reinterpret_cast<const char *>(&wf), sizeof(wf), 0, reinterpret_cast<const sockaddr *>(&dst), sizeof(dst));
#else
        sendto(fd, &wf, sizeof(wf), 0, reinterpret_cast<const sockaddr *>(&dst), sizeof(dst));
#endif
        std::this_thread::sleep_for(std::chrono::milliseconds(11));
    }
#ifdef _WIN32
    closesocket(fd);
#else
    close(fd);
#endif
    std::printf("fh-sim: sent %llu frames.\n", static_cast<unsigned long long>(seq - 1));
    return 0;
}
