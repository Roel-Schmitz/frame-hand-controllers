#include "core/hand_protocol.h"
#include "../../hands/include/fh_gestures.h"
#include "../../hands/include/fh_hands.h"
#include "../../hands/include/fh_shm.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

using namespace fh;

int main(int argc, char **argv) {
    std::vector<std::string> staticTargets;
    uint16_t dataPort = kDefaultDataPort;
    uint16_t helloPort = kDefaultHelloPort;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--target") == 0 && i + 1 < argc) {
            staticTargets.emplace_back(argv[++i]);
        } else if (std::strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            dataPort = static_cast<uint16_t>(std::atoi(argv[++i]));
        }
    }

    const int sendSock = socket(AF_INET, SOCK_DGRAM, 0);
    const int helloSock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sendSock < 0 || helloSock < 0) {
        std::perror("fh-bridge socket");
        return 1;
    }

    int reuse = 1;
    setsockopt(helloSock, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    fcntl(helloSock, F_SETFL, fcntl(helloSock, F_GETFL, 0) | O_NONBLOCK);
    sockaddr_in listenAddr{};
    listenAddr.sin_family = AF_INET;
    listenAddr.sin_port = htons(helloPort);
    listenAddr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind(helloSock, reinterpret_cast<sockaddr *>(&listenAddr), sizeof(listenAddr));

    sockaddr_in discoveredPeer{};
    bool hasDiscoveredPeer = false;
    auto lastHello = std::chrono::steady_clock::now() - std::chrono::seconds(60);

    fh::ShmFile handsShm{"hands", FH_HANDS_MAGIC, sizeof(fh_hands_t)};
    fh::ShmFile gestShm{"gestures", FH_GESTURES_MAGIC, offsetof(fh_gestures_t, grip) + sizeof(fh_pinch_t) * 2};
    uint64_t lastSentShmSeq = 0;
    uint64_t wireSeq = 0;
    auto lastKeepalive = std::chrono::steady_clock::now() - std::chrono::seconds(1);

    std::printf("fh-bridge: listening for PC discovery on UDP :%u\n", helloPort);
    std::fflush(stdout);

    while (true) {
        const auto now = std::chrono::steady_clock::now();

        // Check for PC discovery pings
        WireHello hello{};
        sockaddr_in from{};
        socklen_t fromLen = sizeof(from);
        while (recvfrom(helloSock, &hello, sizeof(hello), 0, reinterpret_cast<sockaddr *>(&from), &fromLen) > 0) {
            if (std::memcmp(hello.magic, "FHHELLO1", 8) == 0) {
                discoveredPeer = from;
                discoveredPeer.sin_port = htons(hello.data_port ? hello.data_port : dataPort);
                if (!hasDiscoveredPeer) {
                    char ipStr[48]{};
                    inet_ntop(AF_INET, &from.sin_addr, ipStr, sizeof(ipStr));
                    std::printf("fh-bridge: locked onto PCVR receiver %s:%u\n", ipStr, ntohs(discoveredPeer.sin_port));
                    std::fflush(stdout);
                }
                hasDiscoveredPeer = true;
                lastHello = now;
            }
            fromLen = sizeof(from);
        }

        if (hasDiscoveredPeer && std::chrono::duration<double>(now - lastHello).count() > 12.0) {
            hasDiscoveredPeer = false;
        }

        fh_hands_v2_t h{};
        bool ok = handsShm.Read(&h, sizeof(h), offsetof(fh_hands_t, seq));
        if (!ok) ok = handsShm.Read(&h.v1, sizeof(h.v1), offsetof(fh_hands_t, seq));

        const uint64_t monoNowNs = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count());
        const bool fresh = ok && (monoNowNs <= h.v1.publish_ns + 500'000'000ULL);
        if (fresh && h.v1.seq != lastSentShmSeq) {
            lastSentShmSeq = h.v1.seq;
            lastKeepalive = now;
            fh_gestures_t g{};
            const bool hasGest = gestShm.Read(&g, sizeof(g), offsetof(fh_gestures_t, seq));

            WireFrame wf{};
            wf.seq = ++wireSeq;
            wf.capture_age_us = (h.v1.publish_ns >= h.v1.capture_ns)
                                    ? static_cast<uint32_t>((h.v1.publish_ns - h.v1.capture_ns) / 1000ULL)
                                    : 10000u;
            const bool hasV2 = (h.v1.version >= 2 && handsShm.Size() >= sizeof(fh_hands_v2_t));
            for (uint32_t i = 0; i < std::min<uint32_t>(h.v1.nhands, 2); ++i) {
                const auto &src = h.v1.hands[i];
                const int side = (src.flags & FH_HAND_RIGHT) ? 1 : 0;
                WireHand &dst = wf.hands[side];
                dst.tracked = 1;
                dst.stereo = (src.flags & FH_HAND_STEREO) ? 1 : 0;
                dst.id = src.id;
                dst.confidence = src.confidence;
                std::memcpy(dst.pts, src.pts, sizeof(dst.pts));
                if (hasV2 && (h.fits[i].flags & FH_FIT_VALID)) {
                    dst.fitted = 1;
                    for (int j = 0; j < 21; ++j) {
                        std::memcpy(dst.pts[j], h.fits[i].joints[j].p, sizeof(float) * 3);
                        std::memcpy(dst.joint_quat[j], h.fits[i].joints[j].q, sizeof(float) * 4);
                    }
                    std::memcpy(dst.angles, h.fits[i].angles, sizeof(dst.angles));
                    dst.pinch_d[0] = h.fits[i].pinch_d[0];
                    dst.pinch_d[1] = h.fits[i].pinch_d[1];
                }
                if (hasGest) {
                    if (g.pinch[side].flags & FH_PINCH_DOWN) dst.gesture_flags |= 1u;
                    if (g.version >= 3 && (g.pinch2[side].flags & FH_PINCH_DOWN)) dst.gesture_flags |= 2u;
                    if (g.version >= 2 && (g.grip[side].flags & FH_PINCH_DOWN)) dst.gesture_flags |= 4u;
                    dst.grip_strength = g.grip[side].strength;
                }
            }

            if (hasDiscoveredPeer) {
                sendto(sendSock, &wf, sizeof(wf), 0, reinterpret_cast<const sockaddr *>(&discoveredPeer), sizeof(discoveredPeer));
            }
            for (const auto &ip : staticTargets) {
                sockaddr_in dst{};
                dst.sin_family = AF_INET;
                dst.sin_port = htons(dataPort);
                if (inet_pton(AF_INET, ip.c_str(), &dst.sin_addr) == 1) {
                    sendto(sendSock, &wf, sizeof(wf), 0, reinterpret_cast<const sockaddr *>(&dst), sizeof(dst));
                }
            }
        } else if (std::chrono::duration<double>(now - lastKeepalive).count() >= 0.20) {
            lastKeepalive = now;
            WireFrame wf{};
            wf.seq = ++wireSeq;
            wf.flags = 1;
            if (hasDiscoveredPeer) {
                sendto(sendSock, &wf, sizeof(wf), 0, reinterpret_cast<const sockaddr *>(&discoveredPeer), sizeof(discoveredPeer));
            }
            for (const auto &ip : staticTargets) {
                sockaddr_in dst{};
                dst.sin_family = AF_INET;
                dst.sin_port = htons(dataPort);
                if (inet_pton(AF_INET, ip.c_str(), &dst.sin_addr) == 1) {
                    sendto(sendSock, &wf, sizeof(wf), 0, reinterpret_cast<const sockaddr *>(&dst), sizeof(dst));
                }
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(6));
    }
}
