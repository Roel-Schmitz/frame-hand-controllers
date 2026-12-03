#include "core/aim_stabilizer.h"
#include "core/controller_router.h"
#include "core/dorsal_hit_test.h"
#include "core/eye_blink_hook.h"
#include "core/fh_settings.h"
#include "core/gesture_engine.h"
#include "core/hand_protocol.h"
#include "core/live_snapshot.h"
#include "driver/physical_mute_hook.h"
#include "driver/virtual_controller.h"

#include <openvr_driver.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#define FH_DRIVER_EXPORT extern "C" __declspec(dllexport)
#else
#include "../../hands/include/fh_gestures.h"
#include "../../hands/include/fh_hands.h"
#include "../../hands/include/fh_shm.hpp"
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#define FH_DRIVER_EXPORT extern "C" __attribute__((visibility("default")))
#endif

namespace fh {
namespace {

using SteadyClock = std::chrono::steady_clock;

double NowSec() {
    return std::chrono::duration<double>(SteadyClock::now().time_since_epoch()).count();
}

uint64_t NowMs() {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(SteadyClock::now().time_since_epoch()).count());
}

Pose3D PoseFromMatrix34(const vr::HmdMatrix34_t &m) {
    const Vec3 right{m.m[0][0], m.m[1][0], m.m[2][0]};
    const Vec3 up{m.m[0][1], m.m[1][1], m.m[2][1]};
    const Vec3 back{m.m[0][2], m.m[1][2], m.m[2][2]};
    const Vec3 pos{m.m[0][3], m.m[1][3], m.m[2][3]};
    return {pos, QuatFromBasis(right, up, back)};
}

class FrameHandsDriverProvider : public vr::IServerTrackedDeviceProvider {
public:
    vr::EVRInitError Init(vr::IVRDriverContext *pDriverContext) override {
        VR_INIT_SERVER_DRIVER_CONTEXT(pDriverContext);

        std::error_code ec;
        std::filesystem::create_directories(DefaultDataDir(), ec);
        if (!LoadSettings(settings_)) {
            SaveSettings(settings_);
        }

        left_  = new VirtualController(0);
        right_ = new VirtualController(1);
        vr::VRServerDriverHost()->TrackedDeviceAdded(left_->SerialNumber(), vr::TrackedDeviceClass_Controller, left_);
        vr::VRServerDriverHost()->TrackedDeviceAdded(right_->SerialNumber(), vr::TrackedDeviceClass_Controller, right_);

        OpenUdpSocket();
        vr::VRDriverLog()->Log("driver_framehands: initialized Left and Right virtual hand controllers\n");
        return vr::VRInitError_None;
    }

    void Cleanup() override {
        PhysicalMuteHook::Uninstall();
        CloseUdpSocket();
        delete left_;
        delete right_;
        left_ = right_ = nullptr;
        VR_CLEANUP_SERVER_DRIVER_CONTEXT();
    }

    const char *const *GetInterfaceVersions() override {
        return vr::k_InterfaceVersions;
    }

    void RunFrame() override {
        const double now = NowSec();
        const uint64_t nowMs = NowMs();

        // Reload settings periodically (every 250 ms)
        if (now - last_settings_reload_ >= 0.25) {
            last_settings_reload_ = now;
            LoadSettings(settings_);
            blink_hook_.SetEnabled(settings_.eye_blink_enabled);
            PhysicalMuteHook::UpdateConfig(
                vr::VRServerDriverHost(),
                settings_.force_mute_physical,
                !settings_.physical_left_enabled,
                !settings_.physical_right_enabled,
                left_ ? left_->ObjectId() : vr::k_unTrackedDeviceIndexInvalid,
                right_ ? right_->ObjectId() : vr::k_unTrackedDeviceIndexInvalid);
        }

        // Sample HMD + all device poses for history ring & physical controller Auto-Yield observation
        vr::TrackedDevicePose_t rawPoses[vr::k_unMaxTrackedDeviceCount]{};
        vr::VRServerDriverHost()->GetRawTrackedDevicePoses(0.f, rawPoses, vr::k_unMaxTrackedDeviceCount);

        Pose3D liveHmd{{0.0, 1.6, 0.0}, {1.0, 0.0, 0.0, 0.0}};
        if (rawPoses[0].bPoseIsValid) {
            liveHmd = PoseFromMatrix34(rawPoses[0].mDeviceToAbsoluteTracking);
            hmd_history_.push_back({now, liveHmd});
            while (hmd_history_.size() > 256) hmd_history_.pop_front();
        }

        // Observe non-virtual physical controllers
        PhysicalControllerObservation physObs[2]{};
        auto *props = vr::VRProperties();
        for (uint32_t id = 1; id < vr::k_unMaxTrackedDeviceCount; ++id) {
            if ((left_ && id == left_->ObjectId()) || (right_ && id == right_->ObjectId())) continue;
            if (!rawPoses[id].bDeviceIsConnected) continue;
            const auto c = props->TrackedDeviceToPropertyContainer(id);
            vr::ETrackedPropertyError err = vr::TrackedProp_Success;
            if (props->GetInt32Property(c, vr::Prop_DeviceClass_Int32, &err) != vr::TrackedDeviceClass_Controller) continue;
            const int32_t role = props->GetInt32Property(c, vr::Prop_ControllerRoleHint_Int32, &err);
            const int s = (role == vr::TrackedControllerRole_LeftHand) ? 0
                        : (role == vr::TrackedControllerRole_RightHand) ? 1 : -1;
            if (s >= 0) {
                physObs[s].connected = true;
                physObs[s].pose_valid = rawPoses[id].bPoseIsValid &&
                                        rawPoses[id].eTrackingResult == vr::TrackingResult_Running_OK;
                physObs[s].world_pos = PoseFromMatrix34(rawPoses[id].mDeviceToAbsoluteTracking).pos;
            }
        }

        // Poll local Linux SHM fast-path (when running standalone on Steam Frame) OR UDP packets from headset/sim
        bool gotLocalShm = PollLocalShm(now);
        if (!gotLocalShm) {
            PollUdp(now);
            MaybeSendDiscoveryHello(now);
        }

        const bool streamFresh = (now - last_frame_sec_) <= 0.35;
        const WireFrame activeFrame = streamFresh ? latest_frame_ : WireFrame{};

        // Latency-compensated HMD pose at camera capture time (capture_age_us + ~6ms network/pipeline margin)
        const double ageSec = std::clamp(double(activeFrame.capture_age_us) * 1e-6 + (gotLocalShm ? 0.0 : 0.006), 0.0, 0.18);
        const Pose3D captureHmd = LookupHmdAt(now - ageSec, liveHmd);

        // Read Back-of-Hand dorsal button clicks sent by framehands-overlay
        uint32_t dorsalMask[2] = {0, 0};
        if (settings_.dorsal_buttons_enabled && (now - last_dorsal_poll_) >= 0.010) {
            last_dorsal_poll_ = now;
            ReadDorsalState(nowMs, cached_dorsal_mask_);
        }
        dorsalMask[0] = cached_dorsal_mask_[0];
        dorsalMask[1] = cached_dorsal_mask_[1];

        // Optional Eye-Tracking Wink Hook
        const BlinkEvents blink = blink_hook_.Step(now);

        // Step gesture engine & merge dorsal + blink inputs per hand
        ControllerButtonState btns[2]{};
        bool swapEv[2] = {false, false};
        bool palmDp[2] = {false, false};
        bool tracked[2] = {false, false};
        Vec3 palmWorld[2]{};

        for (int s = 0; s < 2; ++s) {
            const WireHand &wh = activeFrame.hands[s];
            tracked[s] = (wh.tracked != 0);
            if (tracked[s]) {
                const Vec3 palmLocal = (FromFloat3(wh.pts[0]) + FromFloat3(wh.pts[5]) + FromFloat3(wh.pts[17])) * (1.0 / 3.0);
                palmWorld[s] = TransformPoint(captureHmd, palmLocal);
            }
            btns[s] = gestures_[s].Step(s, wh, now, settings_);

            // Merge Back-of-Hand dorsal virtual buttons (bit0=Primary, bit1=Secondary, bit2=System, bit3=Swap)
            if (dorsalMask[s] & (1u << 0)) { btns[s].primary_click = true; btns[s].primary_touch = true; }
            if (dorsalMask[s] & (1u << 1)) { btns[s].secondary_click = true; btns[s].secondary_touch = true; }
            if (dorsalMask[s] & (1u << 2)) { btns[s].system_click = true; }
            if ((dorsalMask[s] & (1u << 3)) && !(prev_dorsal_mask_[s] & (1u << 3))) {
                btns[s].swap_active_hand_event = true;
            }
            prev_dorsal_mask_[s] = dorsalMask[s];

            // Merge optional deliberate eye wink -> trigger click
            if (settings_.eye_blink_enabled && blink.valid_stream) {
                if (s == 0 && blink.left_wink_click)  { btns[s].trigger_click = true; btns[s].trigger_value = 1.f; }
                if (s == 1 && blink.right_wink_click) { btns[s].trigger_click = true; btns[s].trigger_value = 1.f; }
            }

            swapEv[s] = btns[s].swap_active_hand_event;
            palmDp[s] = btns[s].palm_double_pinch_event;
        }

        // Route active hands & Auto-Yield / Manual / Always-On policies
        const RoutingDecision route = router_.Step(settings_, tracked, palmWorld, physObs, swapEv, palmDp, now);
        if (route.settings_mutated) {
            SaveSettings(settings_);
        }

        // Step Aim Stabilizers & push poses/inputs to SteamVR
        AimResult aims[2]{};
        for (int s = 0; s < 2; ++s) {
            // In single-hand HeadGaze mode, allow the opposite hand's pinch to also trigger if active hand isn't tracked
            ControllerButtonState outBtn = btns[s];
            if (settings_.aim_mode == AimMode::HeadGaze && !tracked[s] && tracked[1 - s] && !route.virtual_connected[1 - s]) {
                outBtn = btns[1 - s];
            }
            aims[s] = stabilizers_[s].Step(s, activeFrame.hands[s], captureHmd, liveHmd, outBtn.trigger_click, now, settings_);
            VirtualController *vc = (s == 0) ? left_ : right_;
            if (vc) vc->UpdateFrame(route.virtual_connected[s], aims[s], outBtn);
        }

        // Publish live hand snapshot & telemetry for the Overlay UI (~60 Hz)
        if (now - last_telemetry_write_ >= 0.016) {
            last_telemetry_write_ = now;
            WriteLiveSnapshot(nowMs, captureHmd, activeFrame);
            WriteTelemetry(streamFresh, tracked, route, btns, blink);
        }
        RecordFlightEvents(now, activeFrame, route, aims, btns, dorsalMask);
    }

    bool ShouldBlockStandbyMode() override { return false; }
    void EnterStandby() override {}
    void LeaveStandby() override {}

private:
    Pose3D LookupHmdAt(double targetSec, const Pose3D &fallback) const {
        if (hmd_history_.empty()) return fallback;
        const auto *best = &hmd_history_.back();
        for (const auto &entry : hmd_history_) {
            if (std::abs(entry.first - targetSec) < std::abs(best->first - targetSec)) {
                best = &entry;
            }
        }
        return best->second;
    }

    void OpenUdpSocket() {
        CloseUdpSocket();
#ifdef _WIN32
        WSADATA wsa{};
        WSAStartup(MAKEWORD(2, 2), &wsa);
        SOCKET fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (fd == INVALID_SOCKET) return;
        u_long nonblock = 1;
        ioctlsocket(fd, FIONBIO, &nonblock);
        BOOL reuse = TRUE;
        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char *>(&reuse), sizeof(reuse));
        BOOL bcast = TRUE;
        setsockopt(fd, SOL_SOCKET, SO_BROADCAST, reinterpret_cast<const char *>(&bcast), sizeof(bcast));
#else
        int fd = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd < 0) return;
        int flags = fcntl(fd, F_GETFL, 0);
        fcntl(fd, F_SETFL, flags | O_NONBLOCK);
        int reuse = 1;
        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
        int bcast = 1;
        setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &bcast, sizeof(bcast));
#endif
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(settings_.data_port);
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        if (bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
            vr::VRDriverLog()->Log("driver_framehands: failed to bind UDP data port\n");
#ifdef _WIN32
            closesocket(fd);
#else
            close(fd);
#endif
            return;
        }
        udp_sock_ = static_cast<intptr_t>(fd);
    }

    void CloseUdpSocket() {
        if (udp_sock_ == -1) return;
#ifdef _WIN32
        closesocket(static_cast<SOCKET>(udp_sock_));
#else
        close(static_cast<int>(udp_sock_));
#endif
        udp_sock_ = -1;
    }

    void PollUdp(double nowSec) {
        if (udp_sock_ == -1) return;
        WireFrame pkt{};
        sockaddr_in sender{};
        for (int i = 0; i < 32; ++i) {
#ifdef _WIN32
            int slen = sizeof(sender);
            const int n = recvfrom(static_cast<SOCKET>(udp_sock_), reinterpret_cast<char *>(&pkt), sizeof(pkt), 0,
                                   reinterpret_cast<sockaddr *>(&sender), &slen);
#else
            socklen_t slen = sizeof(sender);
            const ssize_t n = recvfrom(static_cast<int>(udp_sock_), &pkt, sizeof(pkt), 0,
                                       reinterpret_cast<sockaddr *>(&sender), &slen);
#endif
            if (n <= 0) break;
            if (static_cast<size_t>(n) == sizeof(WireFrame) &&
                std::memcmp(pkt.magic, kWireMagic, 8) == 0 &&
                pkt.version == kWireVersion) {
                if (pkt.seq >= latest_seq_ || (nowSec - last_frame_sec_) > 0.5) {
                    latest_seq_ = pkt.seq;
                    latest_frame_ = pkt;
                    last_frame_sec_ = nowSec;
                    ++packets_received_;
                    inet_ntop(AF_INET, &sender.sin_addr, last_sender_ip_, sizeof(last_sender_ip_));
                }
            }
        }
    }

    void MaybeSendDiscoveryHello(double nowSec) {
        if (udp_sock_ == -1 || (nowSec - last_hello_sec_) < 1.0) return;
        last_hello_sec_ = nowSec;

        WireHello hello{};
        hello.data_port = settings_.data_port;

        const char *targets[] = {
            settings_.headset_ip.c_str(),
            "10.35.78.1",       // Steam Frame direct 6GHz AP address
            "192.168.178.149",  // Known Steam Frame LAN address
            "255.255.255.255"   // Subnet broadcast fallback
        };
        for (const char *ip : targets) {
            if (!ip || !ip[0]) continue;
            sockaddr_in dst{};
            dst.sin_family = AF_INET;
            dst.sin_port = htons(settings_.hello_port);
            if (inet_pton(AF_INET, ip, &dst.sin_addr) != 1) continue;
#ifdef _WIN32
            sendto(static_cast<SOCKET>(udp_sock_), reinterpret_cast<const char *>(&hello), sizeof(hello), 0,
                   reinterpret_cast<const sockaddr *>(&dst), sizeof(dst));
#else
            sendto(static_cast<int>(udp_sock_), &hello, sizeof(hello), 0,
                   reinterpret_cast<const sockaddr *>(&dst), sizeof(dst));
#endif
        }
    }

    bool PollLocalShm(double nowSec) {
#ifdef _WIN32
        (void)nowSec;
        return false;
#else
        static fh::ShmFile handsShm{"hands", FH_HANDS_MAGIC, sizeof(fh_hands_t)};
        static fh::ShmFile gestShm{"gestures", FH_GESTURES_MAGIC, offsetof(fh_gestures_t, grip) + sizeof(fh_pinch_t) * 2};
        fh_hands_v2_t h{};
        if (!handsShm.Read(&h, sizeof(h), offsetof(fh_hands_t, seq))) {
            if (!handsShm.Read(&h.v1, sizeof(h.v1), offsetof(fh_hands_t, seq))) return false;
        }
        const uint64_t monoNow = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(SteadyClock::now().time_since_epoch()).count());
        if (monoNow > h.v1.publish_ns && (monoNow - h.v1.publish_ns) > 500'000'000ULL) return false;

        fh_gestures_t g{};
        const bool hasGest = gestShm.Read(&g, sizeof(g), offsetof(fh_gestures_t, seq));

        WireFrame wf{};
        wf.seq = h.v1.seq;
        wf.capture_age_us = (h.v1.publish_ns >= h.v1.capture_ns)
                                ? static_cast<uint32_t>((h.v1.publish_ns - h.v1.capture_ns) / 1000ULL)
                                : 12000u;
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
        latest_frame_ = wf;
        last_frame_sec_ = nowSec;
        std::snprintf(last_sender_ip_, sizeof(last_sender_ip_), "local-shm");
        return true;
#endif
    }

    static void ReadDorsalState(uint64_t nowMs, uint32_t outMask[2]) {
        outMask[0] = outMask[1] = 0;
        std::ifstream f(DefaultDorsalStatePath(), std::ios::binary);
        if (!f) return;
        DorsalInputState st{};
        if (!f.read(reinterpret_cast<char *>(&st), sizeof(st))) return;
        if (st.magic != 0x46484442) return;
        if (nowMs >= st.timestamp_ms && (nowMs - st.timestamp_ms) <= 350) {
            outMask[0] = st.pressed_mask[0];
            outMask[1] = st.pressed_mask[1];
        }
    }

    void WriteLiveSnapshot(uint64_t nowMs, const Pose3D &captureHmd, const WireFrame &wf) {
        LiveHandSnapshot snap{};
        snap.seq = ++snapshot_seq_ * 2;
        snap.timestamp_ms = nowMs;
        snap.capture_hmd = captureHmd;
        snap.frame = wf;
        std::ofstream f(DefaultLiveSnapshotPath(), std::ios::binary | std::ios::trunc);
        if (f) f.write(reinterpret_cast<const char *>(&snap), sizeof(snap));
    }

    void WriteTelemetry(bool connected,
                        const bool tracked[2],
                        const RoutingDecision &route,
                        const ControllerButtonState btns[2],
                        const BlinkEvents &blink) {
        SharedTelemetry tm{};
        tm.seq = ++telemetry_seq_;
        tm.bridge_connected = connected ? 1 : 0;
        tm.active_single_side = static_cast<uint8_t>(route.active_single_side);
        tm.eye_blink_valid = blink.valid_stream ? 1 : 0;
        tm.packets_received = packets_received_;
        std::snprintf(tm.last_sender_ip, sizeof(tm.last_sender_ip), "%s", last_sender_ip_);
        for (int s = 0; s < 2; ++s) {
            tm.hand_tracked[s] = tracked[s] ? 1 : 0;
            tm.virtual_active[s] = route.virtual_connected[s] ? 1 : 0;
            tm.physical_busy[s] = route.physical_busy[s] ? 1 : 0;
            tm.trigger_val[s] = btns[s].trigger_value;
            tm.grip_val[s] = btns[s].grip_value;
            uint32_t m = 0;
            if (btns[s].trigger_click)   m |= (1u << 0);
            if (btns[s].primary_click)   m |= (1u << 1);
            if (btns[s].secondary_click) m |= (1u << 2);
            if (btns[s].system_click)    m |= (1u << 3);
            if (btns[s].grip_click)      m |= (1u << 4);
            if (btns[s].joystick_click)  m |= (1u << 5);
            tm.button_mask[s] = m;
        }
        std::ofstream f(DefaultTelemetryPath(), std::ios::binary | std::ios::trunc);
        if (f) f.write(reinterpret_cast<const char *>(&tm), sizeof(tm));
    }

    void AppendEventLog(const char *line) {
        const auto logPath = std::filesystem::path(DefaultDataDir()) / "vr_events.log";
        std::error_code ec;
        if (std::filesystem::exists(logPath, ec) && std::filesystem::file_size(logPath, ec) > 1024 * 1024) {
            std::filesystem::rename(logPath, logPath.string() + ".old", ec);
        }
        std::ofstream out(logPath, std::ios::app);
        if (out) out << line << "\n";
    }

    void RecordFlightEvents(double nowSec,
                            const WireFrame &wf,
                            const RoutingDecision &route,
                            const AimResult aims[2],
                            const ControllerButtonState btns[2],
                            const uint32_t dorsalMask[2]) {
        char buf[320];
        for (int s = 0; s < 2; ++s) {
            const char *sideName = (s == 1) ? "RIGHT" : "LEFT";
            const WireHand &wh = wf.hands[s];
            const bool inZone = btns[s].in_active_zone;

            if (inZone != prev_log_zone_[s]) {
                std::snprintf(buf, sizeof(buf),
                    "[%.2fs] %s %s (tracked=%d stereo=%d conf=%.2f pos=%.2f,%.2f,%.2f)",
                    nowSec, sideName, inZone ? "ZONE_ENTER" : "ZONE_EXIT",
                    int(wh.tracked), int(wh.stereo), wh.confidence,
                    wh.pts[5][0], wh.pts[5][1], wh.pts[5][2]);
                AppendEventLog(buf);
                prev_log_zone_[s] = inZone;
            }
            if (btns[s].trigger_click != prev_log_trig_[s]) {
                std::snprintf(buf, sizeof(buf),
                    "[%.2fs] %s TRIGGER_%s (pinch_d=%.1fmm frozen=%d drag=%d pos=%.2f,%.2f,%.2f)",
                    nowSec, sideName, btns[s].trigger_click ? "CLICK" : "RELEASE",
                    wh.pinch_d[0] * 1000.f, int(aims[s].frozen_for_pinch), int(aims[s].dragging),
                    wh.pts[8][0], wh.pts[8][1], wh.pts[8][2]);
                AppendEventLog(buf);
                prev_log_trig_[s] = btns[s].trigger_click;
            }
            if (dorsalMask[s] != prev_log_dorsal_[s]) {
                std::snprintf(buf, sizeof(buf), "[%.2fs] %s DORSAL_BTN mask=0x%x", nowSec, sideName, dorsalMask[s]);
                AppendEventLog(buf);
                prev_log_dorsal_[s] = dorsalMask[s];
            }
            if (route.physical_busy[s] != prev_log_phys_[s]) {
                std::snprintf(buf, sizeof(buf), "[%.2fs] %s PHYSICAL_%s (virt_connected=%d)",
                    nowSec, sideName, route.physical_busy[s] ? "BUSY_YIELD" : "IDLE_RESUME",
                    int(route.virtual_connected[s]));
                AppendEventLog(buf);
                prev_log_phys_[s] = route.physical_busy[s];
            }
        }
        if (nowSec - last_summary_log_sec_ >= 5.0) {
            last_summary_log_sec_ = nowSec;
            std::snprintf(buf, sizeof(buf),
                "[%.2fs] SUMMARY pkts=%llu sender=%s aim=%s mode=%s virt=(%d,%d) zone=(%d,%d) trig=(%.2f,%.2f)",
                nowSec, static_cast<unsigned long long>(packets_received_), last_sender_ip_,
                AimModeName(settings_.aim_mode), HandModeName(settings_.hand_mode),
                int(route.virtual_connected[0]), int(route.virtual_connected[1]),
                int(btns[0].in_active_zone), int(btns[1].in_active_zone),
                btns[0].trigger_value, btns[1].trigger_value);
            AppendEventLog(buf);
        }
    }

    Settings settings_{};
    VirtualController *left_ = nullptr;
    VirtualController *right_ = nullptr;

    AimStabilizer stabilizers_[2]{};
    GestureEngine gestures_[2]{};
    ControllerRouter router_{};
    EyeBlinkHook blink_hook_{};

    intptr_t udp_sock_ = -1;
    uint64_t latest_seq_ = 0;
    uint64_t packets_received_ = 0;
    uint64_t snapshot_seq_ = 0;
    uint64_t telemetry_seq_ = 0;
    WireFrame latest_frame_{};
    double last_frame_sec_ = -10.0;
    double last_hello_sec_ = -10.0;
    double last_settings_reload_ = -10.0;
    double last_dorsal_poll_ = -10.0;
    double last_telemetry_write_ = -10.0;
    char last_sender_ip_[40] = "waiting";

    uint32_t cached_dorsal_mask_[2] = {0, 0};
    uint32_t prev_dorsal_mask_[2] = {0, 0};

    bool prev_log_zone_[2] = {false, false};
    bool prev_log_trig_[2] = {false, false};
    bool prev_log_phys_[2] = {false, false};
    uint32_t prev_log_dorsal_[2] = {0, 0};
    double last_summary_log_sec_ = -10.0;

    std::deque<std::pair<double, Pose3D>> hmd_history_;
};

FrameHandsDriverProvider g_driverProvider;

}  // namespace
}  // namespace fh

FH_DRIVER_EXPORT void *HmdDriverFactory(const char *pInterfaceName, int *pReturnCode) {
    if (std::strcmp(pInterfaceName, vr::IServerTrackedDeviceProvider_Version) == 0) {
        return &fh::g_driverProvider;
    }
    if (pReturnCode) *pReturnCode = vr::VRInitError_Init_InterfaceNotFound;
    return nullptr;
}
