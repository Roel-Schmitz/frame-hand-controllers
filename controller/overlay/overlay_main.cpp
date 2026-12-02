#include "core/dorsal_hit_test.h"
#include "core/fh_settings.h"
#include "core/live_snapshot.h"
#include "core/vec_math.h"

#include <openvr.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#else
#include <unistd.h>
#endif

#define STB_TRUETYPE_IMPLEMENTATION
#include "assets/stb_truetype.h"

namespace {

using namespace fh;

struct RGBA { uint8_t r, g, b, a; };
struct Box {
    int x0, y0, x1, y1;
    bool Contains(float x, float y) const { return x >= x0 && x < x1 && y >= y0 && y < y1; }
};

class Canvas {
public:
    int w = 0, h = 0;
    std::vector<uint8_t> px;

    Canvas(int width, int height) : w(width), h(height), px(size_t(width * height * 4), 0) {}

    void Clear(RGBA c) {
        for (size_t i = 0; i < px.size(); i += 4) {
            px[i] = c.r; px[i + 1] = c.g; px[i + 2] = c.b; px[i + 3] = c.a;
        }
    }

    void RoundRect(Box b, int radius, RGBA c) {
        const int x0 = std::max(0, b.x0), x1 = std::min(w, b.x1);
        const int y0 = std::max(0, b.y0), y1 = std::min(h, b.y1);
        for (int y = y0; y < y1; ++y) {
            for (int x = x0; x < x1; ++x) {
                const int dx = (x < b.x0 + radius) ? (b.x0 + radius - x - 1)
                             : (x >= b.x1 - radius) ? (x - (b.x1 - radius)) : 0;
                const int dy = (y < b.y0 + radius) ? (b.y0 + radius - y - 1)
                             : (y >= b.y1 - radius) ? (y - (b.y1 - radius)) : 0;
                if (dx * dx + dy * dy > radius * radius) continue;
                const size_t i = size_t((y * w + x) * 4);
                px[i] = c.r; px[i + 1] = c.g; px[i + 2] = c.b; px[i + 3] = c.a;
            }
        }
    }
};

class FontRenderer {
public:
    std::vector<uint8_t> bytes;
    stbtt_fontinfo info{};
    bool ready = false;

    void Load(const std::filesystem::path &exeDir) {
        const std::filesystem::path candidates[] = {
            exeDir / "InterVariable.ttf",
            exeDir / "../dashboard/assets/InterVariable.ttf",
            exeDir / "../../dashboard/assets/InterVariable.ttf"
        };
        for (const auto &p : candidates) {
            std::error_code ec;
            if (!std::filesystem::exists(p, ec)) continue;
            std::ifstream f(p, std::ios::binary);
            bytes.assign(std::istreambuf_iterator<char>(f), {});
            if (!bytes.empty() && stbtt_InitFont(&info, bytes.data(), 0)) {
                ready = true;
                return;
            }
        }
    }

    void Draw(Canvas &cv, int x0, int y0, const std::string &text, int pixelHeight, RGBA color) const {
        if (!ready) return;
        const float scale = stbtt_ScaleForPixelHeight(&info, float(pixelHeight));
        int ascent = 0, descent = 0, lineGap = 0;
        stbtt_GetFontVMetrics(&info, &ascent, &descent, &lineGap);
        const int baseline = y0 + int(std::lround(ascent * scale));
        float pen = float(x0);
        for (unsigned char ch : text) {
            int bw = 0, bh = 0, ox = 0, oy = 0;
            unsigned char *bmp = stbtt_GetCodepointBitmap(&info, 0, scale, ch, &bw, &bh, &ox, &oy);
            if (bmp) {
                for (int r = 0; r < bh; ++r) {
                    for (int c = 0; c < bw; ++c) {
                        const int px = int(std::lround(pen)) + ox + c;
                        const int py = baseline + oy + r;
                        if (px < 0 || px >= cv.w || py < 0 || py >= cv.h) continue;
                        const int a = (bmp[r * bw + c] * color.a) / 255;
                        const size_t idx = size_t((py * cv.w + px) * 4);
                        cv.px[idx + 0] = uint8_t((cv.px[idx + 0] * (255 - a) + color.r * a) / 255);
                        cv.px[idx + 1] = uint8_t((cv.px[idx + 1] * (255 - a) + color.g * a) / 255);
                        cv.px[idx + 2] = uint8_t((cv.px[idx + 2] * (255 - a) + color.b * a) / 255);
                        cv.px[idx + 3] = uint8_t(std::min(255, int(cv.px[idx + 3]) + a));
                    }
                }
                stbtt_FreeBitmap(bmp, nullptr);
            }
            int adv = 0, lsb = 0;
            stbtt_GetCodepointHMetrics(&info, ch, &adv, &lsb);
            pen += adv * scale;
        }
    }
};

std::filesystem::path ExecutablePath() {
#ifdef _WIN32
    char buf[MAX_PATH]{};
    GetModuleFileNameA(nullptr, buf, MAX_PATH);
    return std::filesystem::path(buf);
#else
    return std::filesystem::read_symlink("/proc/self/exe");
#endif
}

vr::HmdMatrix34_t PoseToMatrix34(const Pose3D &p) {
    const Vec3 x = Rotate(p.rot, {1.0, 0.0, 0.0});
    const Vec3 y = Rotate(p.rot, {0.0, 1.0, 0.0});
    const Vec3 z = Rotate(p.rot, {0.0, 0.0, 1.0});
    return vr::HmdMatrix34_t{{{float(x.x), float(y.x), float(z.x), float(p.pos.x)},
                              {float(x.y), float(y.y), float(z.y), float(p.pos.y)},
                              {float(x.z), float(y.z), float(z.z), float(p.pos.z)}}};
}

bool ReadTelemetry(SharedTelemetry &out) {
    std::ifstream f(DefaultTelemetryPath(), std::ios::binary);
    if (!f) return false;
    SharedTelemetry tmp{};
    if (!f.read(reinterpret_cast<char *>(&tmp), sizeof(tmp))) return false;
    if (tmp.magic != 0x4648544D) return false;
    out = tmp;
    return true;
}

bool ReadSnapshot(LiveHandSnapshot &out) {
    std::ifstream f(DefaultLiveSnapshotPath(), std::ios::binary);
    if (!f) return false;
    LiveHandSnapshot tmp{};
    if (!f.read(reinterpret_cast<char *>(&tmp), sizeof(tmp))) return false;
    if (tmp.magic != 0x46484C53 || (tmp.seq & 1u)) return false;
    out = tmp;
    return true;
}

void WriteDorsalState(uint64_t nowMs, const uint32_t mask[2]) {
    DorsalInputState st{};
    st.timestamp_ms = nowMs;
    st.pressed_mask[0] = mask[0];
    st.pressed_mask[1] = mask[1];
    std::ofstream f(DefaultDorsalStatePath(), std::ios::binary | std::ios::trunc);
    if (f) f.write(reinterpret_cast<const char *>(&st), sizeof(st));
}

// Dashboard interactive hit boxes (1200 x 1480)
constexpr int kDashW = 1200, kDashH = 1480;
constexpr Box kBtnVirtL{48,  210, 584, 300};
constexpr Box kBtnVirtR{616, 210, 1152, 300};
constexpr Box kBtnPhysL{48,  316, 584, 406};
constexpr Box kBtnPhysR{616, 316, 1152, 406};
constexpr Box kBtnForceMute{48, 422, 1152, 496};

constexpr Box kBtnPolAuto{48,  566, 396, 642};
constexpr Box kBtnPolMan{412,  566, 788, 642};
constexpr Box kBtnPolAlw{804,  566, 1152, 642};

constexpr Box kBtnHandBoth{48,  712, 396, 788};
constexpr Box kBtnHandRight{412, 712, 788, 788};
constexpr Box kBtnHandLeft{804,  712, 1152, 788};
constexpr Box kBtnSwapCycle{48,  802, 1152, 874};

constexpr Box kAimBoxes[7] = {
    {48,  944, 260, 1016},   // Index
    {272, 944, 494, 1016},   // Middle
    {506, 944, 696, 1016},   // Ring
    {708, 944, 910, 1016},   // Pinky
    {922, 944, 1152, 1016},  // Thumb
    {48,  1028, 592, 1100},  // Head Gaze Dot
    {608, 1028, 1152, 1100}  // Shoulder Ray
};

constexpr Box kBtnPinchStab{48,  1168, 584, 1244};
constexpr Box kBtnFullGest{616, 1168, 1152, 1244};
constexpr Box kBtnDorsal{48,  1258, 584, 1334};
constexpr Box kBtnBlink{616, 1258, 1152, 1334};
constexpr Box kSliderSmooth{280, 1372, 1140, 1434};

void RenderDashboard(Canvas &cv, const FontRenderer &font, const Settings &s, const SharedTelemetry &tm) {
    const RGBA bg{14, 20, 26, 250};
    const RGBA card{24, 34, 44, 255};
    const RGBA activeTeal{46, 174, 156, 255};
    const RGBA inactiveBtn{42, 56, 68, 255};
    const RGBA warnAmber{214, 138, 54, 255};
    const RGBA txtWhite{238, 245, 248, 255};
    const RGBA txtMuted{152, 174, 188, 255};

    cv.Clear(bg);
    font.Draw(cv, 48, 34, "FRAMEHANDS VIRTUAL CONTROLLERS", 36, txtWhite);

    // Status Banner
    cv.RoundRect({48, 92, 1152, 166}, 14, card);
    const std::string linkStr = tm.bridge_connected
        ? (std::string("STREAM: LIVE (") + tm.last_sender_ip + ")  |  PKTS: " + std::to_string(tm.packets_received))
        : "STREAM: WAITING FOR STEAM FRAME HAND BRIDGE...";
    font.Draw(cv, 68, 104, linkStr, 22, tm.bridge_connected ? RGBA{104, 228, 190, 255} : warnAmber);

    char handLine[192];
    std::snprintf(handLine, sizeof(handLine),
                  "LEFT: %s / %s (Trig %.0f%%)    |    RIGHT: %s / %s (Trig %.0f%%)",
                  tm.hand_tracked[0] ? "SEEN" : "NO HAND",
                  tm.virtual_active[0] ? "ACTIVE" : (tm.physical_busy[0] ? "YIELDED" : "OFF"),
                  tm.trigger_val[0] * 100.f,
                  tm.hand_tracked[1] ? "SEEN" : "NO HAND",
                  tm.virtual_active[1] ? "ACTIVE" : (tm.physical_busy[1] ? "YIELDED" : "OFF"),
                  tm.trigger_val[1] * 100.f);
    font.Draw(cv, 68, 134, handLine, 20, txtMuted);

    auto drawToggle = [&](Box b, const std::string &label, bool on, RGBA onCol = {46, 174, 156, 255}) {
        cv.RoundRect(b, 14, on ? onCol : inactiveBtn);
        font.Draw(cv, b.x0 + 24, b.y0 + (b.y1 - b.y0 - 26) / 2, label + (on ? ": ON" : ": OFF"), 25, txtWhite);
    };
    auto drawChoice = [&](Box b, const std::string &label, bool selected) {
        cv.RoundRect(b, 12, selected ? activeTeal : inactiveBtn);
        font.Draw(cv, b.x0 + 20, b.y0 + (b.y1 - b.y0 - 24) / 2, label, 23, txtWhite);
    };

    font.Draw(cv, 48, 178, "CONTROLLERS", 20, txtMuted);
    drawToggle(kBtnVirtL, "VIRTUAL HAND LEFT", s.virtual_left_enabled);
    drawToggle(kBtnVirtR, "VIRTUAL HAND RIGHT", s.virtual_right_enabled);
    drawToggle(kBtnPhysL, "PHYSICAL FRAME LEFT", s.physical_left_enabled);
    drawToggle(kBtnPhysR, "PHYSICAL FRAME RIGHT", s.physical_right_enabled);
    drawToggle(kBtnForceMute, "HARD-MUTE DISABLED PHYSICAL CONTROLLERS (DRIVER HOOK)", s.force_mute_physical, warnAmber);

    font.Draw(cv, 48, 534, "SWITCHING POLICY", 20, txtMuted);
    drawChoice(kBtnPolAuto, "AUTO-YIELD", s.switching_policy == SwitchingPolicy::AutoYield);
    drawChoice(kBtnPolMan,  "MANUAL",     s.switching_policy == SwitchingPolicy::Manual);
    drawChoice(kBtnPolAlw,  "ALWAYS ON",  s.switching_policy == SwitchingPolicy::AlwaysOn);

    font.Draw(cv, 48, 680, "HAND MODE & SWAP GESTURE", 20, txtMuted);
    drawChoice(kBtnHandBoth,  "BOTH HANDS", s.hand_mode == HandMode::BothHands);
    drawChoice(kBtnHandRight, "RIGHT ONLY", s.hand_mode == HandMode::RightHandOnly);
    drawChoice(kBtnHandLeft,  "LEFT ONLY",  s.hand_mode == HandMode::LeftHandOnly);
    cv.RoundRect(kBtnSwapCycle, 12, card);
    font.Draw(cv, kBtnSwapCycle.x0 + 24, kBtnSwapCycle.y0 + 22,
              std::string("SINGLE-HAND SWAP GESTURE (CLICK TO CYCLE):  ") + SwapGestureName(s.swap_gesture), 23, txtWhite);

    font.Draw(cv, 48, 912, "AIM POINTER SOURCE (DISTAL FINGER TIP OR HEAD GAZE DOT)", 20, txtMuted);
    const char *aimLabels[7] = {"INDEX", "MIDDLE", "RING", "PINKY", "THUMB", "HEAD GAZE DOT POINTER", "SHOULDER-KNUCKLE RAY"};
    for (int i = 0; i < 7; ++i) {
        drawChoice(kAimBoxes[i], aimLabels[i], static_cast<int>(s.aim_mode) == i);
    }

    font.Draw(cv, 48, 1136, "INPUT FEATURES", 20, txtMuted);
    drawToggle(kBtnPinchStab, "PINCH STABILIZATION", s.pinch_stabilization);
    drawToggle(kBtnFullGest,  "FULL GESTURE MATRIX", s.full_gestures_enabled);
    drawToggle(kBtnDorsal,    "BACK-OF-HAND BUTTONS", s.dorsal_buttons_enabled);
    drawToggle(kBtnBlink,     "EYE WINK CLICK (EXP)", s.eye_blink_enabled, warnAmber);

    // Smoothness slider
    font.Draw(cv, 48, 1388, "SMOOTHING: " + std::to_string(s.smoothness) + "%", 23, txtWhite);
    cv.RoundRect(kSliderSmooth, 14, card);
    const int fillW = int((kSliderSmooth.x1 - kSliderSmooth.x0) * (std::clamp(s.smoothness, 0, 100) / 100.0));
    if (fillW > 8) {
        cv.RoundRect({kSliderSmooth.x0, kSliderSmooth.y0, kSliderSmooth.x0 + fillW, kSliderSmooth.y1}, 14, activeTeal);
    }
}

void RenderDorsalPanel(Canvas &cv, const FontRenderer &font, int side, int hovered, uint32_t pressedMask) {
    cv.Clear({10, 16, 22, 215});
    const char *labelsRight[4] = {"A", "B", "SYS", "SWAP"};
    const char *labelsLeft[4]  = {"X", "Y", "SYS", "SWAP"};
    const char **labels = (side == 1) ? labelsRight : labelsLeft;

    const Box boxes[4] = {
        {10,  10,  123, 123},  // Top-left (0)
        {133, 10,  246, 123},  // Top-right (1)
        {10,  133, 123, 246},  // Bottom-left (2)
        {133, 133, 246, 246}   // Bottom-right (3)
    };
    for (int i = 0; i < 4; ++i) {
        const bool down = (pressedMask & (1u << i)) != 0;
        const bool hov  = (hovered == i);
        const RGBA col = down ? RGBA{72, 232, 184, 245}
                       : hov  ? RGBA{48, 128, 168, 235}
                              : RGBA{30, 44, 58, 225};
        cv.RoundRect(boxes[i], 18, col);
        const int fontSize = (i < 2) ? 38 : 26;
        const int textX = boxes[i].x0 + (i < 2 ? 42 : 22);
        const int textY = boxes[i].y0 + (i < 2 ? 36 : 42);
        font.Draw(cv, textX, textY, labels[i], fontSize, {245, 250, 252, 255});
    }
}

bool HandleDashboardClick(float px, float py, Settings &s) {
    if (kBtnVirtL.Contains(px, py)) { s.virtual_left_enabled = !s.virtual_left_enabled; return true; }
    if (kBtnVirtR.Contains(px, py)) { s.virtual_right_enabled = !s.virtual_right_enabled; return true; }
    if (kBtnPhysL.Contains(px, py)) { s.physical_left_enabled = !s.physical_left_enabled; return true; }
    if (kBtnPhysR.Contains(px, py)) { s.physical_right_enabled = !s.physical_right_enabled; return true; }
    if (kBtnForceMute.Contains(px, py)) { s.force_mute_physical = !s.force_mute_physical; return true; }

    if (kBtnPolAuto.Contains(px, py)) { s.switching_policy = SwitchingPolicy::AutoYield; return true; }
    if (kBtnPolMan.Contains(px, py))  { s.switching_policy = SwitchingPolicy::Manual; return true; }
    if (kBtnPolAlw.Contains(px, py))  { s.switching_policy = SwitchingPolicy::AlwaysOn; return true; }

    if (kBtnHandBoth.Contains(px, py))  { s.hand_mode = HandMode::BothHands; return true; }
    if (kBtnHandRight.Contains(px, py)) { s.hand_mode = HandMode::RightHandOnly; return true; }
    if (kBtnHandLeft.Contains(px, py))  { s.hand_mode = HandMode::LeftHandOnly; return true; }
    if (kBtnSwapCycle.Contains(px, py)) {
        s.swap_gesture = static_cast<SwapGesture>((static_cast<int>(s.swap_gesture) + 1) % 3);
        return true;
    }
    for (int i = 0; i < 7; ++i) {
        if (kAimBoxes[i].Contains(px, py)) {
            s.aim_mode = static_cast<AimMode>(i);
            return true;
        }
    }
    if (kBtnPinchStab.Contains(px, py)) { s.pinch_stabilization = !s.pinch_stabilization; return true; }
    if (kBtnFullGest.Contains(px, py))  { s.full_gestures_enabled = !s.full_gestures_enabled; return true; }
    if (kBtnDorsal.Contains(px, py))    { s.dorsal_buttons_enabled = !s.dorsal_buttons_enabled; return true; }
    if (kBtnBlink.Contains(px, py))     { s.eye_blink_enabled = !s.eye_blink_enabled; return true; }
    if (kSliderSmooth.Contains(px, py)) {
        const float frac = (px - kSliderSmooth.x0) / float(kSliderSmooth.x1 - kSliderSmooth.x0);
        s.smoothness = std::clamp(int(std::lround(frac * 100.f)), 0, 100);
        return true;
    }
    return false;
}

int RegisterManifest() {
    const auto exe = ExecutablePath();
    const auto manifestPath = exe.parent_path() / "framehands-overlay.vrmanifest";
    {
        std::ofstream out(manifestPath, std::ios::trunc);
        std::string escaped = exe.string();
        std::string jsonPath;
        for (char c : escaped) {
            if (c == '\\') jsonPath += "\\\\";
            else jsonPath += c;
        }
        out << "{\n"
            << "  \"source\": \"builtin\",\n"
            << "  \"applications\": [\n"
            << "    {\n"
            << "      \"app_key\": \"framehands.controller.overlay\",\n"
            << "      \"launch_type\": \"binary\",\n"
#ifdef _WIN32
            << "      \"binary_path_windows\": \"" << jsonPath << "\",\n"
#else
            << "      \"binary_path_linux\": \"" << jsonPath << "\",\n"
            << "      \"binary_path_linux_arm\": \"" << jsonPath << "\",\n"
#endif
            << "      \"is_dashboard_overlay\": true,\n"
            << "      \"strings\": {\n"
            << "        \"en_us\": {\n"
            << "          \"name\": \"FrameHands Controllers\",\n"
            << "          \"description\": \"In-game virtual hand controllers and back-of-hand buttons\"\n"
            << "        }\n"
            << "      }\n"
            << "    }\n"
            << "  ]\n"
            << "}\n";
    }

    vr::EVRInitError err = vr::VRInitError_None;
    vr::VR_Init(&err, vr::VRApplication_Utility);
    if (err != vr::VRInitError_None) {
        std::fprintf(stderr, "framehands-overlay: manifest written to %s (SteamVR offline: %s)\n",
                     manifestPath.string().c_str(), vr::VR_GetVRInitErrorAsEnglishDescription(err));
        return 0;
    }
    vr::VRApplications()->AddApplicationManifest(manifestPath.string().c_str(), false);
    vr::VRApplications()->SetApplicationAutoLaunch("framehands.controller.overlay", true);
    vr::VR_Shutdown();
    std::printf("Registered framehands.controller.overlay auto-launch in SteamVR.\n");
    return 0;
}

}  // namespace

int main(int argc, char **argv) {
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--register") == 0) {
            return RegisterManifest();
        }
    }

    vr::EVRInitError err = vr::VRInitError_None;
    vr::VR_Init(&err, vr::VRApplication_Overlay);
    if (err != vr::VRInitError_None) {
        std::fprintf(stderr, "framehands-overlay: VR_Init failed: %s\n",
                     vr::VR_GetVRInitErrorAsEnglishDescription(err));
        return 1;
    }

    FontRenderer font;
    font.Load(ExecutablePath().parent_path());

    Settings settings{};
    if (!LoadSettings(settings)) SaveSettings(settings);

    // 1. Create SteamVR Dashboard Tab Overlay
    vr::VROverlayHandle_t dashMain = vr::k_ulOverlayHandleInvalid;
    vr::VROverlayHandle_t dashThumb = vr::k_ulOverlayHandleInvalid;
    vr::VROverlay()->CreateDashboardOverlay("framehands.controller.dashboard", "FrameHands", &dashMain, &dashThumb);
    if (dashMain != vr::k_ulOverlayHandleInvalid) {
        vr::VROverlay()->SetOverlayWidthInMeters(dashMain, 2.2f);
        vr::VROverlay()->SetOverlayInputMethod(dashMain, vr::VROverlayInputMethod_Mouse);
        vr::HmdVector2_t mouseScale{float(kDashW), float(kDashH)};
        vr::VROverlay()->SetOverlayMouseScale(dashMain, &mouseScale);
    }

    // 2. Create Back-of-Hand Dorsal Button Overlays (Left = 0, Right = 1)
    vr::VROverlayHandle_t dorsalOvr[2] = {vr::k_ulOverlayHandleInvalid, vr::k_ulOverlayHandleInvalid};
    vr::VROverlay()->CreateOverlay("framehands.dorsal.left", "FrameHands Dorsal Left", &dorsalOvr[0]);
    vr::VROverlay()->CreateOverlay("framehands.dorsal.right", "FrameHands Dorsal Right", &dorsalOvr[1]);
    for (int s = 0; s < 2; ++s) {
        if (dorsalOvr[s] != vr::k_ulOverlayHandleInvalid) {
            vr::VROverlay()->SetOverlayWidthInMeters(dorsalOvr[s], 0.048f);
            vr::VROverlay()->HideOverlay(dorsalOvr[s]);
        }
    }

    Canvas dashCanvas(kDashW, kDashH);
    Canvas dorsalCanvas[2] = {Canvas(256, 256), Canvas(256, 256)};
    DorsalHitTester dorsalTester[2]{};
    int lastHovered[2] = {-2, -2};
    uint32_t lastPressed[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};

    SharedTelemetry tm{};
    bool dashDirty = true;
    auto lastDashRefresh = std::chrono::steady_clock::now() - std::chrono::seconds(2);

    while (true) {
        const auto nowTp = std::chrono::steady_clock::now();
        const uint64_t nowMs = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(nowTp.time_since_epoch()).count());

        // Poll dashboard mouse events
        vr::VREvent_t ev{};
        if (dashMain != vr::k_ulOverlayHandleInvalid) {
            while (vr::VROverlay()->PollNextOverlayEvent(dashMain, &ev, sizeof(ev))) {
                if (ev.eventType == vr::VREvent_Quit) goto shutdown_clean;
                if (ev.eventType == vr::VREvent_MouseButtonDown) {
                    const float mx = ev.data.mouse.x;
                    // OpenVR mouse Y can be bottom-up in raw texture overlays; check and normalize
                    const float my = float(kDashH) - ev.data.mouse.y;
                    LoadSettings(settings);
                    if (HandleDashboardClick(mx, my, settings) || HandleDashboardClick(mx, ev.data.mouse.y, settings)) {
                        SaveSettings(settings);
                        dashDirty = true;
                    }
                }
            }
        }
        while (vr::VRSystem()->PollNextEvent(&ev, sizeof(ev))) {
            if (ev.eventType == vr::VREvent_Quit) goto shutdown_clean;
        }

        const bool dashVis = dashMain != vr::k_ulOverlayHandleInvalid && vr::VROverlay()->IsOverlayVisible(dashMain);
        if (dashVis && (dashDirty || std::chrono::duration<double>(nowTp - lastDashRefresh).count() >= 0.20)) {
            LoadSettings(settings);
            ReadTelemetry(tm);
            RenderDashboard(dashCanvas, font, settings, tm);
            // Flip vertically for OpenVR SetOverlayRaw bottom-left UV convention if needed:
            // Note: stb_truetype top-down matches framehands-dashboard.cpp when uploaded top-down ONLY if flipped or matched.
            std::vector<uint8_t> flipped(dashCanvas.px.size());
            const size_t stride = size_t(kDashW * 4);
            for (int y = 0; y < kDashH; ++y) {
                std::memcpy(&flipped[size_t(y) * stride], &dashCanvas.px[size_t(kDashH - 1 - y) * stride], stride);
            }
            vr::VROverlay()->SetOverlayRaw(dashMain, flipped.data(), kDashW, kDashH, 4);
            dashDirty = false;
            lastDashRefresh = nowTp;
        }

        // Update Back-of-Hand Virtual Buttons
        uint32_t outDorsalMask[2] = {0, 0};
        LiveHandSnapshot snap{};
        const bool snapValid = settings.dorsal_buttons_enabled && ReadSnapshot(snap) &&
                               (nowMs >= snap.timestamp_ms && (nowMs - snap.timestamp_ms) <= 250);
        for (int s = 0; s < 2; ++s) {
            if (dorsalOvr[s] == vr::k_ulOverlayHandleInvalid) continue;
            if (!snapValid) {
                vr::VROverlay()->HideOverlay(dorsalOvr[s]);
                continue;
            }
            const DorsalPanelState dst = dorsalTester[s].Step(
                s, snap.frame.hands[s], snap.frame.hands[1 - s], snap.capture_hmd);
            if (!dst.visible) {
                vr::VROverlay()->HideOverlay(dorsalOvr[s]);
                continue;
            }
            outDorsalMask[s] = dst.pressed_mask;
            const vr::HmdMatrix34_t mat = PoseToMatrix34(dst.world_pose);
            vr::VROverlay()->SetOverlayTransformAbsolute(dorsalOvr[s], vr::TrackingUniverseRawAndUncalibrated, &mat);
            if (dst.hovered_btn != lastHovered[s] || dst.pressed_mask != lastPressed[s]) {
                lastHovered[s] = dst.hovered_btn;
                lastPressed[s] = dst.pressed_mask;
                RenderDorsalPanel(dorsalCanvas[s], font, s, dst.hovered_btn, dst.pressed_mask);
                std::vector<uint8_t> flipped(dorsalCanvas[s].px.size());
                for (int y = 0; y < 256; ++y) {
                    std::memcpy(&flipped[size_t(y) * 1024], &dorsalCanvas[s].px[size_t(255 - y) * 1024], 1024);
                }
                vr::VROverlay()->SetOverlayRaw(dorsalOvr[s], flipped.data(), 256, 256, 4);
            }
            vr::VROverlay()->ShowOverlay(dorsalOvr[s]);
        }
        if (settings.dorsal_buttons_enabled) {
            WriteDorsalState(nowMs, outDorsalMask);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(14));
    }

shutdown_clean:
    vr::VR_Shutdown();
    return 0;
}
