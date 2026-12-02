#include "core/fh_settings.h"

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace fh {

std::string DefaultDataDir() {
#ifdef _WIN32
    if (const char *localAppData = std::getenv("LOCALAPPDATA")) {
        return (std::filesystem::path(localAppData) / "FrameHands").string();
    }
    return "C:/Users/Public/FrameHands";
#else
    if (const char *home = std::getenv("HOME")) {
        return (std::filesystem::path(home) / ".config/framehands").string();
    }
    return "/tmp/framehands";
#endif
}

std::string DefaultSettingsPath() {
    return (std::filesystem::path(DefaultDataDir()) / "controller_settings.ini").string();
}

std::string DefaultTelemetryPath() {
#ifdef _WIN32
    return (std::filesystem::path(DefaultDataDir()) / "telemetry.bin").string();
#else
    if (const char *xdg = std::getenv("XDG_RUNTIME_DIR")) {
        return (std::filesystem::path(xdg) / "framehands/telemetry.bin").string();
    }
    return (std::filesystem::path(DefaultDataDir()) / "telemetry.bin").string();
#endif
}

std::string DefaultDorsalStatePath() {
#ifdef _WIN32
    return (std::filesystem::path(DefaultDataDir()) / "dorsal_input.bin").string();
#else
    if (const char *xdg = std::getenv("XDG_RUNTIME_DIR")) {
        return (std::filesystem::path(xdg) / "framehands/dorsal_input.bin").string();
    }
    return (std::filesystem::path(DefaultDataDir()) / "dorsal_input.bin").string();
#endif
}

static std::string Trim(const std::string &s) {
    const auto a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return {};
    const auto b = s.find_last_not_of(" \t\r\n");
    return s.substr(a, b - a + 1);
}

bool LoadSettings(Settings &out, const std::string &path) {
    std::ifstream in(path);
    if (!in) return false;
    std::string line;
    while (std::getline(in, line)) {
        line = Trim(line);
        if (line.empty() || line[0] == '#' || line[0] == ';') continue;
        const auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        const std::string k = Trim(line.substr(0, eq));
        const std::string v = Trim(line.substr(eq + 1));
        auto asBool = [&]() { return v == "1" || v == "true" || v == "on"; };
        auto asInt  = [&](int def) {
            try { return std::stoi(v); } catch (...) { return def; }
        };
        auto asFloat = [&](float def) {
            try { return std::stof(v); } catch (...) { return def; }
        };

        if (k == "virtual_left_enabled") out.virtual_left_enabled = asBool();
        else if (k == "virtual_right_enabled") out.virtual_right_enabled = asBool();
        else if (k == "physical_left_enabled") out.physical_left_enabled = asBool();
        else if (k == "physical_right_enabled") out.physical_right_enabled = asBool();
        else if (k == "switching_policy") out.switching_policy = static_cast<SwitchingPolicy>(std::clamp(asInt(0), 0, 2));
        else if (k == "force_mute_physical") out.force_mute_physical = asBool();
        else if (k == "hand_mode") out.hand_mode = static_cast<HandMode>(std::clamp(asInt(0), 0, 2));
        else if (k == "swap_gesture") out.swap_gesture = static_cast<SwapGesture>(std::clamp(asInt(0), 0, 2));
        else if (k == "controller_toggle_gesture") out.controller_toggle_gesture = asBool();
        else if (k == "aim_mode") out.aim_mode = static_cast<AimMode>(std::clamp(asInt(0), 0, 6));
        else if (k == "smoothness") out.smoothness = std::clamp(asInt(45), 0, 100);
        else if (k == "pinch_stabilization") out.pinch_stabilization = asBool();
        else if (k == "pinch_begin_m") out.pinch_begin_m = std::clamp(asFloat(0.025f), 0.012f, 0.045f);
        else if (k == "pinch_end_m") out.pinch_end_m = std::clamp(asFloat(0.036f), 0.020f, 0.065f);
        else if (k == "full_gestures_enabled") out.full_gestures_enabled = asBool();
        else if (k == "dorsal_buttons_enabled") out.dorsal_buttons_enabled = asBool();
        else if (k == "eye_blink_enabled") out.eye_blink_enabled = asBool();
        else if (k == "headset_ip" && !v.empty()) out.headset_ip = v;
        else if (k == "data_port") out.data_port = static_cast<uint16_t>(std::clamp(asInt(19470), 1024, 65535));
        else if (k == "hello_port") out.hello_port = static_cast<uint16_t>(std::clamp(asInt(19471), 1024, 65535));
    }
    if (out.pinch_end_m < out.pinch_begin_m + 0.005f) {
        out.pinch_end_m = out.pinch_begin_m + 0.008f;
    }
    return true;
}

bool SaveSettings(const Settings &s, const std::string &path) {
    std::error_code ec;
    const std::filesystem::path target(path);
    std::filesystem::create_directories(target.parent_path(), ec);
    const std::filesystem::path tmp = target.string() + ".tmp";
    {
        std::ofstream out(tmp, std::ios::trunc);
        if (!out) return false;
        out << "# FrameHands Virtual Controller Settings\n";
        out << "virtual_left_enabled=" << (s.virtual_left_enabled ? 1 : 0) << "\n";
        out << "virtual_right_enabled=" << (s.virtual_right_enabled ? 1 : 0) << "\n";
        out << "physical_left_enabled=" << (s.physical_left_enabled ? 1 : 0) << "\n";
        out << "physical_right_enabled=" << (s.physical_right_enabled ? 1 : 0) << "\n";
        out << "switching_policy=" << static_cast<int>(s.switching_policy) << "\n";
        out << "force_mute_physical=" << (s.force_mute_physical ? 1 : 0) << "\n";
        out << "hand_mode=" << static_cast<int>(s.hand_mode) << "\n";
        out << "swap_gesture=" << static_cast<int>(s.swap_gesture) << "\n";
        out << "controller_toggle_gesture=" << (s.controller_toggle_gesture ? 1 : 0) << "\n";
        out << "aim_mode=" << static_cast<int>(s.aim_mode) << "\n";
        out << "smoothness=" << s.smoothness << "\n";
        out << "pinch_stabilization=" << (s.pinch_stabilization ? 1 : 0) << "\n";
        out << "pinch_begin_m=" << s.pinch_begin_m << "\n";
        out << "pinch_end_m=" << s.pinch_end_m << "\n";
        out << "full_gestures_enabled=" << (s.full_gestures_enabled ? 1 : 0) << "\n";
        out << "dorsal_buttons_enabled=" << (s.dorsal_buttons_enabled ? 1 : 0) << "\n";
        out << "eye_blink_enabled=" << (s.eye_blink_enabled ? 1 : 0) << "\n";
        out << "headset_ip=" << s.headset_ip << "\n";
        out << "data_port=" << s.data_port << "\n";
        out << "hello_port=" << s.hello_port << "\n";
    }
    std::filesystem::rename(tmp, target, ec);
    if (ec) {
        std::filesystem::copy_file(tmp, target, std::filesystem::copy_options::overwrite_existing, ec);
        std::filesystem::remove(tmp, ec);
    }
    return !ec;
}

const char *AimModeName(AimMode m) {
    switch (m) {
        case AimMode::FingerIndex:     return "INDEX FINGER";
        case AimMode::FingerMiddle:    return "MIDDLE FINGER";
        case AimMode::FingerRing:      return "RING FINGER";
        case AimMode::FingerPinky:     return "PINKY FINGER";
        case AimMode::FingerThumb:     return "THUMB";
        case AimMode::HeadGaze:        return "HEAD GAZE DOT";
        case AimMode::KnuckleShoulder: return "SHOULDER RAY";
    }
    return "INDEX FINGER";
}

const char *HandModeName(HandMode m) {
    switch (m) {
        case HandMode::BothHands:     return "BOTH HANDS";
        case HandMode::RightHandOnly: return "RIGHT ONLY";
        case HandMode::LeftHandOnly:  return "LEFT ONLY";
    }
    return "BOTH HANDS";
}

const char *SwitchingPolicyName(SwitchingPolicy p) {
    switch (p) {
        case SwitchingPolicy::AutoYield: return "AUTO-YIELD";
        case SwitchingPolicy::Manual:    return "MANUAL";
        case SwitchingPolicy::AlwaysOn:  return "ALWAYS ON";
    }
    return "AUTO-YIELD";
}

const char *SwapGestureName(SwapGesture g) {
    switch (g) {
        case SwapGesture::PalmDoublePinch: return "PALM 2X PINCH";
        case SwapGesture::WristFlip:       return "WRIST FLIP";
        case SwapGesture::Disabled:        return "DISABLED";
    }
    return "PALM 2X PINCH";
}

}  // namespace fh
