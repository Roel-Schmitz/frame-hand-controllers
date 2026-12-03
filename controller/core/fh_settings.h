#pragma once

#include <cstdint>
#include <string>

namespace fh {

enum class AimMode : int {
    FingerIndex    = 0,  // Default: shoots straight out of Index fingertip along two end digits (PIP->DIP->TIP)
    FingerMiddle   = 1,  // Middle fingertip distal ray
    FingerRing     = 2,  // Ring fingertip distal ray
    FingerPinky    = 3,  // Pinky fingertip distal ray
    FingerThumb    = 4,  // Thumb tip distal ray
    HeadGaze       = 5,  // Head-turn dot pointer (follows HMD gaze; hand gestures still click)
    KnuckleShoulder = 6  // Classic shoulder-through-knuckle ray
};

enum class HandMode : int {
    BothHands     = 0,
    RightHandOnly = 1,
    LeftHandOnly  = 2
};

enum class SwitchingPolicy : int {
    AutoYield = 0,  // Yield virtual hand when physical controller on that side moves / approaches palm
    Manual    = 1,  // Strictly obey per-controller toggles in dashboard
    AlwaysOn  = 2   // Keep enabled virtual hands connected regardless of physical controller state
};

enum class SwapGesture : int {
    PalmDoublePinch = 0,  // Palm facing headset + double index pinch within 480 ms
    WristFlip       = 1,  // Quick pronation -> supination -> pronation flip
    Disabled        = 2
};

struct Settings {
    bool virtual_left_enabled   = true;
    bool virtual_right_enabled  = true;
    bool physical_left_enabled  = true;
    bool physical_right_enabled = true;

    SwitchingPolicy switching_policy = SwitchingPolicy::AutoYield;
    bool force_mute_physical = false;  // Opt-in IVRServerDriverHost pose/input mute for disabled physical controllers

    HandMode hand_mode = HandMode::BothHands;
    SwapGesture swap_gesture = SwapGesture::PalmDoublePinch;
    bool controller_toggle_gesture = true;  // Both-palms double-pinch toggles virtual controllers on/off

    AimMode aim_mode = AimMode::FingerIndex;
    int smoothness = 62;                    // 0..100 (higher default for steadier laser)
    bool pinch_stabilization = true;        // Freezes aim ray as fingers close so pinch never pulls laser off buttons
    float pinch_begin_m = 0.020f;           // Firm intentional thumb-index contact (20 mm)
    float pinch_end_m   = 0.033f;           // Clean release hysteresis (33 mm)

    bool full_gestures_enabled  = false;    // Off by default so extra curled fingers don't fire multiple actions at once
    bool dorsal_buttons_enabled = true;     // Back-of-hand virtual buttons poked by opposite index finger
    bool eye_blink_enabled      = false;    // Experimental OSC 9015 per-eye wink/blink hook (off by default)

    std::string headset_ip = "10.35.78.1";  // Direct Steam Frame AP link; falls back to LAN / broadcast automatically
    uint16_t data_port  = 19470;
    uint16_t hello_port = 19471;
};

// Shared live state written by driver / overlay for UI telemetry & dorsal button presses
#pragma pack(push, 1)
struct SharedTelemetry {
    uint32_t magic = 0x4648544D;  // "FHTM"
    uint32_t version = 1;
    uint64_t seq = 0;
    uint8_t  bridge_connected = 0;
    uint8_t  hand_tracked[2] = {};
    uint8_t  virtual_active[2] = {};
    uint8_t  physical_busy[2] = {};
    uint8_t  active_single_side = 1;  // 0=left, 1=right when in single-hand mode
    uint8_t  eye_blink_valid = 0;
    uint8_t  reserved[3] = {};
    float    trigger_val[2] = {};
    float    grip_val[2] = {};
    uint32_t button_mask[2] = {};     // bit0=trigClick, bit1=A/X, bit2=B/Y, bit3=Sys, bit4=Grip, bit5=Stick
    uint64_t packets_received = 0;
    char     last_sender_ip[40] = {};
};

// Dorsal virtual button poke state written by overlay -> read by driver
struct DorsalInputState {
    uint32_t magic = 0x46484442;  // "FHDB"
    uint64_t timestamp_ms = 0;
    // Per hand whose buttons are being pressed: bit0=A/X, bit1=B/Y, bit2=Sys/Menu, bit3=SwapHand
    uint32_t pressed_mask[2] = {};
};
#pragma pack(pop)

std::string DefaultDataDir();
std::string DefaultSettingsPath();
std::string DefaultTelemetryPath();
std::string DefaultDorsalStatePath();

bool LoadSettings(Settings &out, const std::string &path = DefaultSettingsPath());
bool SaveSettings(const Settings &s, const std::string &path = DefaultSettingsPath());

const char *AimModeName(AimMode m);
const char *HandModeName(HandMode m);
const char *SwitchingPolicyName(SwitchingPolicy p);
const char *SwapGestureName(SwapGesture g);

}  // namespace fh
