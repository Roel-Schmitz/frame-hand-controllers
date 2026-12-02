#pragma once

#include <cstdint>
#include <cstring>

namespace fh {

// Single-MTU (< 1472 bytes) UDP/IPC wire frame carrying HMD-local 21-joint hand data + skeleton fit + gestures.
// Coordinates in pts[] and joint_quat[] are in OpenVR HMD-local space at capture time (+X right, +Y up, -Z forward).
constexpr char kWireMagic[8] = {'F', 'H', 'W', 'I', 'R', 'E', '0', '1'};
constexpr uint32_t kWireVersion = 1;
constexpr uint16_t kDefaultDataPort = 19470;
constexpr uint16_t kDefaultHelloPort = 19471;

#pragma pack(push, 1)

struct WireHand {
    uint8_t  tracked = 0;         // 1 if this hand slot (0=left, 1=right) is currently tracked
    uint8_t  stereo = 0;          // 1 if triangulated from >= 2 cameras
    uint8_t  fitted = 0;          // 1 if skeleton fit (joint_quat & angles) is valid
    uint8_t  gesture_flags = 0;   // bit0=index_pinch, bit1=middle_pinch, bit2=grip_down (from fh-hands)
    uint32_t id = 0;              // persistent tracking ID while visible
    float    confidence = 0.f;
    float    grip_strength = 0.f; // 0..1 from fh-hands
    float    pinch_d[2] = {1.f, 1.f}; // [0]=thumb-index m, [1]=thumb-middle m
    float    pts[21][3] = {};     // MediaPipe 21 3D landmarks in HMD-capture frame (m)
    float    joint_quat[21][4] = {}; // (x, y, z, w) OpenXR joint frame (-Z along bone toward tip, +Y dorsal)
    float    angles[26] = {};     // fitted anatomical joint angles (rad)
};

struct WireFrame {
    char     magic[8] = {'F', 'H', 'W', 'I', 'R', 'E', '0', '1'};
    uint32_t version = kWireVersion;
    uint64_t seq = 0;
    uint32_t capture_age_us = 0;  // (publish_ns - capture_ns) / 1000 on the Steam Frame
    uint32_t flags = 0;           // reserved
    WireHand hands[2] = {};       // [0] = Left Hand, [1] = Right Hand
};

// Lightweight discovery ping sent from PC driver (:19470) to Steam Frame (:19471)
struct WireHello {
    char     magic[8] = {'F', 'H', 'H', 'E', 'L', 'L', 'O', '1'};
    uint16_t data_port = kDefaultDataPort;
    uint16_t reserved = 0;
};

#pragma pack(pop)

static_assert(sizeof(WireHand) == 716, "WireHand size check");
static_assert(sizeof(WireFrame) == 28 + 2 * 716, "WireFrame must stay under 1472-byte UDP MTU");

}  // namespace fh
