#pragma once

#include "core/fh_settings.h"
#include "core/hand_protocol.h"
#include "core/vec_math.h"

namespace fh {

struct ControllerButtonState {
    float trigger_value = 0.f;    // 0.0 .. 1.0
    bool  trigger_click = false;
    bool  trigger_touch = false;

    float grip_value = 0.f;       // 0.0 .. 1.0
    bool  grip_click = false;
    bool  grip_touch = false;

    bool  primary_click = false;   // A (Right) / X (Left)
    bool  primary_touch = false;
    bool  secondary_click = false; // B (Right) / Y (Left)
    bool  secondary_touch = false;

    bool  system_click = false;    // Menu / System
    bool  thumbrest_touch = false;

    float joystick_x = 0.f;        // -1.0 .. 1.0
    float joystick_y = 0.f;        // -1.0 .. 1.0
    bool  joystick_click = false;
    bool  joystick_touch = false;

    // Diagnostics & Meta-gesture events
    bool  in_active_zone = false;
    bool  swap_active_hand_event = false;
    bool  palm_double_pinch_event = false;
};

// Returns true when `hand` (in HMD-local space) is inside the valid frontal interaction volume
// with anatomically plausible palm proportions (rejecting peripheral/behind-head mono collapses).
bool IsHandInActiveZone(const WireHand &hand);

class GestureEngine {
public:
    void Reset();

    // Evaluates pinch/curl/joystick/swap gestures for one hand (side: 0=left, 1=right) in HMD-local space.
    ControllerButtonState Step(int side,
                               const WireHand &hand,
                               double nowSec,
                               const Settings &settings);

    static bool IsPalmFacingHmd(int side, const WireHand &hand);

private:
    enum class ActivePinch : int { None = 0, Index, Middle, Ring, Pinky };

    bool initialized_ = false;
    uint32_t last_hand_id_ = 0;
    bool pinch_armed_ = false;  // Must observe open thumb-index in active zone before firing a new pinch!
    double candidate_below_since_ = -1.0;

    ActivePinch latched_pinch_ = ActivePinch::None;
    bool grip_clicked_ = false;
    bool system_held_ = false;
    double system_pinch_since_ = 0.0;

    bool stick_active_ = false;
    Vec3 stick_origin_local_{};

    bool prev_index_pinch_ = false;
    double last_palm_pinch_sec_ = -10.0;
    double last_swap_fire_sec_ = -10.0;

    int flip_stage_ = 0;
    double flip_stage_sec_ = 0.0;
};

}  // namespace fh
