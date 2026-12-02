#pragma once

#include "core/fh_settings.h"
#include "core/vec_math.h"

namespace fh {

struct PhysicalControllerObservation {
    bool connected = false;
    bool pose_valid = false;
    Vec3 world_pos{};
};

struct RoutingDecision {
    bool virtual_connected[2] = {false, false};  // [0]=Left, [1]=Right
    bool mute_physical[2] = {false, false};      // True when force_mute_physical && !physical_*_enabled
    bool physical_busy[2] = {false, false};
    int  active_single_side = 1;                 // 0=Left, 1=Right (when in LeftOnly/RightOnly mode)
    bool settings_mutated = false;               // True if a meta-gesture toggled virtual controller state
};

class ControllerRouter {
public:
    void Reset();

    RoutingDecision Step(Settings &settings,
                         const bool handTracked[2],
                         const Vec3 handPalmWorld[2],
                         const PhysicalControllerObservation physical[2],
                         const bool swapHandGesture[2],
                         const bool palmDoublePinch[2],
                         double nowSec);

    void TriggerActiveHandSwap();

private:
    int active_single_side_ = 1;  // 0=Left, 1=Right
    HandMode last_hand_mode_ = HandMode::BothHands;

    bool phys_init_[2] = {false, false};
    Vec3 last_phys_pos_[2] = {};
    double last_phys_sec_[2] = {};
    double phys_busy_until_[2] = {};

    double last_palm_dp_sec_[2] = {-10.0, -10.0};
    double last_toggle_sec_ = -10.0;
};

}  // namespace fh
