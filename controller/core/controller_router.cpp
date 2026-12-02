#include "core/controller_router.h"

#include <algorithm>
#include <cmath>

namespace fh {

void ControllerRouter::Reset() {
    *this = ControllerRouter{};
}

void ControllerRouter::TriggerActiveHandSwap() {
    active_single_side_ = (active_single_side_ == 0) ? 1 : 0;
}

RoutingDecision ControllerRouter::Step(Settings &settings,
                                       const bool handTracked[2],
                                       const Vec3 handPalmWorld[2],
                                       const PhysicalControllerObservation physical[2],
                                       const bool swapHandGesture[2],
                                       const bool palmDoublePinch[2],
                                       double nowSec) {
    RoutingDecision out{};

    if (settings.hand_mode != last_hand_mode_) {
        if (settings.hand_mode == HandMode::RightHandOnly) active_single_side_ = 1;
        else if (settings.hand_mode == HandMode::LeftHandOnly) active_single_side_ = 0;
        last_hand_mode_ = settings.hand_mode;
    }

    // Check simultaneous Both-Palms Double-Pinch to toggle virtual controller set On/Off
    for (int s = 0; s < 2; ++s) {
        if (palmDoublePinch[s]) last_palm_dp_sec_[s] = nowSec;
    }
    if (settings.controller_toggle_gesture &&
        std::abs(last_palm_dp_sec_[0] - last_palm_dp_sec_[1]) <= 0.45 &&
        (nowSec - std::max(last_palm_dp_sec_[0], last_palm_dp_sec_[1])) < 0.15 &&
        (nowSec - last_toggle_sec_) > 1.2) {
        const bool anyOn = settings.virtual_left_enabled || settings.virtual_right_enabled;
        settings.virtual_left_enabled = !anyOn;
        settings.virtual_right_enabled = !anyOn;
        out.settings_mutated = true;
        last_toggle_sec_ = nowSec;
        last_palm_dp_sec_[0] = last_palm_dp_sec_[1] = -10.0;
    } else if (settings.hand_mode != HandMode::BothHands) {
        // Single-hand active swap gesture on either visible hand
        if (swapHandGesture[0] || swapHandGesture[1]) {
            active_single_side_ = (active_single_side_ == 0) ? 1 : 0;
            settings.hand_mode = (active_single_side_ == 1) ? HandMode::RightHandOnly : HandMode::LeftHandOnly;
            out.settings_mutated = true;
        }
    }

    out.active_single_side = active_single_side_;

    // Evaluate physical controller activity (motion > 2.5 cm in 250 ms OR held within 15 cm of tracked palm)
    for (int s = 0; s < 2; ++s) {
        const bool physEnabled = (s == 0) ? settings.physical_left_enabled : settings.physical_right_enabled;
        out.mute_physical[s] = settings.force_mute_physical && !physEnabled;

        if (physical[s].connected && physical[s].pose_valid && physEnabled) {
            if (phys_init_[s] && (nowSec - last_phys_sec_[s]) < 0.30) {
                if (Length(physical[s].world_pos - last_phys_pos_[s]) > 0.022) {
                    phys_busy_until_[s] = nowSec + 0.75;
                }
            }
            if (handTracked[s] && Length(physical[s].world_pos - handPalmWorld[s]) < 0.14) {
                phys_busy_until_[s] = nowSec + 0.75;
            }
            last_phys_pos_[s] = physical[s].world_pos;
            last_phys_sec_[s] = nowSec;
            phys_init_[s] = true;
        } else {
            phys_init_[s] = false;
        }
        out.physical_busy[s] = (nowSec < phys_busy_until_[s]);
    }

    // Decide virtual controller connection per side
    for (int s = 0; s < 2; ++s) {
        const bool userVirtualOn = (s == 0) ? settings.virtual_left_enabled : settings.virtual_right_enabled;
        if (!userVirtualOn) {
            out.virtual_connected[s] = false;
            continue;
        }
        if (settings.hand_mode != HandMode::BothHands && s != active_single_side_) {
            out.virtual_connected[s] = false;
            continue;
        }

        const bool hasAimSource = (settings.aim_mode == AimMode::HeadGaze)
                                      ? (handTracked[s] || handTracked[1 - s] || settings.switching_policy == SwitchingPolicy::AlwaysOn)
                                      : (handTracked[s] || settings.switching_policy == SwitchingPolicy::AlwaysOn);

        switch (settings.switching_policy) {
            case SwitchingPolicy::AutoYield:
                out.virtual_connected[s] = hasAimSource && !out.physical_busy[s];
                break;
            case SwitchingPolicy::Manual:
                out.virtual_connected[s] = hasAimSource;
                break;
            case SwitchingPolicy::AlwaysOn:
                out.virtual_connected[s] = true;
                break;
        }
    }

    return out;
}

}  // namespace fh
