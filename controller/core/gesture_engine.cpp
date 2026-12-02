#include "core/gesture_engine.h"

#include <algorithm>
#include <cmath>

namespace fh {

void GestureEngine::Reset() {
    *this = GestureEngine{};
}

// Computes palm normal pointing OUT of the palm (toward what the palm faces) in HMD-local space.
static Vec3 PalmFacingNormalLocal(int side, const WireHand &hand) {
    if (hand.fitted) {
        const float *jq = hand.joint_quat[0];
        const Quat q{jq[3], jq[0], jq[1], jq[2]};
        if (QuatDot(q, q) > 0.5) {
            // In fh_hands_v2_t, wrist +Y is dorsal (back of hand) normal -> -Y is palm-facing normal!
            return Normalize(Rotate(Normalize(q), {0.0, -1.0, 0.0}));
        }
    }
    const Vec3 w   = FromFloat3(hand.pts[0]);
    const Vec3 p5  = FromFloat3(hand.pts[5]);
    const Vec3 p9  = FromFloat3(hand.pts[9]);
    const Vec3 p17 = FromFloat3(hand.pts[17]);
    const Vec3 fwd = Normalize(p9 - w, {0.0, 0.0, -1.0});
    const Vec3 across = side == 1 ? (p17 - p5) : (p5 - p17);
    const Vec3 dorsal = Normalize(Cross(across, fwd), {0.0, 1.0, 0.0});
    return dorsal * -1.0;
}

bool GestureEngine::IsPalmFacingHmd(int side, const WireHand &hand) {
    if (!hand.tracked) return false;
    const Vec3 palmCenter = (FromFloat3(hand.pts[0]) + FromFloat3(hand.pts[5]) + FromFloat3(hand.pts[17])) * (1.0 / 3.0);
    const Vec3 toHmd = Normalize(palmCenter * -1.0, {0.0, 0.0, 1.0});  // HMD is at (0,0,0) in HMD-local space
    const Vec3 palmNormal = PalmFacingNormalLocal(side, hand);
    return Dot(palmNormal, toHmd) > 0.48;  // within ~61 deg of facing eyes
}

static double FingerCurlRatio(const WireHand &hand, int mcp, int tip) {
    const Vec3 w = FromFloat3(hand.pts[0]);
    const double knuckleLen = std::max(0.03, Length(FromFloat3(hand.pts[mcp]) - w));
    const double tipDist = Length(FromFloat3(hand.pts[tip]) - w);
    // Open finger: tipDist / knuckleLen ~ 1.85..2.1; Closed fist: ~ 0.75..1.10
    return std::clamp((1.85 - (tipDist / knuckleLen)) / (1.85 - 1.08), 0.0, 1.0);
}

ControllerButtonState GestureEngine::Step(int side,
                                          const WireHand &hand,
                                          double nowSec,
                                          const Settings &settings) {
    ControllerButtonState out{};
    if (!hand.tracked) {
        latched_pinch_ = ActivePinch::None;
        grip_clicked_ = false;
        system_held_ = false;
        stick_active_ = false;
        prev_index_pinch_ = false;
        return out;
    }

    if (!initialized_ || hand.id != last_hand_id_) {
        initialized_ = true;
        last_hand_id_ = hand.id;
        latched_pinch_ = ActivePinch::None;
        grip_clicked_ = false;
        system_held_ = false;
        stick_active_ = false;
        prev_index_pinch_ = false;
    }

    const Vec3 thumbTip  = FromFloat3(hand.pts[4]);
    const Vec3 indexTip  = FromFloat3(hand.pts[8]);
    const Vec3 middleTip = FromFloat3(hand.pts[12]);
    const Vec3 ringTip   = FromFloat3(hand.pts[16]);
    const Vec3 pinkyTip  = FromFloat3(hand.pts[20]);

    const double dIndex  = (hand.pinch_d[0] > 0.001f && hand.pinch_d[0] < 0.5f)
                               ? double(hand.pinch_d[0])
                               : Length(thumbTip - indexTip);
    const double dMiddle = (hand.pinch_d[1] > 0.001f && hand.pinch_d[1] < 0.5f)
                               ? double(hand.pinch_d[1])
                               : Length(thumbTip - middleTip);
    const double dRing   = Length(thumbTip - ringTip);
    const double dPinky  = Length(thumbTip - pinkyTip);

    const double beginM = double(settings.pinch_begin_m);
    const double endM   = double(settings.pinch_end_m);
    const bool palmFacing = IsPalmFacingHmd(side, hand);

    // 1. Three-finger Grip (Middle + Ring + Pinky curl), leaving Index free for independent Trigger pulls!
    const double curlIndex  = FingerCurlRatio(hand, 5, 8);
    const double curlMiddle = FingerCurlRatio(hand, 9, 12);
    const double curlRing   = FingerCurlRatio(hand, 13, 16);
    const double curlPinky  = FingerCurlRatio(hand, 17, 20);
    const double threeFingerCurl = (curlMiddle + curlRing + curlPinky) / 3.0;

    if (settings.full_gestures_enabled) {
        out.grip_value = float(std::clamp((threeFingerCurl - 0.25) / 0.65, 0.0, 1.0));
        out.grip_touch = out.grip_value > 0.15f;
        if (!grip_clicked_ && threeFingerCurl >= 0.78) grip_clicked_ = true;
        else if (grip_clicked_ && threeFingerCurl <= 0.55) grip_clicked_ = false;
        out.grip_click = grip_clicked_;
    }

    // 2. Thumb-on-Fist Virtual Joystick (active when all 4 fingers are curled into a fist: 3-finger grip + curled index)
    const bool fourFingerFist = settings.full_gestures_enabled && grip_clicked_ && curlIndex >= 0.72 &&
                                latched_pinch_ == ActivePinch::None;
    if (fourFingerFist) {
        const Vec3 indexSideAnchor = (FromFloat3(hand.pts[5]) + FromFloat3(hand.pts[6])) * 0.5;
        const Vec3 rel = thumbTip - indexSideAnchor;
        if (!stick_active_) {
            stick_active_ = true;
            stick_origin_local_ = rel;
        }
        const Vec3 delta = rel - stick_origin_local_;
        // Project thumb motion onto hand-local axes (+X across knuckles, +Y forward along wrist->knuckle)
        const Vec3 w = FromFloat3(hand.pts[0]);
        const Vec3 fwdAxis = Normalize(FromFloat3(hand.pts[9]) - w, {0.0, 0.0, -1.0});
        const Vec3 rightAxis = Normalize(FromFloat3(hand.pts[17]) - FromFloat3(hand.pts[5]), {1.0, 0.0, 0.0});
        const double rawX = Dot(delta, rightAxis);
        const double rawY = Dot(delta, fwdAxis);
        const auto applyDeadzone = [](double v) -> float {
            const double dz = 0.005, maxR = 0.024;
            if (std::abs(v) <= dz) return 0.f;
            const double sign = v >= 0.0 ? 1.0 : -1.0;
            return float(sign * std::clamp((std::abs(v) - dz) / (maxR - dz), 0.0, 1.0));
        };
        out.joystick_x = applyDeadzone(rawX);
        out.joystick_y = applyDeadzone(rawY);
        out.joystick_touch = true;
        out.joystick_click = Length(thumbTip - FromFloat3(hand.pts[6])) < 0.020;
    } else {
        stick_active_ = false;
    }

    // 3. Mutually-Exclusive Multi-Finger Pinch Latch (prevents adjacent fingers firing simultaneously)
    if (!fourFingerFist) {
        // Release active pinch once distance exceeds hysteresis endM
        switch (latched_pinch_) {
            case ActivePinch::Index:
                if (dIndex > endM && !(hand.gesture_flags & 1u)) latched_pinch_ = ActivePinch::None;
                break;
            case ActivePinch::Middle:
                if (dMiddle > endM) latched_pinch_ = ActivePinch::None;
                break;
            case ActivePinch::Ring:
                if (dRing > endM) latched_pinch_ = ActivePinch::None;
                break;
            case ActivePinch::Pinky:
                if (dPinky > endM + 0.004) { latched_pinch_ = ActivePinch::None; system_held_ = false; }
                break;
            case ActivePinch::None:
                break;
        }

        // Acquire new pinch if none latched: pick closest fingertip below beginM
        if (latched_pinch_ == ActivePinch::None) {
            double bestDist = beginM;
            ActivePinch candidate = ActivePinch::None;

            if (dIndex <= bestDist || (hand.gesture_flags & 1u)) {
                bestDist = std::min(dIndex, beginM);
                candidate = ActivePinch::Index;
            }
            if (settings.full_gestures_enabled && !grip_clicked_) {
                if (dMiddle < bestDist - 0.002) {
                    bestDist = dMiddle;
                    candidate = ActivePinch::Middle;
                }
                if (dRing < bestDist - 0.002) {
                    bestDist = dRing;
                    candidate = ActivePinch::Ring;
                }
                // Pinky pinch -> System/Menu ONLY when palm faces headset to avoid accidental dashboard pops
                if (palmFacing && dPinky <= beginM + 0.003 && dPinky < bestDist) {
                    candidate = ActivePinch::Pinky;
                    system_pinch_since_ = nowSec;
                }
            }
            latched_pinch_ = candidate;
        }
    }

    // Map Trigger analog pull + click
    const double pullStart = 0.065;
    if (!fourFingerFist && (latched_pinch_ == ActivePinch::None || latched_pinch_ == ActivePinch::Index)) {
        out.trigger_value = float(std::clamp((pullStart - dIndex) / std::max(0.015, pullStart - beginM), 0.0, 1.0));
        out.trigger_touch = out.trigger_value > 0.12f;
    }
    if (latched_pinch_ == ActivePinch::Index) {
        out.trigger_click = true;
        out.trigger_touch = true;
        out.trigger_value = 1.0f;
    } else if (latched_pinch_ == ActivePinch::Middle) {
        out.secondary_click = true;  // B on Right, Y on Left
        out.secondary_touch = true;
    } else if (latched_pinch_ == ActivePinch::Ring) {
        out.primary_click = true;    // A on Right, X on Left
        out.primary_touch = true;
    } else if (latched_pinch_ == ActivePinch::Pinky) {
        if (palmFacing && (nowSec - system_pinch_since_) >= 0.18) {
            system_held_ = true;
        }
        out.system_click = system_held_;
    }

    // Touch proximity hints for face buttons
    if (settings.full_gestures_enabled && !fourFingerFist) {
        if (dMiddle < 0.042) out.secondary_touch = true;
        if (dRing < 0.042)   out.primary_touch = true;
    }

    // 4. Meta-Gestures: Palm-Facing Double Pinch & Wrist Flip for Active-Hand / Controller-Set Switching
    const bool indexNow = (latched_pinch_ == ActivePinch::Index);
    if (indexNow && !prev_index_pinch_ && palmFacing) {
        if ((nowSec - last_palm_pinch_sec_) <= 0.48 && (nowSec - last_swap_fire_sec_) > 0.80) {
            out.palm_double_pinch_event = true;
            if (settings.swap_gesture == SwapGesture::PalmDoublePinch) {
                out.swap_active_hand_event = true;
                last_swap_fire_sec_ = nowSec;
            }
            last_palm_pinch_sec_ = -10.0;
        } else {
            last_palm_pinch_sec_ = nowSec;
        }
    }
    prev_index_pinch_ = indexNow;

    if (settings.swap_gesture == SwapGesture::WristFlip) {
        const Vec3 palmNormal = PalmFacingNormalLocal(side, hand);
        const Vec3 toHmd = Normalize(FromFloat3(hand.pts[0]) * -1.0, {0.0, 0.0, 1.0});
        const double facingDot = Dot(palmNormal, toHmd);
        if (flip_stage_ == 0 && facingDot < -0.40) {
            flip_stage_ = 1;
            flip_stage_sec_ = nowSec;
        } else if (flip_stage_ == 1) {
            if (nowSec - flip_stage_sec_ > 0.65) flip_stage_ = 0;
            else if (facingDot > 0.50) { flip_stage_ = 2; flip_stage_sec_ = nowSec; }
        } else if (flip_stage_ == 2) {
            if (nowSec - flip_stage_sec_ > 0.65) flip_stage_ = 0;
            else if (facingDot < -0.35 && (nowSec - last_swap_fire_sec_) > 0.90) {
                out.swap_active_hand_event = true;
                last_swap_fire_sec_ = nowSec;
                flip_stage_ = 0;
            }
        }
    }

    return out;
}

}  // namespace fh
