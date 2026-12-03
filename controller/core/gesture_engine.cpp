#include "core/gesture_engine.h"

#include <algorithm>
#include <cmath>

namespace fh {

bool IsHandInActiveZone(const WireHand &hand) {
    if (!hand.tracked || hand.confidence < 0.35f) return false;
    const Vec3 w   = FromFloat3(hand.pts[0]);
    const Vec3 p5  = FromFloat3(hand.pts[5]);
    const Vec3 p9  = FromFloat3(hand.pts[9]);
    const Vec3 p17 = FromFloat3(hand.pts[17]);
    const Vec3 knuckle = (p5 + p9) * 0.5;

    // Must be genuinely in front of the headset (-Z is forward; reject hands at/behind cheeks or down at hips)
    if (knuckle.z > -0.14 || knuckle.z < -1.10) return false;
    if (knuckle.y < -0.48 || knuckle.y > 0.45) return false;
    const double forwardDist = -knuckle.z;
    if (std::abs(knuckle.x) > forwardDist * 1.55 + 0.10) return false;

    // Reject collapsed peripheral single-camera hallucinations via anatomical palm size check
    const double palmWidth  = Length(p17 - p5);
    const double palmLength = Length(p9 - w);
    if (palmWidth < 0.028 || palmWidth > 0.15 || palmLength < 0.035 || palmLength > 0.18) return false;
    return true;
}

void GestureEngine::Reset() {
    *this = GestureEngine{};
}

static Vec3 PalmFacingNormalLocal(int side, const WireHand &hand) {
    if (hand.fitted) {
        const float *jq = hand.joint_quat[0];
        const Quat q{jq[3], jq[0], jq[1], jq[2]};
        if (QuatDot(q, q) > 0.5) {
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
    const Vec3 toHmd = Normalize(palmCenter * -1.0, {0.0, 0.0, 1.0});
    const Vec3 palmNormal = PalmFacingNormalLocal(side, hand);
    return Dot(palmNormal, toHmd) > 0.48;
}

static double FingerCurlRatio(const WireHand &hand, int mcp, int tip) {
    const Vec3 w = FromFloat3(hand.pts[0]);
    const double knuckleLen = std::max(0.03, Length(FromFloat3(hand.pts[mcp]) - w));
    const double tipDist = Length(FromFloat3(hand.pts[tip]) - w);
    return std::clamp((1.85 - (tipDist / knuckleLen)) / (1.85 - 1.08), 0.0, 1.0);
}

ControllerButtonState GestureEngine::Step(int side,
                                          const WireHand &hand,
                                          double nowSec,
                                          const Settings &settings) {
    ControllerButtonState out{};
    if (!IsHandInActiveZone(hand)) {
        latched_pinch_ = ActivePinch::None;
        pinch_armed_ = false;
        candidate_below_since_ = -1.0;
        grip_clicked_ = false;
        system_held_ = false;
        stick_active_ = false;
        prev_index_pinch_ = false;
        return out;
    }
    out.in_active_zone = true;

    if (!initialized_ || hand.id != last_hand_id_) {
        initialized_ = true;
        last_hand_id_ = hand.id;
        latched_pinch_ = ActivePinch::None;
        pinch_armed_ = false;
        candidate_below_since_ = -1.0;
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

    // Require seeing open fingers in the active zone before arming pinches (prevents entering-FOV false clicks!)
    if (dIndex >= endM) {
        pinch_armed_ = true;
    }

    const double curlIndex  = FingerCurlRatio(hand, 5, 8);
    const double curlMiddle = FingerCurlRatio(hand, 9, 12);
    const double curlRing   = FingerCurlRatio(hand, 13, 16);
    const double curlPinky  = FingerCurlRatio(hand, 17, 20);
    const double threeFingerCurl = (curlMiddle + curlRing + curlPinky) / 3.0;

    if (settings.full_gestures_enabled) {
        out.grip_value = float(std::clamp((threeFingerCurl - 0.30) / 0.62, 0.0, 1.0));
        out.grip_touch = out.grip_value > 0.20f;
        if (!grip_clicked_ && threeFingerCurl >= 0.82) grip_clicked_ = true;
        else if (grip_clicked_ && threeFingerCurl <= 0.56) grip_clicked_ = false;
        out.grip_click = grip_clicked_;
    }

    const bool fourFingerFist = settings.full_gestures_enabled && grip_clicked_ && curlIndex >= 0.75 &&
                                latched_pinch_ == ActivePinch::None;
    if (fourFingerFist) {
        const Vec3 indexSideAnchor = (FromFloat3(hand.pts[5]) + FromFloat3(hand.pts[6])) * 0.5;
        const Vec3 rel = thumbTip - indexSideAnchor;
        if (!stick_active_) {
            stick_active_ = true;
            stick_origin_local_ = rel;
        }
        const Vec3 delta = rel - stick_origin_local_;
        const Vec3 w = FromFloat3(hand.pts[0]);
        const Vec3 fwdAxis = Normalize(FromFloat3(hand.pts[9]) - w, {0.0, 0.0, -1.0});
        const Vec3 rightAxis = Normalize(FromFloat3(hand.pts[17]) - FromFloat3(hand.pts[5]), {1.0, 0.0, 0.0});
        const auto applyDeadzone = [](double v) -> float {
            const double dz = 0.006, maxR = 0.025;
            if (std::abs(v) <= dz) return 0.f;
            const double sign = v >= 0.0 ? 1.0 : -1.0;
            return float(sign * std::clamp((std::abs(v) - dz) / (maxR - dz), 0.0, 1.0));
        };
        out.joystick_x = applyDeadzone(Dot(delta, rightAxis));
        out.joystick_y = applyDeadzone(Dot(delta, fwdAxis));
        out.joystick_touch = true;
        out.joystick_click = Length(thumbTip - FromFloat3(hand.pts[6])) < 0.018;
    } else {
        stick_active_ = false;
    }

    if (!fourFingerFist) {
        switch (latched_pinch_) {
            case ActivePinch::Index:
                if (dIndex > endM) latched_pinch_ = ActivePinch::None;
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

        if (latched_pinch_ == ActivePinch::None && pinch_armed_) {
            double bestDist = beginM;
            ActivePinch candidate = ActivePinch::None;

            // Do NOT fire index pinch if all 4 fingers are balled into a fist
            if (dIndex <= bestDist && !(threeFingerCurl > 0.80 && curlIndex > 0.78)) {
                bestDist = dIndex;
                candidate = ActivePinch::Index;
            }
            if (settings.full_gestures_enabled && !grip_clicked_) {
                if (dMiddle < bestDist - 0.003) {
                    bestDist = dMiddle;
                    candidate = ActivePinch::Middle;
                }
                if (dRing < bestDist - 0.003) {
                    bestDist = dRing;
                    candidate = ActivePinch::Ring;
                }
                if (palmFacing && dPinky <= beginM + 0.002 && dPinky < bestDist) {
                    candidate = ActivePinch::Pinky;
                    system_pinch_since_ = nowSec;
                }
            }

            if (candidate != ActivePinch::None) {
                if (candidate_below_since_ < 0.0) {
                    candidate_below_since_ = nowSec;
                }
                // Confirm across >= 18 ms (or immediate on stereo high-confidence deep pinch) to reject 1-frame spikes
                const bool deepStereo = (hand.stereo != 0 && hand.confidence >= 0.75f && bestDist <= beginM * 0.92);
                if (deepStereo || (nowSec - candidate_below_since_) >= 0.018) {
                    latched_pinch_ = candidate;
                    candidate_below_since_ = -1.0;
                }
            } else {
                candidate_below_since_ = -1.0;
            }
        }
    }

    // Keep analog trigger zeroed above 48 mm so SteamVR compositor `LockMousePosition` (0.10 threshold)
    // and games with hair-trigger analog bindings NEVER fire while fingers are simply relaxed!
    const double pullStart = 0.046;
    if (pinch_armed_ && !fourFingerFist && (latched_pinch_ == ActivePinch::None || latched_pinch_ == ActivePinch::Index)) {
        out.trigger_value = float(std::clamp((pullStart - dIndex) / std::max(0.012, pullStart - beginM), 0.0, 0.85));
        out.trigger_touch = out.trigger_value > 0.25f;
    }
    if (latched_pinch_ == ActivePinch::Index) {
        out.trigger_click = true;
        out.trigger_touch = true;
        out.trigger_value = 1.0f;
    } else if (latched_pinch_ == ActivePinch::Middle) {
        out.secondary_click = true;
        out.secondary_touch = true;
    } else if (latched_pinch_ == ActivePinch::Ring) {
        out.primary_click = true;
        out.primary_touch = true;
    } else if (latched_pinch_ == ActivePinch::Pinky) {
        if (palmFacing && (nowSec - system_pinch_since_) >= 0.20) {
            system_held_ = true;
        }
        out.system_click = system_held_;
    }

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
