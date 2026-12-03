#include "core/aim_stabilizer.h"
#include "core/gesture_engine.h"

#include <algorithm>
#include <cmath>

namespace fh {

void AimStabilizer::Reset() {
    *this = AimStabilizer{};
}

static void FingerJointIndices(AimMode mode, int &pipIdx, int &dipIdx, int &tipIdx) {
    switch (mode) {
        case AimMode::FingerThumb:  pipIdx = 2;  dipIdx = 3;  tipIdx = 4;  break;
        case AimMode::FingerMiddle: pipIdx = 10; dipIdx = 11; tipIdx = 12; break;
        case AimMode::FingerRing:   pipIdx = 14; dipIdx = 15; tipIdx = 16; break;
        case AimMode::FingerPinky:  pipIdx = 18; dipIdx = 19; tipIdx = 20; break;
        case AimMode::FingerIndex:
        default:                    pipIdx = 6;  dipIdx = 7;  tipIdx = 8;  break;
    }
}

bool AimStabilizer::ComputeRawFingerRay(AimMode mode,
                                        int side,
                                        const WireHand &hand,
                                        const Pose3D &captureHmd,
                                        Vec3 &outOrigin,
                                        Vec3 &outDirection) {
    if (!hand.tracked) return false;

    if (mode == AimMode::KnuckleShoulder) {
        const Vec3 knuckleLocal = (FromFloat3(hand.pts[5]) + FromFloat3(hand.pts[9])) * 0.5;
        const Vec3 knuckleWorld = TransformPoint(captureHmd, knuckleLocal);
        const Vec3 headRight = Rotate(captureHmd.rot, {1.0, 0.0, 0.0});
        Vec3 horizRight{headRight.x, 0.0, headRight.z};
        horizRight = Normalize(horizRight, {1.0, 0.0, 0.0});
        const Vec3 back{-horizRight.z, 0.0, horizRight.x};
        const Vec3 shoulder = captureHmd.pos + horizRight * (side == 1 ? 0.17 : -0.17) + Vec3{0.0, -0.20, 0.0} + back * 0.08;
        const Vec3 delta = knuckleWorld - shoulder;
        if (Length(delta) < 0.10) return false;
        outDirection = Normalize(delta);
        outOrigin = knuckleWorld + outDirection * 0.03;
        return true;
    }

    int pipIdx = 6, dipIdx = 7, tipIdx = 8;
    FingerJointIndices(mode, pipIdx, dipIdx, tipIdx);

    const Vec3 pPip = TransformPoint(captureHmd, FromFloat3(hand.pts[pipIdx]));
    const Vec3 pDip = TransformPoint(captureHmd, FromFloat3(hand.pts[dipIdx]));
    const Vec3 pTip = TransformPoint(captureHmd, FromFloat3(hand.pts[tipIdx]));

    const Vec3 terminalSeg = pTip - pDip;      // Distal phalanx (DIP -> TIP)
    const Vec3 twoDigitSeg = pTip - pPip;      // Two end digits chord (PIP -> DIP -> TIP)
    const double termLen = Length(terminalSeg);
    const double twoLen  = Length(twoDigitSeg);
    if (termLen < 0.004 && twoLen < 0.008) return false;

    Vec3 dirEnd = termLen >= 0.004 ? (terminalSeg * (1.0 / termLen)) : Normalize(twoDigitSeg);
    Vec3 dirTwo = twoLen  >= 0.008 ? (twoDigitSeg * (1.0 / twoLen))  : dirEnd;

    // Blend terminal segment (70%) + two-end-digits chord (30%) so the ray shoots straight out
    // of the fingertip along the two end digits even when the finger is bent at MCP or PIP.
    Vec3 combined = dirEnd * 0.70 + dirTwo * 0.30;

    // If the skeleton fitter produced valid bone quaternions, blend its calibrated distal bone -Z axis
    // to suppress single-frame stereo depth jitter on the short distal phalanx.
    if (hand.fitted) {
        const float *jq = hand.joint_quat[tipIdx];
        const Quat qLocal{jq[3], jq[0], jq[1], jq[2]};  // WireHand stores (x, y, z, w)
        if (QuatDot(qLocal, qLocal) > 0.5) {
            const Quat qWorld = Normalize(captureHmd.rot * Normalize(qLocal));
            const Vec3 boneForward = Rotate(qWorld, {0.0, 0.0, -1.0});
            if (Dot(boneForward, combined) > 0.5) {
                combined = combined * 0.65 + boneForward * 0.35;
            }
        }
    }

    outDirection = Normalize(combined, {0.0, 0.0, -1.0});
    outOrigin = pTip;
    return true;
}

static Pose3D ComputeWristGripPose(int side, const WireHand &hand, const Pose3D &captureHmd) {
    const Vec3 wrist = TransformPoint(captureHmd, FromFloat3(hand.pts[0]));
    if (hand.fitted) {
        const float *jq = hand.joint_quat[0];
        const Quat qLocal{jq[3], jq[0], jq[1], jq[2]};
        if (QuatDot(qLocal, qLocal) > 0.5) {
            return {wrist, Normalize(captureHmd.rot * Normalize(qLocal))};
        }
    }
    const Vec3 p5  = TransformPoint(captureHmd, FromFloat3(hand.pts[5]));
    const Vec3 p9  = TransformPoint(captureHmd, FromFloat3(hand.pts[9]));
    const Vec3 p17 = TransformPoint(captureHmd, FromFloat3(hand.pts[17]));
    const Vec3 fwd = Normalize(p9 - wrist, {0.0, 0.0, -1.0});
    // Right hand: index(5) -> pinky(17) is +X (right); Left hand: pinky(17) -> index(5) is +X.
    const Vec3 across = side == 1 ? (p17 - p5) : (p5 - p17);
    const Vec3 dorsalUp = Normalize(Cross(across, fwd), {0.0, 1.0, 0.0});
    return {wrist, QuatFromForward(fwd, dorsalUp)};
}

AimResult AimStabilizer::Step(int side,
                              const WireHand &hand,
                              const Pose3D &captureHmd,
                              const Pose3D &liveHmd,
                              bool triggerClicked,
                              double nowSec,
                              const Settings &settings) {
    AimResult res{};
    const double dt = initialized_ ? std::clamp(nowSec - last_time_sec_, 0.001, 0.25) : (1.0 / 90.0);
    last_time_sec_ = nowSec;

    if (settings.aim_mode != last_mode_) {
        origin_filter_.Reset();
        dir_filter_.Reset();
        was_clicked_ = false;
        dragging_ = false;
        last_mode_ = settings.aim_mode;
    }

    // 1. Head Gaze Pointer Mode: follows live HMD turn directly; hand tracking only needed for clicks/buttons
    if (settings.aim_mode == AimMode::HeadGaze) {
        const Vec3 gazeOrigin = TransformPoint(liveHmd, {side == 1 ? 0.025 : -0.025, -0.045, -0.05});
        const Vec3 gazeDir = Normalize(Rotate(liveHmd.rot, {0.0, 0.0, -1.0}));
        const Vec3 hmdUp = Normalize(Rotate(liveHmd.rot, {0.0, 1.0, 0.0}), {0.0, 1.0, 0.0});
        const double smoothLevel = std::clamp(settings.smoothness, 0, 100) / 100.0;
        const double minCutoff = 6.0 - 4.2 * smoothLevel;
        const Vec3 filtOrigin = origin_filter_.Filter(gazeOrigin, dt, minCutoff, 12.0);
        const Vec3 filtDir = Normalize(dir_filter_.Filter(gazeDir, dt, minCutoff, 15.0), gazeDir);

        res.valid = true;
        res.origin = filtOrigin;
        res.direction = filtDir;
        res.ray_pose = {filtOrigin, QuatFromForward(filtDir, hmdUp)};
        res.grip_pose = hand.tracked ? ComputeWristGripPose(side, hand, captureHmd) : res.ray_pose;
        initialized_ = true;
        last_valid_sec_ = nowSec;
        last_output_pose_ = res.ray_pose;
        last_grip_pose_ = res.grip_pose;
        return res;
    }

    // 2. Finger / Hand Ray Modes
    const bool inZone = IsHandInActiveZone(hand);
    if (!inZone) {
        // Coast smoothly for 240 ms across brief camera occlusions so the laser doesn't blink
        if (initialized_ && (nowSec - last_valid_sec_) < 0.240) {
            res.valid = true;
            res.ray_pose = last_output_pose_;
            res.grip_pose = last_grip_pose_;
            res.origin = last_output_pose_.pos;
            res.direction = Rotate(last_output_pose_.rot, {0.0, 0.0, -1.0});
            return res;
        }
        was_clicked_ = false;
        dragging_ = false;
        return res;
    }

    Vec3 rawOrigin{}, rawDir{};
    if (!ComputeRawFingerRay(settings.aim_mode, side, hand, captureHmd, rawOrigin, rawDir)) {
        return res;
    }

    if (!initialized_ || hand.id != last_hand_id_ || (nowSec - last_valid_sec_) > 0.25) {
        origin_filter_.Reset();
        dir_filter_.Reset();
        grip_pos_filter_.Reset();
        was_clicked_ = false;
        dragging_ = false;
        prev_pinch_dist_ = 0.10;
    }
    initialized_ = true;
    last_hand_id_ = hand.id;
    last_valid_sec_ = nowSec;

    // Measure thumb-index pinch proximity and closing speed for pre-pinch ray stabilization
    const Vec3 thumbTip = TransformPoint(captureHmd, FromFloat3(hand.pts[4]));
    const Vec3 indexTip = TransformPoint(captureHmd, FromFloat3(hand.pts[8]));
    const double geomPinchDist = Length(thumbTip - indexTip);
    const double pinchDist = (hand.pinch_d[0] > 0.001f && hand.pinch_d[0] < 0.5f)
                                 ? double(hand.pinch_d[0])
                                 : geomPinchDist;
    const double closingSpeed = std::max(0.0, (prev_pinch_dist_ - pinchDist) / dt);
    prev_pinch_dist_ = pinchDist;

    const double smoothLevel = std::clamp(settings.smoothness, 0, 100) / 100.0;
    double minCutoffPos = 1.6 + 5.0 * (1.0 - smoothLevel) * (1.0 - smoothLevel);
    double minCutoffDir = 1.4 + 4.8 * (1.0 - smoothLevel) * (1.0 - smoothLevel);
    double betaPos = 22.0;
    double betaDir = 18.0;

    bool frozen = false;
    if (settings.pinch_stabilization) {
        // Begin damping BEFORE fingers touch so index flexion toward thumb doesn't pull ray downward
        const double freezeStart = double(settings.pinch_end_m) + 0.028;  // ~6.4 cm
        const double freezeFull  = double(settings.pinch_begin_m) + 0.004;
        if (pinchDist < freezeStart && !dragging_) {
            const double prox = std::clamp((freezeStart - pinchDist) / std::max(0.008, freezeStart - freezeFull), 0.0, 1.0);
            const double velBoost = (pinchDist < freezeStart + 0.008 && closingSpeed > 0.025)
                                        ? std::clamp((closingSpeed - 0.025) / 0.09, 0.0, 0.96)
                                        : 0.0;
            const double freeze = std::max(prox, velBoost);
            const double scale = std::max(0.008, 1.0 - 0.992 * freeze * freeze);
            minCutoffPos *= scale;
            minCutoffDir *= scale;
            betaPos *= scale * 0.25;
            betaDir *= scale * 0.15;
            if (freeze > 0.35) frozen = true;
        }
    }

    const Vec3 filtOrigin = origin_filter_.Filter(rawOrigin, dt, minCutoffPos, betaPos);
    const Vec3 filtDir = Normalize(dir_filter_.Filter(rawDir, dt, minCutoffDir, betaDir), rawDir);

    const Pose3D rawGrip = ComputeWristGripPose(side, hand, captureHmd);
    const Vec3 filtGripPos = grip_pos_filter_.Filter(rawGrip.pos, dt, 2.5, 20.0);
    filtered_grip_rot_ = Nlerp(QuatDot(filtered_grip_rot_, filtered_grip_rot_) > 0.5 ? filtered_grip_rot_ : rawGrip.rot,
                               rawGrip.rot, OneEuroVec3::Alpha(4.0, dt));
    const Pose3D gripPose{filtGripPos, filtered_grip_rot_};

    // Up hint uses dorsal hand up blended with world up so laser roll stays natural
    const Vec3 dorsalUp = Rotate(gripPose.rot, {0.0, 1.0, 0.0});
    const Vec3 upHint = Normalize(dorsalUp * 0.35 + Vec3{0.0, 1.0, 0.0} * 0.65, {0.0, 1.0, 0.0});
    Pose3D liveRayPose{filtOrigin, QuatFromForward(filtDir, upHint)};

    // Whole-hand knuckle anchor (unaffected by finger pinch curl) for drag tracking
    const Vec3 knuckleWorld = TransformPoint(captureHmd, (FromFloat3(hand.pts[5]) + FromFloat3(hand.pts[9])) * 0.5);

    if (settings.pinch_stabilization) {
        if (triggerClicked && !was_clicked_) {
            was_clicked_ = true;
            dragging_ = false;
            click_start_sec_ = nowSec;
            locked_click_pose_ = (nowSec < release_hold_until_sec_) ? locked_click_pose_ : last_output_pose_;
            if (QuatDot(locked_click_pose_.rot, locked_click_pose_.rot) < 0.5) {
                locked_click_pose_ = liveRayPose;
            }
            grab_start_knuckle_ = knuckleWorld;
            grab_prev_knuckle_ = knuckleWorld;
        } else if (!triggerClicked && was_clicked_) {
            was_clicked_ = false;
            if (!dragging_) {
                release_hold_until_sec_ = nowSec + 0.045;  // Hold ray 45 ms past release so finger opening never flicks click
            }
            dragging_ = false;
        }

        if (was_clicked_) {
            const double heldSec = nowSec - click_start_sec_;
            const double handMoved = Length(knuckleWorld - grab_start_knuckle_);
            if (!dragging_ && heldSec >= 0.085 && handMoved > 0.018) {
                dragging_ = true;
                grab_prev_knuckle_ = knuckleWorld;
            }
            if (dragging_) {
                // Smoothly follow whole-hand movement + live ray while dragging sliders/windows
                const Vec3 deltaKnuckle = knuckleWorld - grab_prev_knuckle_;
                grab_prev_knuckle_ = knuckleWorld;
                locked_click_pose_.pos = locked_click_pose_.pos + deltaKnuckle;
                locked_click_pose_.rot = Nlerp(locked_click_pose_.rot, liveRayPose.rot, OneEuroVec3::Alpha(6.5, dt));
                liveRayPose = locked_click_pose_;
            } else {
                liveRayPose = locked_click_pose_;
                frozen = true;
            }
        } else if (nowSec < release_hold_until_sec_) {
            liveRayPose = locked_click_pose_;
            frozen = true;
        }
    } else {
        was_clicked_ = triggerClicked;
        dragging_ = false;
    }

    res.valid = true;
    res.ray_pose = liveRayPose;
    res.grip_pose = gripPose;
    res.origin = liveRayPose.pos;
    res.direction = Normalize(Rotate(liveRayPose.rot, {0.0, 0.0, -1.0}));
    res.frozen_for_pinch = frozen;
    res.dragging = dragging_;

    last_output_pose_ = res.ray_pose;
    last_grip_pose_ = res.grip_pose;
    return res;
}

}  // namespace fh
