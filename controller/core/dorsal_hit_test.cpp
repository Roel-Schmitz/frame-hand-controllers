#include "core/dorsal_hit_test.h"
#include "core/gesture_engine.h"

#include <algorithm>
#include <cmath>

namespace fh {

void DorsalHitTester::Reset() {
    *this = DorsalHitTester{};
}

DorsalPanelState DorsalHitTester::Step(int panelHandSide,
                                       const WireHand &panelHand,
                                       const WireHand &pokerHand,
                                       const Pose3D &captureHmd,
                                       double nowSec) {
    DorsalPanelState res{};
    const bool pokerValid = IsHandInActiveZone(pokerHand);
    const Vec3 pokerTip = pokerValid
        ? TransformPoint(captureHmd, FromFloat3(pokerHand.pts[8]))
        : Vec3{1e6, 1e6, 1e6};

    // Check if an existing proximity lock is still active (even if the bottom hand is now occluded!)
    if (locked_ && has_anchor_) {
        const double distToAnchor = pokerValid ? Length(pokerTip - anchor_pose_.pos) : 1e6;
        if (pokerValid && distToAnchor <= 0.145) {
            lock_until_sec_ = std::max(lock_until_sec_, nowSec + 0.45);
        } else if (nowSec >= lock_until_sec_) {
            locked_ = false;
        }
    }

    // Update anchor pose ONLY when NOT proximity-locked
    if (!locked_) {
        if (!IsHandInActiveZone(panelHand)) {
            has_anchor_ = false;
            latched_mask_ = 0;
            pos_filter_.Reset();
            return res;
        }

        const Vec3 w   = TransformPoint(captureHmd, FromFloat3(panelHand.pts[0]));
        const Vec3 p5  = TransformPoint(captureHmd, FromFloat3(panelHand.pts[5]));
        const Vec3 p9  = TransformPoint(captureHmd, FromFloat3(panelHand.pts[9]));
        const Vec3 p13 = TransformPoint(captureHmd, FromFloat3(panelHand.pts[13]));
        const Vec3 p17 = TransformPoint(captureHmd, FromFloat3(panelHand.pts[17]));

        const Vec3 fwd = Normalize(p9 - w, {0.0, 1.0, 0.0});
        const Vec3 across = panelHandSide == 1 ? (p17 - p5) : (p5 - p17);
        Vec3 dorsalNormal = Normalize(Cross(across, fwd), {0.0, 0.0, 1.0});

        if (panelHand.fitted) {
            const float *jq = panelHand.joint_quat[0];
            const Quat qLocal{jq[3], jq[0], jq[1], jq[2]};
            if (QuatDot(qLocal, qLocal) > 0.5) {
                const Quat qWorld = Normalize(captureHmd.rot * Normalize(qLocal));
                dorsalNormal = Normalize(Rotate(qWorld, {0.0, 1.0, 0.0}), dorsalNormal);
            }
        }

        const Vec3 rawCenter = (w + (p5 + p13) * 0.5) * 0.5 + dorsalNormal * 0.016;
        const Vec3 panelOrigin = pos_filter_.Filter(rawCenter, 1.0 / 60.0, 2.2, 16.0);
        const Vec3 toHead = Normalize(captureHmd.pos - panelOrigin, {0.0, 0.0, 1.0});

        if (Dot(dorsalNormal, toHead) < 0.38) {
            has_anchor_ = false;
            latched_mask_ = 0;
            return res;
        }

        // Orient +Z toward the viewer (matching SteamVR quad convention in handmesh.cpp:150),
        // and align +Y with HMD-up projected onto the dorsal plane so text ALWAYS reads right-side up
        // even when checking the back of your hand horizontally like a wristwatch!
        const Vec3 panelZ = Normalize(dorsalNormal * 0.65 + toHead * 0.35, toHead);
        const Vec3 headUp = Rotate(captureHmd.rot, {0.0, 1.0, 0.0});
        Vec3 upProj = headUp - panelZ * Dot(headUp, panelZ);
        if (LengthSq(upProj) < 1e-4) {
            upProj = fwd - panelZ * Dot(fwd, panelZ);
        }
        const Vec3 panelY = Normalize(upProj, {0.0, 1.0, 0.0});
        const Vec3 panelX = Normalize(Cross(panelY, panelZ), {1.0, 0.0, 0.0});

        anchor_pose_ = {panelOrigin, QuatFromBasis(panelX, panelY, panelZ)};
        has_anchor_ = true;

        // Engage occlusion-proof 3D lock as soon as the opposite index finger comes within 12.5 cm!
        if (pokerValid && Length(pokerTip - panelOrigin) <= 0.125) {
            locked_ = true;
            lock_until_sec_ = nowSec + 0.55;
        }
    } else if (IsHandInActiveZone(panelHand)) {
        // Safety release if the user genuinely pulls their bottom wrist > 15 cm away from the locked panel
        const Vec3 w = TransformPoint(captureHmd, FromFloat3(panelHand.pts[0]));
        if (Length(w - anchor_pose_.pos) > 0.15) {
            locked_ = false;
        }
    }

    if (!has_anchor_) {
        latched_mask_ = 0;
        return res;
    }

    res.visible = true;
    res.pose_locked = locked_;
    res.world_pose = anchor_pose_;

    if (!pokerValid) {
        latched_mask_ = 0;
        return res;
    }

    const Vec3 panelX = Rotate(anchor_pose_.rot, {1.0, 0.0, 0.0});
    const Vec3 panelY = Rotate(anchor_pose_.rot, {0.0, 1.0, 0.0});
    const Vec3 panelZ = Rotate(anchor_pose_.rot, {0.0, 0.0, 1.0});

    const Vec3 rel = pokerTip - anchor_pose_.pos;
    const double u = Dot(rel, panelX);
    const double v = Dot(rel, panelY);
    const double depth = Dot(rel, panelZ);  // >0 in front of panel, <=0 poked into/through panel

    const double halfSize = res.width_m * 0.5;  // 0.027 m
    const bool insideBounds = std::abs(u) <= halfSize * 1.18 && std::abs(v) <= halfSize * 1.18;

    int quadrant = DorsalBtn_None;
    if (insideBounds) {
        const int col = (u >= 0.0) ? 1 : 0;
        const int row = (v >= 0.0) ? 0 : 1;
        quadrant = row * 2 + col;
    }

    if (quadrant != DorsalBtn_None && depth > -0.035 && depth <= 0.040) {
        res.hovered_btn = quadrant;
    }

    uint32_t nextMask = 0;
    if (quadrant != DorsalBtn_None) {
        const uint32_t bit = (1u << quadrant);
        const bool wasDown = (latched_mask_ & bit) != 0;
        const bool isDown = wasDown ? (depth <= 0.018 && depth >= -0.040)
                                    : (depth <= 0.009 && depth >= -0.032);
        if (isDown) nextMask |= bit;
    }

    res.just_clicked_mask = nextMask & ~latched_mask_;
    res.pressed_mask = nextMask;
    latched_mask_ = nextMask;
    return res;
}

}  // namespace fh
