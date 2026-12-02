#include "core/dorsal_hit_test.h"

#include <cmath>

namespace fh {

void DorsalHitTester::Reset() {
    latched_mask_ = 0;
}

DorsalPanelState DorsalHitTester::Step(int panelHandSide,
                                       const WireHand &panelHand,
                                       const WireHand &pokerHand,
                                       const Pose3D &captureHmd) {
    DorsalPanelState res{};
    if (!panelHand.tracked) {
        latched_mask_ = 0;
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

    const Vec3 metacarpalCenter = (w + (p5 + p13) * 0.5) * 0.5;
    const Vec3 panelOrigin = metacarpalCenter + dorsalNormal * 0.014;  // Float 1.4 cm above back of hand
    const Vec3 toHead = Normalize(captureHmd.pos - panelOrigin, {0.0, 0.0, 1.0});

    // Show dorsal buttons only when user looks at the back of the hand (dorsal normal facing HMD)
    if (Dot(dorsalNormal, toHead) < 0.40) {
        latched_mask_ = 0;
        return res;
    }

    // SteamVR quad overlay faces +Z toward viewer, +Y up, +X right
    const Vec3 panelZ = dorsalNormal;
    const Vec3 panelX = Normalize(Cross(fwd, panelZ), {1.0, 0.0, 0.0});
    const Vec3 panelY = Normalize(Cross(panelZ, panelX), {0.0, 1.0, 0.0});

    res.visible = true;
    res.world_pose = {panelOrigin, QuatFromBasis(panelX, panelY, panelZ)};

    if (!pokerHand.tracked) {
        latched_mask_ = 0;
        return res;
    }

    const Vec3 indexTip = TransformPoint(captureHmd, FromFloat3(pokerHand.pts[8]));
    const Vec3 rel = indexTip - panelOrigin;
    const double u = Dot(rel, panelX);
    const double v = Dot(rel, panelY);
    const double depth = Dot(rel, panelZ);  // >0 above panel, <=0 poked through panel

    const double halfSize = res.width_m * 0.5;  // 0.024 m
    const bool insideBounds = std::abs(u) <= halfSize * 1.15 && std::abs(v) <= halfSize * 1.15;

    int quadrant = DorsalBtn_None;
    if (insideBounds) {
        const int col = (u >= 0.0) ? 1 : 0;
        const int row = (v >= 0.0) ? 0 : 1;  // Top row v>=0 -> 0,1; Bottom row v<0 -> 2,3
        quadrant = row * 2 + col;
    }

    if (quadrant != DorsalBtn_None && depth > -0.030 && depth <= 0.034) {
        res.hovered_btn = quadrant;
    }

    // Hysteresis poke: engage at depth <= +8 mm, release when retracted > +16 mm or moved outside
    uint32_t nextMask = 0;
    if (quadrant != DorsalBtn_None) {
        const uint32_t bit = (1u << quadrant);
        const bool wasDown = (latched_mask_ & bit) != 0;
        const bool isDown = wasDown ? (depth <= 0.016 && depth >= -0.035)
                                    : (depth <= 0.008 && depth >= -0.028);
        if (isDown) nextMask |= bit;
    }

    res.just_clicked_mask = nextMask & ~latched_mask_;
    res.pressed_mask = nextMask;
    latched_mask_ = nextMask;
    return res;
}

}  // namespace fh
