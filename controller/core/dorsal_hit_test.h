#pragma once

#include "core/hand_protocol.h"
#include "core/vec_math.h"

namespace fh {

// 2x2 dorsal virtual button layout on the back of each hand (5.4 cm x 5.4 cm):
//   Top-Left  (0): A / X        Top-Right  (1): B / Y
//   Bot-Left  (2): Sys / Menu   Bot-Right  (3): Swap Hand
enum DorsalButtonId : int {
    DorsalBtn_None      = -1,
    DorsalBtn_Primary   = 0,  // A (Right) / X (Left)
    DorsalBtn_Secondary = 1,  // B (Right) / Y (Left)
    DorsalBtn_System    = 2,  // System / Menu
    DorsalBtn_Swap      = 3   // Swap Active Hand
};

struct DorsalPanelState {
    bool visible = false;
    bool pose_locked = false;     // True when locked in 3D space because opposite finger is approaching to poke
    Pose3D world_pose{};          // OpenVR quad pose (+Z toward viewer, +Y up, +X right)
    float width_m = 0.054f;
    int hovered_btn = DorsalBtn_None;
    uint32_t pressed_mask = 0;
    uint32_t just_clicked_mask = 0;
};

class DorsalHitTester {
public:
    void Reset();

    // Evaluates back-of-hand overlay pose & opposite-hand index fingertip (`pts[8]`) poke state.
    // Freezes `world_pose` in 3D space when the poking finger enters within 12 cm so camera occlusion
    // of the bottom hand NEVER pushes or jitters the buttons away from your finger!
    DorsalPanelState Step(int panelHandSide,
                          const WireHand &panelHand,
                          const WireHand &pokerHand,
                          const Pose3D &captureHmd,
                          double nowSec = 0.0);

private:
    uint32_t latched_mask_ = 0;
    bool has_anchor_ = false;
    bool locked_ = false;
    double lock_until_sec_ = -10.0;
    Pose3D anchor_pose_{};
    OneEuroVec3 pos_filter_{};
};

}  // namespace fh
