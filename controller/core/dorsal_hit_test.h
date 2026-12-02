#pragma once

#include "core/hand_protocol.h"
#include "core/vec_math.h"

namespace fh {

// 2x2 dorsal virtual button layout on the back of each hand (4.8 cm x 4.8 cm):
//   Top-Left  (0): A / X        Top-Right  (1): B / Y
//   Bot-Left  (2): Sys / Menu   Bot-Right  (3): Swap Hand
enum DorsalButtonId : int {
    DorsalBtn_None     = -1,
    DorsalBtn_Primary  = 0,  // A (Right) / X (Left)
    DorsalBtn_Secondary = 1, // B (Right) / Y (Left)
    DorsalBtn_System   = 2,  // System / Menu
    DorsalBtn_Swap     = 3   // Swap Active Hand
};

struct DorsalPanelState {
    bool visible = false;
    Pose3D world_pose{};          // Overlay center pose (+Z = dorsal outward normal, +Y = wrist->knuckle)
    float width_m = 0.048f;
    int hovered_btn = DorsalBtn_None;
    uint32_t pressed_mask = 0;    // bitmask of DorsalButtonId
    uint32_t just_clicked_mask = 0;
};

class DorsalHitTester {
public:
    void Reset();

    // Evaluates back-of-hand overlay pose & opposite-hand index fingertip (`pts[8]`) poke state.
    DorsalPanelState Step(int panelHandSide,
                          const WireHand &panelHand,
                          const WireHand &pokerHand,
                          const Pose3D &captureHmd);

private:
    uint32_t latched_mask_ = 0;
};

}  // namespace fh
