#pragma once

#include "core/fh_settings.h"
#include "core/hand_protocol.h"
#include "core/vec_math.h"

namespace fh {

struct AimResult {
    bool valid = false;
    Pose3D ray_pose{};      // Device / aim / tip pose (-Z = laser forward)
    Pose3D grip_pose{};     // Wrist / palm grip pose for games using grip space
    Vec3 origin{};
    Vec3 direction{0.0, 0.0, -1.0};
    bool frozen_for_pinch = false;
    bool dragging = false;
};

class AimStabilizer {
public:
    void Reset();

    // Computes stabilized world-space controller aim & grip poses for one hand (side: 0=left, 1=right).
    // `captureHmd` is the HMD pose at camera capture time; `liveHmd` is the latest HMD pose right now.
    AimResult Step(int side,
                   const WireHand &hand,
                   const Pose3D &captureHmd,
                   const Pose3D &liveHmd,
                   bool triggerClicked,
                   double nowSec,
                   const Settings &settings);

    // Pure geometric helper (exposed for unit tests): computes unsmoothed fingertip ray in world space.
    static bool ComputeRawFingerRay(AimMode mode,
                                    int side,
                                    const WireHand &hand,
                                    const Pose3D &captureHmd,
                                    Vec3 &outOrigin,
                                    Vec3 &outDirection);

private:
    bool initialized_ = false;
    uint32_t last_hand_id_ = 0;
    AimMode last_mode_ = AimMode::FingerIndex;
    double last_time_sec_ = 0.0;
    double last_valid_sec_ = 0.0;
    double prev_pinch_dist_ = 0.10;

    OneEuroVec3 origin_filter_{};
    OneEuroVec3 dir_filter_{};
    OneEuroVec3 grip_pos_filter_{};
    Quat filtered_grip_rot_{};

    Pose3D last_output_pose_{};
    Pose3D last_grip_pose_{};

    // Click-freeze & whole-hand drag state
    bool was_clicked_ = false;
    bool dragging_ = false;
    double click_start_sec_ = 0.0;
    double release_hold_until_sec_ = 0.0;
    Pose3D locked_click_pose_{};
    Vec3 grab_start_knuckle_{};
    Vec3 grab_prev_knuckle_{};
};

}  // namespace fh
