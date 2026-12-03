#include "core/aim_stabilizer.h"
#include "core/controller_router.h"
#include "core/dorsal_hit_test.h"
#include "core/eye_blink_hook.h"
#include "core/fh_settings.h"
#include "core/gesture_engine.h"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace fh;

static void SetPt(WireHand &h, int idx, double x, double y, double z) {
    h.pts[idx][0] = float(x);
    h.pts[idx][1] = float(y);
    h.pts[idx][2] = float(z);
}

// Builds a synthetic right hand in HMD-local space (~0.35m in front of eyes)
static WireHand MakeOpenRightHand() {
    WireHand h{};
    h.tracked = 1;
    h.stereo = 1;
    h.id = 42;
    h.confidence = 0.98f;
    h.pinch_d[0] = 0.08f;
    h.pinch_d[1] = 0.09f;

    // Wrist at (0.15, -0.15, -0.30), palm facing -X / forward (-Z), dorsal facing +Y / back
    SetPt(h, 0,  0.15, -0.15, -0.30);
    // Thumb (1..4)
    SetPt(h, 1,  0.12, -0.14, -0.32);
    SetPt(h, 2,  0.10, -0.12, -0.34);
    SetPt(h, 3,  0.09, -0.10, -0.36);
    SetPt(h, 4,  0.08, -0.09, -0.38);
    // Index (5..8) pointing straight forward (-Z)
    SetPt(h, 5,  0.13, -0.10, -0.36);
    SetPt(h, 6,  0.13, -0.10, -0.40);
    SetPt(h, 7,  0.13, -0.10, -0.43);
    SetPt(h, 8,  0.13, -0.10, -0.45);
    // Middle (9..12)
    SetPt(h, 9,  0.15, -0.10, -0.36);
    SetPt(h, 10, 0.15, -0.10, -0.40);
    SetPt(h, 11, 0.15, -0.10, -0.43);
    SetPt(h, 12, 0.15, -0.10, -0.455);
    // Ring (13..16)
    SetPt(h, 13, 0.17, -0.10, -0.36);
    SetPt(h, 14, 0.17, -0.10, -0.40);
    SetPt(h, 15, 0.17, -0.10, -0.425);
    SetPt(h, 16, 0.17, -0.10, -0.445);
    // Pinky (17..20)
    SetPt(h, 17, 0.19, -0.11, -0.35);
    SetPt(h, 18, 0.19, -0.11, -0.385);
    SetPt(h, 19, 0.19, -0.11, -0.405);
    SetPt(h, 20, 0.19, -0.11, -0.425);
    return h;
}

static void TestBentFingerAndSelectableAimModes() {
    Pose3D hmd{{0.0, 1.65, 0.0}, {1.0, 0.0, 0.0, 0.0}};
    WireHand h = MakeOpenRightHand();

    // 1. Straight index finger -> ray points -Z from index tip
    Vec3 origin{}, dir{};
    assert(AimStabilizer::ComputeRawFingerRay(AimMode::FingerIndex, 1, h, hmd, origin, dir));
    assert(std::abs(origin.z - (-0.45)) < 1e-4);
    assert(dir.z < -0.99);

    // 2. Bend the index finger 90 degrees DOWNWARD at MCP/PIP so the two end digits (6->7->8) point straight -Y!
    SetPt(h, 6, 0.13, -0.10, -0.40);
    SetPt(h, 7, 0.13, -0.13, -0.40);
    SetPt(h, 8, 0.13, -0.15, -0.40);
    assert(AimStabilizer::ComputeRawFingerRay(AimMode::FingerIndex, 1, h, hmd, origin, dir));
    assert(dir.y < -0.99 && std::abs(dir.z) < 0.02);

    // 3. Switch to Middle Finger while Index is still bent down -> Middle still points straight -Z!
    assert(AimStabilizer::ComputeRawFingerRay(AimMode::FingerMiddle, 1, h, hmd, origin, dir));
    assert(dir.z < -0.99);

    // 4. Head Gaze Mode follows HMD yaw rotation directly even when hand doesn't move
    Settings s{};
    s.aim_mode = AimMode::HeadGaze;
    s.smoothness = 0;
    AimStabilizer stab{};
    // Rotate HMD 90 deg left around +Y: w=cos(45deg), y=sin(45deg) -> forward (-Z) becomes -X!
    const double c = std::cos(kPi * 0.25), sn = std::sin(kPi * 0.25);
    Pose3D turnedHmd{{0.0, 1.65, 0.0}, {c, 0.0, sn, 0.0}};
    AimResult gazeRes{};
    for (int i = 0; i < 8; ++i) {
        gazeRes = stab.Step(1, h, hmd, turnedHmd, false, 1.0 + i * 0.011, s);
    }
    assert(gazeRes.valid);
    assert(gazeRes.direction.x < -0.98);
    std::printf("[PASS] Bent-finger distal ray, selectable finger ray, and Head Gaze pointer\n");
}

static void TestPinchStabilizationAndDragUnlock() {
    Pose3D hmd{{0.0, 1.65, 0.0}, {1.0, 0.0, 0.0, 0.0}};
    WireHand h = MakeOpenRightHand();
    Settings s{};
    s.aim_mode = AimMode::FingerIndex;
    s.pinch_stabilization = true;
    s.smoothness = 45;

    AimStabilizer stab{};
    GestureEngine gest{};
    double t = 0.0;
    AimResult prePinch{};
    for (int i = 0; i < 20; ++i) {
        t += 1.0 / 90.0;
        auto btn = gest.Step(1, h, t, s);
        prePinch = stab.Step(1, h, hmd, hmd, btn.trigger_click, t, s);
    }
    assert(prePinch.valid && prePinch.direction.z < -0.99);

    // Now simulate closing Index tip downward onto Thumb tip (bending index 22 deg downward during pinch!)
    for (int step = 1; step <= 6; ++step) {
        t += 1.0 / 90.0;
        const double frac = step / 6.0;
        const double tipY = -0.10 - 0.018 * frac;  // index dips down while pinching!
        SetPt(h, 8, 0.13 - 0.04 * frac, tipY, -0.45 + 0.05 * frac);
        SetPt(h, 4, 0.08 + 0.01 * frac, -0.115, -0.40);
        h.pinch_d[0] = float(0.070 - 0.052 * frac);  // 70mm -> 18mm
        auto btn = gest.Step(1, h, t, s);
        auto cur = stab.Step(1, h, hmd, hmd, btn.trigger_click, t, s);
        // Ray must stay locked within ~2.5 deg of pre-pinch forward (-Z) despite index finger curling!
        const double dot = Dot(cur.direction, prePinch.direction);
        assert(dot > 0.998);
        if (step == 6) assert(btn.trigger_click);
    }

    // Move whole hand (knuckles) 5 cm right while holding pinch > 100 ms -> unlocks into smooth drag!
    AimResult dragged{};
    for (int i = 0; i < 12; ++i) {
        t += 1.0 / 90.0;
        SetPt(h, 5, 0.18, -0.10, -0.36);
        SetPt(h, 9, 0.20, -0.10, -0.36);
        auto btn = gest.Step(1, h, t, s);
        dragged = stab.Step(1, h, hmd, hmd, btn.trigger_click, t, s);
    }
    assert(dragged.dragging);
    assert(dragged.origin.x > prePinch.origin.x + 0.03);
    std::printf("[PASS] Pre-pinch ray stabilization freeze, hysteresis click, and whole-hand drag unlock\n");
}

static void TestFullGestureMatrixAndRouter() {
    Settings s{};
    s.full_gestures_enabled = true;
    GestureEngine gest{};
    WireHand h = MakeOpenRightHand();
    // Arm pinch by presenting open fingers in active zone first
    gest.Step(1, h, 0.90, s);

    // 0. Peripheral/behind-cheek hand (z = +0.04m, matching false pinch log) MUST be rejected!
    WireHand cheekHand = h;
    SetPt(cheekHand, 5, -0.24, -0.01, +0.04);
    SetPt(cheekHand, 9, -0.24, -0.01, +0.04);
    cheekHand.pinch_d[0] = 0.012f;
    auto bCheek = gest.Step(1, cheekHand, 0.95, s);
    assert(!bCheek.in_active_zone && !bCheek.trigger_click && bCheek.trigger_value == 0.f);

    // Re-arm open right hand in frontal zone
    gest.Step(1, h, 0.98, s);

    // 1. Middle pinch -> Secondary (B/Y)
    h.pinch_d[0] = 0.08f;
    h.pinch_d[1] = 0.016f;
    gest.Step(1, h, 1.00, s);
    auto b1 = gest.Step(1, h, 1.03, s);
    assert(b1.secondary_click && !b1.trigger_click);

    // release
    h.pinch_d[1] = 0.08f;
    gest.Step(1, h, 1.05, s);

    // 2. Ring pinch -> Primary (A/X)
    SetPt(h, 4, 0.17, -0.10, -0.435);  // thumb near ring tip (16)
    gest.Step(1, h, 1.08, s);
    auto b2 = gest.Step(1, h, 1.11, s);
    assert(b2.primary_click && !b2.secondary_click);

    // 3. 3-Finger Grip (Middle, Ring, Pinky curled near wrist; Index still extended!)
    h = MakeOpenRightHand();
    gest.Step(1, h, 1.15, s);
    SetPt(h, 12, 0.15, -0.14, -0.33);
    SetPt(h, 16, 0.17, -0.14, -0.33);
    SetPt(h, 20, 0.19, -0.14, -0.33);
    auto b3 = gest.Step(1, h, 1.20, s);
    assert(b3.grip_click && !b3.trigger_click);

    // Pull Index Trigger WHILE holding 3-finger Grip!
    h.pinch_d[0] = 0.016f;
    gest.Step(1, h, 1.23, s);
    auto b4 = gest.Step(1, h, 1.26, s);
    assert(b4.grip_click && b4.trigger_click);

    // 4. Single-Hand Mode Swap via ControllerRouter
    ControllerRouter router{};
    s.hand_mode = HandMode::RightHandOnly;
    bool tracked[2] = {true, true};
    Vec3 palms[2] = {{-0.2, 1.4, -0.3}, {0.2, 1.4, -0.3}};
    PhysicalControllerObservation phys[2]{};
    bool swapEv[2] = {false, false};
    bool dpEv[2] = {false, false};

    auto r1 = router.Step(s, tracked, palms, phys, swapEv, dpEv, 2.0);
    assert(!r1.virtual_connected[0] && r1.virtual_connected[1]);

    swapEv[0] = true;  // Swap gesture triggered!
    auto r2 = router.Step(s, tracked, palms, phys, swapEv, dpEv, 2.5);
    assert(r2.virtual_connected[0] && !r2.virtual_connected[1]);
    assert(s.hand_mode == HandMode::LeftHandOnly);

    // 5. Auto-Yield when physical controller moves
    s.hand_mode = HandMode::BothHands;
    s.switching_policy = SwitchingPolicy::AutoYield;
    swapEv[0] = false;
    phys[1] = {true, true, {0.5, 1.0, -0.4}};
    router.Step(s, tracked, palms, phys, swapEv, dpEv, 3.0);
    phys[1].world_pos = {0.55, 1.0, -0.4};  // moved 5 cm -> busy!
    auto r3 = router.Step(s, tracked, palms, phys, swapEv, dpEv, 3.1);
    assert(r3.physical_busy[1] && !r3.virtual_connected[1] && r3.virtual_connected[0]);
    std::printf("[PASS] Modular gesture matrix (B/Y, A/X, 3-finger Grip+Trigger), single-hand swap, and Auto-Yield\n");
}

static void TestDorsalButtonsAndEyeWink() {
    Pose3D hmd{{0.0, 1.65, 0.0}, {1.0, 0.0, 0.0, 0.0}};
    // Left hand held in front of eyes with BACK of hand facing HMD (+Z dorsal normal in HMD space)
    WireHand left{};
    left.tracked = 1;
    left.stereo = 1;
    left.confidence = 0.95f;
    left.id = 10;
    SetPt(left, 0,  -0.10, -0.10, -0.32);  // wrist
    SetPt(left, 5,  -0.06, -0.02, -0.32);  // index mcp
    SetPt(left, 9,  -0.10, -0.01, -0.32);  // middle mcp
    SetPt(left, 13, -0.13, -0.02, -0.32);  // ring mcp
    SetPt(left, 17, -0.15, -0.03, -0.32);  // pinky mcp

    WireHand right = MakeOpenRightHand();
    DorsalHitTester dorsal{};
    auto d0 = dorsal.Step(0, left, right, hmd, 2.0);
    assert(d0.visible);

    // Move Right index fingertip within 8 cm of Left dorsal panel -> locks panel in 3D space!
    const Vec3 pOrigin = d0.world_pose.pos - hmd.pos;
    const Vec3 panelX = Rotate(d0.world_pose.rot, {1.0, 0.0, 0.0});
    const Vec3 panelY = Rotate(d0.world_pose.rot, {0.0, 1.0, 0.0});
    const Vec3 panelZ = Rotate(d0.world_pose.rot, {0.0, 0.0, 1.0});
    const Vec3 approach = pOrigin - panelX * 0.010 + panelY * 0.010 + panelZ * 0.060;
    SetPt(right, 8, approach.x, approach.y, approach.z);
    auto dLock = dorsal.Step(0, left, right, hmd, 2.05);
    assert(dLock.visible && dLock.pose_locked);

    // Now COMPLETELY OCCLUDE the bottom (left) hand (`left.tracked = 0`) as the right hand pokes it!
    // Panel must NOT jump away or disappear—it stays anchored and registers the poke!
    WireHand occludedLeft{};
    occludedLeft.tracked = 0;
    const Vec3 pokePt = pOrigin - panelX * 0.010 + panelY * 0.010;
    SetPt(right, 8, pokePt.x, pokePt.y, pokePt.z);
    auto d1 = dorsal.Step(0, occludedLeft, right, hmd, 2.10);
    assert(d1.visible && d1.pose_locked);
    assert((d1.just_clicked_mask & (1u << DorsalBtn_Primary)) != 0);

    // Eye wink test: natural bilateral blink (<150ms) ignored; deliberate left wink (>=200ms) fires once
    EyeBlinkHook blink{};
    // Feed synthetic OSC packet for LeftEyeLid = 0.1, RightEyeLid = 0.9
    const uint8_t oscLeftClosed[] = {
        '/','E','y','e','O','p','e','n','n','e','s','s','L','e','f','t', 0,0,0,0,
        ',','f',0,0, 0x3d,0xcc,0xcc,0xcd  // 0.1f big-endian
    };
    const uint8_t oscRightOpen[] = {
        '/','E','y','e','O','p','e','n','n','e','s','s','R','i','g','h','t', 0,0,0,
        ',','f',0,0, 0x3f,0x66,0x66,0x66  // 0.9f big-endian
    };
    assert(blink.FeedOscPacket(oscLeftClosed, sizeof(oscLeftClosed), 5.0));
    assert(blink.FeedOscPacket(oscRightOpen, sizeof(oscRightOpen), 5.0));
    auto e0 = blink.Evaluate(0.1f, 0.9f, 5.05);
    assert(!e0.left_wink_click);
    auto e1 = blink.Evaluate(0.1f, 0.9f, 5.22);
    assert(e1.left_wink_click && !e1.right_wink_click);
    std::printf("[PASS] Back-of-hand dorsal button pokes and OSC eye-wink detector\n");
}

int main() {
    TestBentFingerAndSelectableAimModes();
    TestPinchStabilizationAndDragUnlock();
    TestFullGestureMatrixAndRouter();
    TestDorsalButtonsAndEyeWink();
    std::printf("All fh_core_tests passed!\n");
    return 0;
}
