#pragma once

#include <openvr_driver.h>
#include <cstdint>

namespace fh {

// Opt-in vtable pose filter on IVRServerDriverHost::TrackedDevicePoseUpdated.
// By default (when `muteLeft == false && muteRight == false`), this is never installed and touches nothing.
// When the user enables `Force-Mute Physical` in settings AND toggles Physical Left or Right OFF,
// it intercepts pose updates from physical controllers on that hand and marks them disconnected.
class PhysicalMuteHook {
public:
    static void UpdateConfig(vr::IVRServerDriverHost *host,
                             bool enableHook,
                             bool muteLeft,
                             bool muteRight,
                             uint32_t ignoreObjLeft,
                             uint32_t ignoreObjRight);
    static void Uninstall();
};

}  // namespace fh
