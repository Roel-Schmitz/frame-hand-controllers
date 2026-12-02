#pragma once

#include "core/aim_stabilizer.h"
#include "core/gesture_engine.h"
#include "core/vec_math.h"

#include <openvr_driver.h>
#include <cstdint>
#include <string>

namespace fh {

class VirtualController : public vr::ITrackedDeviceServerDriver {
public:
    explicit VirtualController(int side);  // 0 = Left, 1 = Right

    vr::EVRInitError Activate(uint32_t objectId) override;
    void Deactivate() override;
    void EnterStandby() override;
    void *GetComponent(const char *componentNameAndVersion) override;
    void DebugRequest(const char *request, char *responseBuffer, uint32_t responseBufferSize) override;
    vr::DriverPose_t GetPose() override;

    uint32_t ObjectId() const { return object_id_; }
    const char *SerialNumber() const { return serial_.c_str(); }

    void UpdateFrame(bool connected,
                     const AimResult &aim,
                     const ControllerButtonState &buttons);

private:
    int side_ = 0;
    std::string serial_;
    uint32_t object_id_ = vr::k_unTrackedDeviceIndexInvalid;
    vr::PropertyContainerHandle_t props_ = vr::k_ulInvalidPropertyContainer;

    bool role_claimed_ = false;
    bool reported_disconnected_ = false;
    bool first_inputs_sent_ = false;
    vr::DriverPose_t pose_{};

    ControllerButtonState sent_{};

    vr::VRInputComponentHandle_t trig_val_ = 0, trig_click_ = 0, trig_touch_ = 0;
    vr::VRInputComponentHandle_t grip_val_ = 0, grip_click_ = 0, grip_touch_ = 0;
    vr::VRInputComponentHandle_t stick_x_ = 0, stick_y_ = 0, stick_click_ = 0, stick_touch_ = 0;
    vr::VRInputComponentHandle_t pri_click_ = 0, pri_touch_ = 0;  // A (Right) / X (Left)
    vr::VRInputComponentHandle_t sec_click_ = 0, sec_touch_ = 0;  // B (Right) / Y (Left)
    vr::VRInputComponentHandle_t sys_click_ = 0, sys_touch_ = 0;
    vr::VRInputComponentHandle_t thumbrest_touch_ = 0;
    vr::VRInputComponentHandle_t haptic_ = 0;

    vr::VRInputComponentHandle_t pose_tip_ = 0;
    vr::VRInputComponentHandle_t pose_aim_ = 0;
    vr::VRInputComponentHandle_t pose_grip_ = 0;
    vr::VRInputComponentHandle_t pose_xr_grip_ = 0;
};

}  // namespace fh
