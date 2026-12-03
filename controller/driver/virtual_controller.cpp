#include "driver/virtual_controller.h"

#include <cmath>
#include <cstring>

namespace fh {

static vr::HmdMatrix34_t RelativeMatrix34(const Pose3D &parent, const Pose3D &child) {
    const Quat inv = parent.rot.Conjugate();
    const Vec3 relPos = Rotate(inv, child.pos - parent.pos);
    const Quat relRot = Normalize(inv * child.rot);
    const Vec3 x = Rotate(relRot, {1.0, 0.0, 0.0});
    const Vec3 y = Rotate(relRot, {0.0, 1.0, 0.0});
    const Vec3 z = Rotate(relRot, {0.0, 0.0, 1.0});
    return vr::HmdMatrix34_t{{{float(x.x), float(y.x), float(z.x), float(relPos.x)},
                              {float(x.y), float(y.y), float(z.y), float(relPos.y)},
                              {float(x.z), float(y.z), float(z.z), float(relPos.z)}}};
}

VirtualController::VirtualController(int side)
    : side_(side),
      serial_(side == 1 ? "FH-VirtualHand-Right" : "FH-VirtualHand-Left") {}

vr::EVRInitError VirtualController::Activate(uint32_t objectId) {
    object_id_ = objectId;
    auto *vrProps = vr::VRProperties();
    props_ = vrProps->TrackedDeviceToPropertyContainer(objectId);

    vrProps->SetStringProperty(props_, vr::Prop_TrackingSystemName_String, "oculus");
    vrProps->SetStringProperty(props_, vr::Prop_ManufacturerName_String, "Oculus");
    vrProps->SetStringProperty(props_, vr::Prop_ModelNumber_String,
                               side_ == 1 ? "Oculus Quest2 (Right Controller)" : "Oculus Quest2 (Left Controller)");
    vrProps->SetStringProperty(props_, vr::Prop_SerialNumber_String, serial_.c_str());
    vrProps->SetStringProperty(props_, vr::Prop_RegisteredDeviceType_String,
                               side_ == 1 ? "oculus/FH-VirtualHand-Right" : "oculus/FH-VirtualHand-Left");
    vrProps->SetStringProperty(props_, vr::Prop_ControllerType_String, "oculus_touch");
    vrProps->SetStringProperty(props_, vr::Prop_InputProfilePath_String, "{oculus}/input/touch_profile.json");
    vrProps->SetStringProperty(props_, vr::Prop_RenderModelName_String, "{framehands}/rendermodels/fh_hand_invisible");

    vrProps->SetInt32Property(props_, vr::Prop_DeviceClass_Int32, vr::TrackedDeviceClass_Controller);
    // Assign the Left/Right hand role ONCE at activation and NEVER churn Prop_ControllerRoleHint_Int32 per frame!
    // Churning RoleHint or deviceIsConnected on brief camera dropouts triggers SteamVR "Too many binding loads" storms.
    vrProps->SetInt32Property(props_, vr::Prop_ControllerRoleHint_Int32,
                              side_ == 1 ? vr::TrackedControllerRole_RightHand : vr::TrackedControllerRole_LeftHand);
    vrProps->SetInt32Property(props_, vr::Prop_ControllerHandSelectionPriority_Int32, 100);
    vrProps->SetBoolProperty(props_, vr::Prop_WillDriftInYaw_Bool, false);
    vrProps->SetBoolProperty(props_, vr::Prop_DeviceProvidesBatteryStatus_Bool, false);
    vrProps->SetBoolProperty(props_, vr::Prop_NeverTracked_Bool, false);

    vrProps->SetInt32Property(props_, vr::Prop_Axis0Type_Int32, vr::k_eControllerAxis_Joystick);
    vrProps->SetInt32Property(props_, vr::Prop_Axis1Type_Int32, vr::k_eControllerAxis_Trigger);
    vrProps->SetInt32Property(props_, vr::Prop_Axis2Type_Int32, vr::k_eControllerAxis_Trigger);
    vrProps->SetUint64Property(props_, vr::Prop_SupportedButtons_Uint64,
        vr::ButtonMaskFromId(vr::k_EButton_System) |
        vr::ButtonMaskFromId(vr::k_EButton_ApplicationMenu) |
        vr::ButtonMaskFromId(vr::k_EButton_Grip) |
        vr::ButtonMaskFromId(vr::k_EButton_A) |
        vr::ButtonMaskFromId(vr::k_EButton_SteamVR_Touchpad) |
        vr::ButtonMaskFromId(vr::k_EButton_SteamVR_Trigger));

    auto *in = vr::VRDriverInput();
    in->CreateScalarComponent(props_, "/input/trigger/value", &trig_val_,
                              vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedOneSided);
    in->CreateBooleanComponent(props_, "/input/trigger/click", &trig_click_);
    in->CreateBooleanComponent(props_, "/input/trigger/touch", &trig_touch_);

    in->CreateScalarComponent(props_, "/input/grip/value", &grip_val_,
                              vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedOneSided);
    in->CreateBooleanComponent(props_, "/input/grip/click", &grip_click_);
    in->CreateBooleanComponent(props_, "/input/grip/touch", &grip_touch_);

    in->CreateScalarComponent(props_, "/input/joystick/x", &stick_x_,
                              vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedTwoSided);
    in->CreateScalarComponent(props_, "/input/joystick/y", &stick_y_,
                              vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedTwoSided);
    in->CreateBooleanComponent(props_, "/input/joystick/click", &stick_click_);
    in->CreateBooleanComponent(props_, "/input/joystick/touch", &stick_touch_);

    if (side_ == 1) {
        in->CreateBooleanComponent(props_, "/input/a/click", &pri_click_);
        in->CreateBooleanComponent(props_, "/input/a/touch", &pri_touch_);
        in->CreateBooleanComponent(props_, "/input/b/click", &sec_click_);
        in->CreateBooleanComponent(props_, "/input/b/touch", &sec_touch_);
    } else {
        in->CreateBooleanComponent(props_, "/input/x/click", &pri_click_);
        in->CreateBooleanComponent(props_, "/input/x/touch", &pri_touch_);
        in->CreateBooleanComponent(props_, "/input/y/click", &sec_click_);
        in->CreateBooleanComponent(props_, "/input/y/touch", &sec_touch_);
    }
    in->CreateBooleanComponent(props_, "/input/system/click", &sys_click_);
    in->CreateBooleanComponent(props_, "/input/system/touch", &sys_touch_);
    in->CreateBooleanComponent(props_, "/input/thumbrest/touch", &thumbrest_touch_);
    in->CreateHapticComponent(props_, "/output/haptic", &haptic_);

    in->CreatePoseComponent(props_, "/pose/tip", &pose_tip_);
    in->CreatePoseComponent(props_, "/pose/openxr_aim", &pose_aim_);
    in->CreatePoseComponent(props_, "/pose/handgrip", &pose_grip_);
    in->CreatePoseComponent(props_, "/pose/openxr_grip", &pose_xr_grip_);

    pose_ = {};
    pose_.qWorldFromDriverRotation.w = 1.0;
    pose_.qDriverFromHeadRotation.w = 1.0;
    pose_.deviceIsConnected = false;
    pose_.poseIsValid = false;
    pose_.result = vr::TrackingResult_Uninitialized;
    role_claimed_ = true;
    reported_disconnected_ = false;
    first_inputs_sent_ = false;
    return vr::VRInitError_None;
}

void VirtualController::Deactivate() {
    object_id_ = vr::k_unTrackedDeviceIndexInvalid;
}

void VirtualController::EnterStandby() {}

void *VirtualController::GetComponent(const char *) {
    return nullptr;
}

void VirtualController::DebugRequest(const char *, char *responseBuffer, uint32_t responseBufferSize) {
    if (responseBufferSize > 0) responseBuffer[0] = '\0';
}

vr::DriverPose_t VirtualController::GetPose() {
    return pose_;
}

void VirtualController::UpdateFrame(bool connected,
                                    const AimResult &aim,
                                    const ControllerButtonState &buttons) {
    if (object_id_ == vr::k_unTrackedDeviceIndexInvalid) return;

    // `connected` ONLY changes when the user toggles the controller on/off in settings or switches
    // Physical vs Virtual sets (NOT when a hand leaves camera view!).
    // When `connected == true` and the hand is temporarily out of view (`!aim.valid`), we keep
    // `deviceIsConnected = true` and set `poseIsValid = false` (OutOfRange) so SteamVR NEVER reloads bindings!
    const bool poseValid = connected && aim.valid;

    if (connected != role_claimed_) {
        const int32_t role = connected
            ? (side_ == 1 ? vr::TrackedControllerRole_RightHand : vr::TrackedControllerRole_LeftHand)
            : vr::TrackedControllerRole_OptOut;
        vr::VRProperties()->SetInt32Property(props_, vr::Prop_ControllerRoleHint_Int32, role);
        vr::VRProperties()->SetInt32Property(props_, vr::Prop_ControllerHandSelectionPriority_Int32, connected ? 100 : -1);
        role_claimed_ = connected;
    }

    vr::DriverPose_t p{};
    p.qWorldFromDriverRotation.w = 1.0;
    p.qDriverFromHeadRotation.w = 1.0;
    p.deviceIsConnected = connected;
    p.poseIsValid = poseValid;
    p.result = !connected ? vr::TrackingResult_Uninitialized
             : poseValid  ? vr::TrackingResult_Running_OK
                          : vr::TrackingResult_Running_OutOfRange;

    if (poseValid) {
        p.vecPosition[0] = aim.ray_pose.pos.x;
        p.vecPosition[1] = aim.ray_pose.pos.y;
        p.vecPosition[2] = aim.ray_pose.pos.z;
        p.qRotation = {aim.ray_pose.rot.w, aim.ray_pose.rot.x, aim.ray_pose.rot.y, aim.ray_pose.rot.z};
    } else {
        p.vecPosition[0] = pose_.vecPosition[0];
        p.vecPosition[1] = pose_.vecPosition[1];
        p.vecPosition[2] = pose_.vecPosition[2];
        p.qRotation = pose_.qRotation.w != 0.0 ? pose_.qRotation : vr::HmdQuaternion_t{1.0, 0.0, 0.0, 0.0};
    }
    pose_ = p;

    if (connected || !reported_disconnected_) {
        vr::VRServerDriverHost()->TrackedDevicePoseUpdated(object_id_, pose_, sizeof(vr::DriverPose_t));
        reported_disconnected_ = !connected;
    }

    auto *in = vr::VRDriverInput();
    if (poseValid) {
        vr::HmdMatrix34_t identity{{{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}}};
        vr::HmdMatrix34_t gripOffset = RelativeMatrix34(aim.ray_pose, aim.grip_pose);
        if (pose_tip_)     in->UpdatePoseComponent(pose_tip_, &identity, 0.0);
        if (pose_aim_)     in->UpdatePoseComponent(pose_aim_, &identity, 0.0);
        if (pose_grip_)    in->UpdatePoseComponent(pose_grip_, &gripOffset, 0.0);
        if (pose_xr_grip_) in->UpdatePoseComponent(pose_xr_grip_, &gripOffset, 0.0);
    }

    const ControllerButtonState b = poseValid ? buttons : ControllerButtonState{};
    auto updBool = [&](vr::VRInputComponentHandle_t h, bool cur, bool &prev) {
        if (h && (!first_inputs_sent_ || cur != prev)) {
            in->UpdateBooleanComponent(h, cur, 0.0);
            prev = cur;
        }
    };
    auto updScalar = [&](vr::VRInputComponentHandle_t h, float cur, float &prev) {
        if (h && (!first_inputs_sent_ || std::fabs(cur - prev) > 1e-4f)) {
            in->UpdateScalarComponent(h, cur, 0.0);
            prev = cur;
        }
    };

    updScalar(trig_val_, b.trigger_value, sent_.trigger_value);
    updBool(trig_click_, b.trigger_click, sent_.trigger_click);
    updBool(trig_touch_, b.trigger_touch, sent_.trigger_touch);

    updScalar(grip_val_, b.grip_value, sent_.grip_value);
    updBool(grip_click_, b.grip_click, sent_.grip_click);
    updBool(grip_touch_, b.grip_touch, sent_.grip_touch);

    updScalar(stick_x_, b.joystick_x, sent_.joystick_x);
    updScalar(stick_y_, b.joystick_y, sent_.joystick_y);
    updBool(stick_click_, b.joystick_click, sent_.joystick_click);
    updBool(stick_touch_, b.joystick_touch, sent_.joystick_touch);

    updBool(pri_click_, b.primary_click, sent_.primary_click);
    updBool(pri_touch_, b.primary_touch, sent_.primary_touch);
    updBool(sec_click_, b.secondary_click, sent_.secondary_click);
    updBool(sec_touch_, b.secondary_touch, sent_.secondary_touch);

    updBool(sys_click_, b.system_click, sent_.system_click);
    updBool(sys_touch_, b.system_click, sent_.thumbrest_touch);

    first_inputs_sent_ = true;
}

}  // namespace fh
