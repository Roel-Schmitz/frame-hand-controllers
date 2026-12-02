#include "driver/physical_mute_hook.h"

#include <atomic>
#include <cstring>

#ifdef _WIN32
#include <windows.h>
#else
#include <sys/mman.h>
#include <unistd.h>
#endif

namespace fh {

namespace {
using PoseUpdatedFn = void (*)(vr::IVRServerDriverHost *, uint32_t, const vr::DriverPose_t &, uint32_t);

std::atomic<bool> g_installed{false};
std::atomic<bool> g_muteLeft{false};
std::atomic<bool> g_muteRight{false};
std::atomic<uint32_t> g_ignoreLeft{vr::k_unTrackedDeviceIndexInvalid};
std::atomic<uint32_t> g_ignoreRight{vr::k_unTrackedDeviceIndexInvalid};

void **g_vtableSlot = nullptr;
PoseUpdatedFn g_origPoseUpdated = nullptr;

void HookedTrackedDevicePoseUpdated(vr::IVRServerDriverHost *self,
                                    uint32_t unWhichDevice,
                                    const vr::DriverPose_t &newPose,
                                    uint32_t unPoseStructSize) {
    if (unWhichDevice != 0 &&
        unWhichDevice != g_ignoreLeft.load(std::memory_order_relaxed) &&
        unWhichDevice != g_ignoreRight.load(std::memory_order_relaxed) &&
        (g_muteLeft.load(std::memory_order_relaxed) || g_muteRight.load(std::memory_order_relaxed)) &&
        unPoseStructSize >= sizeof(vr::DriverPose_t)) {
        auto *props = vr::VRProperties();
        if (props) {
            const auto c = props->TrackedDeviceToPropertyContainer(unWhichDevice);
            vr::ETrackedPropertyError err = vr::TrackedProp_Success;
            const int32_t cls = props->GetInt32Property(c, vr::Prop_DeviceClass_Int32, &err);
            if (err == vr::TrackedProp_Success && cls == vr::TrackedDeviceClass_Controller) {
                const int32_t role = props->GetInt32Property(c, vr::Prop_ControllerRoleHint_Int32, &err);
                const bool isLeft  = (role == vr::TrackedControllerRole_LeftHand);
                const bool isRight = (role == vr::TrackedControllerRole_RightHand);
                if ((isLeft && g_muteLeft.load(std::memory_order_relaxed)) ||
                    (isRight && g_muteRight.load(std::memory_order_relaxed))) {
                    vr::DriverPose_t muted = newPose;
                    muted.deviceIsConnected = false;
                    muted.poseIsValid = false;
                    muted.result = vr::TrackingResult_Uninitialized;
                    g_origPoseUpdated(self, unWhichDevice, muted, unPoseStructSize);
                    return;
                }
            }
        }
    }
    g_origPoseUpdated(self, unWhichDevice, newPose, unPoseStructSize);
}

bool PatchSlot(void **slot, void *replacement) {
#ifdef _WIN32
    DWORD oldProt = 0;
    if (!VirtualProtect(slot, sizeof(void *), PAGE_EXECUTE_READWRITE, &oldProt)) return false;
    *slot = replacement;
    VirtualProtect(slot, sizeof(void *), oldProt, &oldProt);
    return true;
#else
    const long pageSize = sysconf(_SC_PAGESIZE);
    if (pageSize <= 0) return false;
    const uintptr_t addr = reinterpret_cast<uintptr_t>(slot);
    void *page = reinterpret_cast<void *>(addr & ~uintptr_t(pageSize - 1));
    if (mprotect(page, static_cast<size_t>(pageSize), PROT_READ | PROT_WRITE | PROT_EXEC) != 0) {
        if (mprotect(page, static_cast<size_t>(pageSize), PROT_READ | PROT_WRITE) != 0) return false;
    }
    *slot = replacement;
    mprotect(page, static_cast<size_t>(pageSize), PROT_READ | PROT_EXEC);
    return true;
#endif
}
}  // namespace

void PhysicalMuteHook::UpdateConfig(vr::IVRServerDriverHost *host,
                                    bool enableHook,
                                    bool muteLeft,
                                    bool muteRight,
                                    uint32_t ignoreObjLeft,
                                    uint32_t ignoreObjRight) {
    g_ignoreLeft.store(ignoreObjLeft, std::memory_order_relaxed);
    g_ignoreRight.store(ignoreObjRight, std::memory_order_relaxed);
    g_muteLeft.store(enableHook && muteLeft, std::memory_order_relaxed);
    g_muteRight.store(enableHook && muteRight, std::memory_order_relaxed);

    // Only install vtable hook if the user explicitly enabled Force-Mute Physical!
    if (enableHook && !g_installed.load() && host) {
        // In IVRServerDriverHost_006: [0]=TrackedDeviceAdded, [1]=TrackedDevicePoseUpdated
        void **vtable = *reinterpret_cast<void ***>(host);
        if (vtable && vtable[1]) {
            g_vtableSlot = &vtable[1];
            g_origPoseUpdated = reinterpret_cast<PoseUpdatedFn>(vtable[1]);
            if (PatchSlot(g_vtableSlot, reinterpret_cast<void *>(&HookedTrackedDevicePoseUpdated))) {
                g_installed.store(true);
                vr::VRDriverLog()->Log("driver_framehands: opt-in physical controller mute hook enabled\n");
            }
        }
    }
}

void PhysicalMuteHook::Uninstall() {
    g_muteLeft.store(false);
    g_muteRight.store(false);
    if (g_installed.load() && g_vtableSlot && g_origPoseUpdated) {
        PatchSlot(g_vtableSlot, reinterpret_cast<void *>(g_origPoseUpdated));
        g_installed.store(false);
    }
}

}  // namespace fh
