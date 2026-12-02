#pragma once

#include "core/fh_settings.h"
#include "core/hand_protocol.h"
#include "core/vec_math.h"

#include <filesystem>

namespace fh {

#pragma pack(push, 1)
struct LiveHandSnapshot {
    uint32_t magic = 0x46484C53;  // "FHLS"
    uint32_t version = 1;
    uint64_t seq = 0;             // Even = consistent, odd = writing
    uint64_t timestamp_ms = 0;
    Pose3D   capture_hmd{};
    WireFrame frame{};
};
#pragma pack(pop)

inline std::string DefaultLiveSnapshotPath() {
#ifdef _WIN32
    return (std::filesystem::path(DefaultDataDir()) / "live_frame.bin").string();
#else
    if (const char *xdg = std::getenv("XDG_RUNTIME_DIR")) {
        return (std::filesystem::path(xdg) / "framehands/live_frame.bin").string();
    }
    return (std::filesystem::path(DefaultDataDir()) / "live_frame.bin").string();
#endif
}

}  // namespace fh
