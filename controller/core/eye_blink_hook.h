#pragma once

#include <cstdint>

namespace fh {

struct BlinkEvents {
    bool valid_stream = false;
    bool left_wink_click = false;   // Deliberate left wink (180..650 ms while right eye open)
    bool right_wink_click = false;  // Deliberate right wink (180..650 ms while left eye open)
    float left_openness = 1.0f;
    float right_openness = 1.0f;
};

// Experimental Eye-Tracking Hook (disabled by default unless enabled in settings AND valid eyelid data arrives).
// Supports SteamVR 2.18+ / driver_vrlink OSC eye-tracking packets on UDP port 9015 and frameeyeosc on UDP 9020.
class EyeBlinkHook {
public:
    EyeBlinkHook() = default;
    ~EyeBlinkHook();

    void SetEnabled(bool enabled, uint16_t oscPort = 9015);
    BlinkEvents Step(double nowSec);

    // Pure packet parser & state evaluator (exposed for offline unit tests)
    bool FeedOscPacket(const uint8_t *data, size_t len, double nowSec);
    BlinkEvents Evaluate(float leftOpen, float rightOpen, double nowSec);

private:
    bool enabled_ = false;
    intptr_t sock_ = -1;
    uint16_t port_ = 9015;

    float left_open_ = 1.0f;
    float right_open_ = 1.0f;
    double last_packet_sec_ = -10.0;

    bool left_winking_ = false;
    bool right_winking_ = false;
    double left_wink_since_ = 0.0;
    double right_wink_since_ = 0.0;
    bool left_fired_ = false;
    bool right_fired_ = false;
};

}  // namespace fh
