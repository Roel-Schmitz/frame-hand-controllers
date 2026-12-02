# FrameHands Virtual Controllers (PCVR + Steam Frame Standalone)

Full in-game hand-tracked SteamVR virtual controller emulation for the **Valve Steam Frame**—working both streamed over **Steam Link VR on Windows 11 (PCVR)** and natively on **SteamOS ARM64 (Standalone)**.

Built on the camera & 21-joint MediaPipe/ncnn hand-tracking pipeline from [FrameHands](https://github.com/AlistairBishop06/frametop-hands-only) / [Frametop](https://github.com/DeeJanuz/frametop), extended with a cross-platform OpenVR `ITrackedDeviceServerDriver`, selectable distal-fingertip and head-gaze laser pointers, pre-pinch ray stabilization, full controller button gestures, and back-of-hand virtual buttons.

---

## Highlights

- **In-Game Dual Virtual Controllers (`FH-VirtualHand-Left` & `Right`):** Emulates `oculus_touch` controllers so legacy OpenVR, SteamVR Input, and OpenXR apps (such as **Whirligig**) attach their native laser pointer and receive analog + digital Trigger clicks out of the box—without overwriting your physical Steam Frame (`frame_controller`) bindings.
- **Selectable Aim Ray & Head-Gaze Dot Pointer:**
  - **Distal Fingertip Ray (Default: Index Finger):** Aligns with the two end digits (`PIP -> DIP -> TIP`) so the laser shoots straight out of the fingertip even when your finger is bent. Selectable across **Index**, **Middle**, **Ring**, **Pinky**, or **Thumb**.
  - **Head Gaze Dot Pointer:** Follows where you turn your head while hand pinches/gestures click.
- **Pre-Pinch Stabilization & Drag Unlock:** Progressively locks angular ray motion as thumb and index approach each other so pinching never jerks the laser off small UI buttons, while unlocking smoothly into 1:1 whole-hand dragging when held and moved.
- **Hand Modes & Physical Controller Management:**
  - **Both Hands**, **Right Hand Only**, and **Left Hand Only** modes with configurable on-the-fly swap gestures (**Palm-Facing Double-Pinch** or **Wrist Flip**).
  - SteamVR Dashboard settings menu (**FrameHands**) to toggle **Physical Left/Right** and **Virtual Left/Right**, switch between **Auto-Yield**, **Manual**, and **Always On**, and optionally enable hard physical-controller muting.
- **Full Button Coverage:**
  - **Pinch & Curl Matrix:** `Thumb+Index` = Analog/Click Trigger, `Thumb+Middle` = `B/Y`, `Thumb+Ring` = `A/X`, palm-gated `Thumb+Pinky` = `System/Menu`, 3-finger `Middle+Ring+Pinky` curl = `Grip` (leaving Index free for Trigger), and `Thumb-on-Fist` = Virtual Joystick.
  - **Back-of-Hand Virtual Buttons:** Lightweight dorsal overlays (`A/X`, `B/Y`, `SYS`, `SWAP`) anchored to the back of each hand when looking at it, poked by the opposite index finger.
  - **Experimental Eye-Wink Hook:** Optional SteamVR OSC (`UDP 9015`) single-eye wink trigger click (disabled by default).

---

## Build & Install (Windows 11 PCVR)

From a Visual Studio `x64` Developer / BuildTools environment:

```powershell
cmake -S . -B build-win64 -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build-win64
ctest --test-dir build-win64 --output-on-failure
powershell -ExecutionPolicy Bypass -File scripts/install-windows.ps1
```

On the **Steam Frame**, `fh-pcvr-bridge.py` (or native `fh-bridge`) streams sequence-locked HMD-local 21-joint hand frames over the direct 6GHz AP (`10.35.78.x`) or LAN (`UDP 19470`) with automatic discovery (`UDP 19471`) and zero Space Calibrator setup.

---

## Credits, Contributors & License

- **Roel Schmitz** — Project direction, design, and maintenance of the In-Game Virtual Controller edition.
- **Antigravity (Google DeepMind)** — AI contributor & co-developer (cross-platform OpenVR virtual controller driver, distal fingertip/gaze aim stabilizer, modular gesture engine, dorsal UI, and PCVR UDP bridge).
- **Upstream Foundations:**
  - [DeeJanuz/frametop](https://github.com/DeeJanuz/frametop) — Original Steam Frame `ft-camd` DMA-BUF camera broker and `ft-hands` 21-joint ncnn tracker.
  - [AlistairBishop06/frametop-hands-only](https://github.com/AlistairBishop06/frametop-hands-only) — Standalone FrameHands extraction and dashboard assets.

Code in this repository is licensed under the **MIT License** (see [LICENSE](LICENSE)). Bundled third-party fonts and MediaPipe/ncnn models retain their respective notices in `dashboard/assets/Inter-LICENSE.txt`, `hands/camd/LICENSE.FrameEyeCameraFeed`, and `hands/models/NOTICE` (note that optional fine-tuned student weights fetched at build time are licensed under CC BY-NC 4.0).
