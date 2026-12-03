#!/usr/bin/env bash
set -euo pipefail

APP="$HOME/.local/share/framehands/app"
mkdir -p "$APP/controller/bridge"
cp -f /tmp/fh-pcvr-bridge.py "$APP/controller/bridge/fh-pcvr-bridge.py"
chmod 755 "$APP/controller/bridge/fh-pcvr-bridge.py"

# Disable stock game-pauser, 2D-only fh-input/fh_pointer, old 3D ghost-hand mesh view, and aggressive watchdog
~/.local/bin/framehands games-off || true
~/.local/bin/framehands touch-off || true
~/.local/bin/framehands visuals-off || true
sed -i 's/^GESTURE_INPUT=.*/GESTURE_INPUT=0/; s/^PAUSE_IN_GAMES=.*/PAUSE_IN_GAMES=0/; s/^RENDER=.*/RENDER=0/; s/^AUTO_RECOVER=.*/AUTO_RECOVER=0/; s/^CONTROLLER_EMULATION=.*/CONTROLLER_EMULATION=1/' "$HOME/.config/framehands/config"
systemctl --user stop framehands-input.service framehands-game-monitor.service framehands-view.service framehands-watchdog.service framehands-dashboard.service 2>/dev/null || true
systemctl --user disable framehands-input.service framehands-game-monitor.service framehands-view.service framehands-watchdog.service framehands-dashboard.service 2>/dev/null || true
rm -f "/run/user/$(id -u)/framehands/game-paused"
env XDG_CONFIG_HOME="$HOME/.config" LD_LIBRARY_PATH=/opt/steamvr/bin/linuxarm64 /opt/steamvr/bin/linuxarm64/vrpathreg removedriver "$APP/pointer/driver/fh_pointer" 2>/dev/null || true

cat > "$HOME/.config/systemd/user/framehands-bridge.service" <<EOF
[Unit]
Description=FrameHands PCVR Hand Skeleton UDP Bridge
After=steamvr.service framehands-track.service
Requisite=steamvr.service
Wants=framehands-track.service
PartOf=steamvr.service

[Service]
ExecStart=/usr/bin/python3 $APP/controller/bridge/fh-pcvr-bridge.py --target 10.35.78.20 --target 192.168.178.60
Restart=on-failure
RestartSec=2
TimeoutStopSec=5

[Install]
WantedBy=steamvr.service
EOF

systemctl --user daemon-reload
systemctl --user enable --now framehands-bridge.service
systemctl --user start framehands-camd.service framehands-track.service
sleep 1
systemctl --user is-active framehands-camd.service framehands-track.service framehands-bridge.service
