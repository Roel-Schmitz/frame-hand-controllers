#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
out=${1:-$root/dist}
mkdir -p "$out"
out=$(cd "$out" && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir -p "$tmp/hands/build" "$tmp/hands/camd" "$tmp/hands/models" "$tmp/renderer/build" "$tmp/renderer/assets" "$tmp/pointer/build" "$tmp/pointer/driver/fh_pointer/bin/linuxarm64" "$tmp/config" "$tmp/services" "$tmp/licenses" "$tmp/dashboard/build" "$tmp/dashboard/assets" "$tmp/scripts"
cp "$root/hands/build/fh-camd" "$root/hands/build/fh-hands" "$tmp/hands/build/"
cp "$root/hands/camd/LICENSE.FrameEyeCameraFeed" "$tmp/hands/camd/"
cp "$root/hands/build/jsoncpp/src/jsoncpp-89e2973c754a9c02a49974d839779b151e95afd6/LICENSE" "$tmp/licenses/jsoncpp-LICENSE"
cp -a "$root/hands/models/ncnn" "$root/hands/models/student" "$tmp/hands/models/"
cp "$root/hands/models/NOTICE" "$tmp/hands/models/"
cp "$root/hands/models.pin" "$tmp/hands/"
cp "$root/renderer/build/framehands-view" "$tmp/renderer/build/"
cp "$root/dashboard/build/framehands-dashboard" "$tmp/dashboard/build/"
cp "$root/dashboard/assets/InterVariable.ttf" "$root/dashboard/assets/Inter-LICENSE.txt" "$tmp/dashboard/assets/"
cp -a "$root/renderer/assets/hands" "$tmp/renderer/assets/"
cp "$root/pointer/build/fh-input" "$root/pointer/build/driver_fh_pointer.so" "$tmp/pointer/build/"
cp -a "$root/pointer/driver/fh_pointer/". "$tmp/pointer/driver/fh_pointer/"
cp "$root/pointer/build/driver_fh_pointer.so" "$tmp/pointer/driver/fh_pointer/bin/linuxarm64/"
cp "$root/config/default.conf" "$tmp/config/"
cp "$root/services/"*.service "$tmp/services/"
mkdir -p "$tmp/controller/bridge" "$tmp/controller/build"
cp "$root/controller/bridge/fh-pcvr-bridge.py" "$tmp/controller/bridge/"
if [[ -d "$root/build-arm64/framehands_driver" ]]; then
  cp -a "$root/build-arm64/framehands_driver" "$tmp/controller/build/"
  cp "$root/build-arm64/framehands-overlay" "$root/build-arm64/fh-bridge" "$tmp/controller/build/"
fi
cp "$root/framehands" "$root/install.sh" "$root/uninstall.sh" "$root/README.md" "$root/LICENSE" "$tmp/"
cp "$root/scripts/framehands-updater.py" "$tmp/scripts/"
printf '%s\n' "${GITHUB_REF_NAME:-v0.0.0}" > "$tmp/.framehands-release-tag"
git -C "$root" rev-parse HEAD > "$tmp/.framehands-source-commit"
tar --sort=name --mtime='@0' --owner=0 --group=0 --numeric-owner \
    -C "$tmp" -czf "$out/framehands-aarch64.tar.gz" .
tar -tzf "$out/framehands-aarch64.tar.gz" > "$tmp/manifest"
for required in install.sh framehands .framehands-source-commit .framehands-release-tag scripts/framehands-updater.py hands/build/fh-camd hands/build/fh-hands \
    hands/models/student/hand.ncnn.bin hands/models/ncnn/hand.ncnn.bin \
    renderer/build/framehands-view dashboard/build/framehands-dashboard dashboard/assets/InterVariable.ttf dashboard/assets/Inter-LICENSE.txt \
    pointer/build/fh-input pointer/build/driver_fh_pointer.so \
    pointer/driver/fh_pointer/bin/linuxarm64/driver_fh_pointer.so \
    pointer/driver/fh_pointer/driver.vrdrivermanifest config/default.conf \
    services/framehands-input.service services/framehands-game-monitor.service licenses/jsoncpp-LICENSE; do
  grep -Fxq "./$required" "$tmp/manifest" || { echo "release is missing $required" >&2; exit 1; }
done
(cd "$out" && sha256sum framehands-aarch64.tar.gz > SHA256SUMS)
echo "$out/framehands-aarch64.tar.gz"
