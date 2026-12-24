#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Build, sign, and repackage all 5 open-source companion kits in releases/companion/
# from the latest tools/tablet/ sources, then refresh & verify releases/SHA256SUMS.txt.
#
# Mandatory before every new release image / GitHub Release tag so users always receive
# up-to-date companion apps, daemons, and CLI tools (and so prepare_runtime_inputs.py
# embeds the matching OPDCamera.systemextension CDHash into kernel.macho.trustcache).
#
# Usage:
#   bash scripts/package_companions.sh
#   bash scripts/package_companions.sh --only touchcontrol   # optional single-kit rebuild
#   bash scripts/package_companions.sh --only unlock,hwcheck
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
RELEASE_DIR="$REPO_ROOT/releases"
COMP_DIR="$RELEASE_DIR/companion"

export COPYFILE_DISABLE=1

ONLY_LIST="all"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --only)
      ONLY_LIST="${2:-}"
      shift 2
      ;;
    -h|--help)
      sed -n '2,15p' "$0"
      exit 0
      ;;
    *)
      echo "Unknown argument: $1" >&2
      exit 2
      ;;
  esac
done

want_kit() {
  local name="$1"
  if [[ "$ONLY_LIST" == "all" ]]; then
    return 0
  fi
  [[ ",$ONLY_LIST," == *",$name,"* ]]
}

if ! command -v zstd >/dev/null 2>&1; then
  echo "ERROR: zstd not found (install via: brew install zstd)" >&2
  exit 1
fi

resolve_sign_id() {
  local sid="${OPD_CODESIGN_ID:-}"
  if [[ -z "$sid" ]]; then
    sid="$(security find-identity -v -p codesigning 2>/dev/null | awk -F'"' '/Developer ID Application:/ { print $2; exit }')"
  fi
  if [[ -z "$sid" ]]; then
    sid="$(security find-identity -v -p codesigning 2>/dev/null | awk -F'"' '/Apple Development:/ { print $2; exit }')"
  fi
  if [[ -z "$sid" ]]; then
    sid="-"
  fi
  printf '%s' "$sid"
}

# Keep the staged release on the output filesystem so publishing each verified
# file is a rename. A later build or checksum failure leaves the old set intact.
STAGE_ROOT="$(mktemp -d "$RELEASE_DIR/.opd-companions.XXXXXX")"
trap 'rm -rf "$STAGE_ROOT"' EXIT
STAGED_RELEASE="$STAGE_ROOT/release"
STAGED_COMP_DIR="$STAGED_RELEASE/companion"
mkdir -p "$STAGED_COMP_DIR" "$STAGED_RELEASE/efi"

# 1. OPDTouchControl.app (bundles ControlWidget.appex + opd-updater CLI/daemon + OTA helpers)
if want_kit "touchcontrol"; then
  echo "==> [1/5] Building & packaging OPDTouchControl.app.tar.zst..."
  TC_OUT="$STAGE_ROOT/OPDTouchControl"
  mkdir -p "$TC_OUT"
  bash "$REPO_ROOT/tools/tablet/OPDTouchControl/build_and_install.sh" "$TC_OUT"
  tar -C "$TC_OUT" -cf - OPDTouchControl.app | zstd -19 -T0 -f -o "$STAGED_COMP_DIR/OPDTouchControl.app.tar.zst"
fi

# 2. OPDCamera-kit (OPDCamera.systemextension + LaunchAgent plist + install.sh)
if want_kit "camera"; then
  echo "==> [2/5] Building & packaging OPDCamera-kit.tar.zst..."
  SIGN_ID="$(resolve_sign_id)"
  OPD_SIGN_ID="$SIGN_ID" bash "$REPO_ROOT/tools/tablet/OPDCamera/build_and_install.sh" --build-only
  CAM_STAGE="$STAGE_ROOT/OPDCamera-kit"
  mkdir -p "$CAM_STAGE"
  cp -a /tmp/opd_camera_build/OPDCamera.systemextension "$CAM_STAGE/"
  cp -a /tmp/opd_camera_build/org.unixnu.opd-camera.user.plist "$CAM_STAGE/"
  cat > "$CAM_STAGE/install.sh" <<'CAM_INSTALL'
#!/usr/bin/env bash
set -euo pipefail
KIT_DIR="$(cd "$(dirname "$0")" && pwd)"
UID_NUM="$(id -u)"
launchctl bootout "gui/${UID_NUM}/org.unixnu.opd-camera" 2>/dev/null || true
mkdir -p "$HOME/Library/OPDCamera" "$HOME/Library/LaunchAgents"
rm -rf "$HOME/Library/OPDCamera/OPDCamera.systemextension"
cp -a "$KIT_DIR/OPDCamera.systemextension" "$HOME/Library/OPDCamera/"
sed "s|/Users/macos|$HOME|g" "$KIT_DIR/org.unixnu.opd-camera.user.plist" \
  > "$HOME/Library/LaunchAgents/org.unixnu.opd-camera.plist"
launchctl bootstrap "gui/${UID_NUM}" "$HOME/Library/LaunchAgents/org.unixnu.opd-camera.plist" 2>/dev/null || true
echo "Installed OPDCamera to $HOME/Library/OPDCamera (reboot or reopen camera apps to activate)."
CAM_INSTALL
  chmod 0755 "$CAM_STAGE/install.sh"
  tar -C "$CAM_STAGE" -cf - OPDCamera.systemextension org.unixnu.opd-camera.user.plist install.sh \
    | zstd -19 -T0 -f -o "$STAGED_COMP_DIR/OPDCamera-kit.tar.zst"
fi

# 3. OPDUnlock-kit (OPDUnlockPlugin.bundle + opd-unlockd + opd-unlock-ctl + plist + restore_authdb.sh)
if want_kit "unlock"; then
  echo "==> [3/5] Building & packaging OPDUnlock-kit.tar.zst..."
  UL_OUT="$STAGE_ROOT/OPDUnlock"
  mkdir -p "$UL_OUT"
  bash "$REPO_ROOT/tools/tablet/OPDUnlock/build_and_install.sh" "$UL_OUT"
  cp -a "$REPO_ROOT/tools/tablet/OPDUnlock/org.unixnu.opd-unlockd.plist" "$UL_OUT/"
  cp -a "$REPO_ROOT/tools/tablet/OPDUnlock/restore_authdb.sh" "$UL_OUT/"
  chmod 0644 "$UL_OUT/org.unixnu.opd-unlockd.plist"
  chmod 0755 "$UL_OUT/restore_authdb.sh"
  tar -C "$UL_OUT" -cf - \
    OPDUnlockPlugin.bundle opd-unlockd opd-unlock-ctl org.unixnu.opd-unlockd.plist restore_authdb.sh \
    | zstd -19 -T0 -f -o "$STAGED_COMP_DIR/OPDUnlock-kit.tar.zst"
fi

# 4. opd-hw-check CLI
if want_kit "hwcheck"; then
  echo "==> [4/5] Building & packaging opd-hw-check.tar.zst..."
  HW_OUT="$STAGE_ROOT/hwcheck"
  mkdir -p "$HW_OUT"
  unset SDKROOT
  if [[ -d "/Applications/Xcode.app/Contents/Developer" ]]; then
    export DEVELOPER_DIR="/Applications/Xcode.app/Contents/Developer"
  fi
  SDK="$(xcrun --sdk macosx --show-sdk-path)"
  clang -std=c11 -arch arm64 -mmacosx-version-min=26.0 -isysroot "$SDK" \
    -O2 -Wall -Wextra -Werror \
    -I"$REPO_ROOT/board/opd2515/package" \
    "$REPO_ROOT/tools/tablet/opd-hw-check.c" \
    -o "$HW_OUT/opd-hw-check"
  SIGN_ID="$(resolve_sign_id)"
  codesign --force --sign "$SIGN_ID" "$HW_OUT/opd-hw-check"
  tar -C "$HW_OUT" -cf - opd-hw-check | zstd -19 -T0 -f -o "$STAGED_COMP_DIR/opd-hw-check.tar.zst"
fi

# 5. OPDPenBridge-kit (OPDPenBridge.app + LaunchAgent plist)
if want_kit "penbridge"; then
  echo "==> [5/5] Building & packaging OPDPenBridge-kit.tar.zst..."
  bash "$REPO_ROOT/tools/tablet/OPDPenBridge/build_and_install.sh"
  PB_STAGE="$STAGE_ROOT/OPDPenBridge-kit"
  mkdir -p "$PB_STAGE"
  cp -a "$REPO_ROOT/out/OPDPenBridge.app" "$PB_STAGE/"
  cp -a "$REPO_ROOT/tools/tablet/OPDPenBridge/org.unixnu.opd-pen-bridge.plist" "$PB_STAGE/"
  tar -C "$PB_STAGE" -cf - OPDPenBridge.app org.unixnu.opd-pen-bridge.plist \
    | zstd -19 -T0 -f -o "$STAGED_COMP_DIR/OPDPenBridge-kit.tar.zst"
fi

echo "==> Verifying staged release checksums..."
new_archives=("$STAGED_COMP_DIR"/*.tar.zst)
release_files=(
  LICENSE
  THIRD_PARTY_NOTICES.md
  efi/LICENSE
  efi/UniXNU.efi
  efi/DarwinBoot.efi
  efi/unixnu.toml.template
  companion/OPDTouchControl.app.tar.zst
  companion/OPDCamera-kit.tar.zst
  companion/OPDUnlock-kit.tar.zst
  companion/opd-hw-check.tar.zst
  companion/OPDPenBridge-kit.tar.zst
)
for file in "${release_files[@]}"; do
  if [[ ! -f "$STAGED_RELEASE/$file" ]]; then
    cp -p "$RELEASE_DIR/$file" "$STAGED_RELEASE/$file"
  fi
done
(
  cd "$STAGED_RELEASE"
  {
    echo "# OPPO Pad Mini (OPD2515) macOS 27.3 — Open-Source Release Artifacts SHA-256"
    echo "# Prebuilt kernel / boot.img / trustcache / Data seed binaries are NOT distributed here."
    echo "# Build your own local boot.img from source via docs/BUILD_FROM_SOURCE.md."
    shasum -a 256 "${release_files[@]}"
  } > SHA256SUMS.txt
  shasum -a 256 -c SHA256SUMS.txt
)

mkdir -p "$COMP_DIR"
for archive in "${new_archives[@]}"; do
  if [[ -f "$archive" ]]; then
    mv -f "$archive" "$COMP_DIR/"
  fi
done
mv -f "$STAGED_RELEASE/SHA256SUMS.txt" "$RELEASE_DIR/SHA256SUMS.txt"

if want_kit "camera" && [[ -x /tmp/opd_camera_build/OPDCamera.systemextension/Contents/MacOS/OPDCamera ]]; then
  CAM_CDHASH="$(codesign -dvvv /tmp/opd_camera_build/OPDCamera.systemextension 2>&1 | awk -F= '/^CDHash=/ && !seen { print $2; seen = 1 }')"
  echo "==> NOTE: OPDCamera.systemextension CDHash=${CAM_CDHASH:-unknown}"
  echo "    Re-run 'python3 scripts/prepare_runtime_inputs.py build-gpu-and-trust' before building a release boot.img so TrustCache matches."
fi

echo "PASS: All requested companion kits packaged and releases/SHA256SUMS.txt verified."
