#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SOURCE_PNG="$ROOT_DIR/openpilot/selfdrive/assets/images/starpilot_boot.png"
SOURCE_JPG="$ROOT_DIR/openpilot/selfdrive/assets/images/starpilot_boot.jpg"
TARGET_PNG="/usr/comma/bg.png"
TARGET_JPG="/usr/comma/bg.jpg"

[[ -f /AGNOS ]] || exit 0

need_png=false
need_jpg=false
if [[ -f "$SOURCE_PNG" && -f "$TARGET_PNG" ]] && ! cmp -s "$SOURCE_PNG" "$TARGET_PNG"; then
  need_png=true
fi
if [[ -f "$SOURCE_JPG" && -f "$TARGET_JPG" ]] && ! cmp -s "$SOURCE_JPG" "$TARGET_JPG"; then
  need_jpg=true
fi

if ! "$need_png" && ! "$need_jpg"; then
  exit 0
fi

mount_options="$(findmnt -n -o OPTIONS --target /)"
restore_readonly=false
case ",$mount_options," in
  *,ro,*) restore_readonly=true ;;
  *,rw,*) ;;
  *) echo "Could not determine boot image filesystem permissions" >&2; exit 1 ;;
esac

staged_png="$TARGET_PNG.aviator-$$"
staged_jpg="$TARGET_JPG.aviator-$$"
cleanup() {
  local result=$?
  sudo -n rm -f -- "$staged_png" "$staged_jpg" || true
  if "$restore_readonly"; then
    sudo -n mount -o remount,ro / || return 1
  fi
  return "$result"
}
trap cleanup EXIT

if "$restore_readonly"; then
  sudo -n mount -o remount,rw /
fi

if "$need_png"; then
  sudo -n install -m 0644 -- "$SOURCE_PNG" "$staged_png"
  cmp -s "$SOURCE_PNG" "$staged_png"
  sudo -n mv -f -- "$staged_png" "$TARGET_PNG"
  sync -f "$TARGET_PNG"
fi

if "$need_jpg"; then
  sudo -n install -m 0644 -- "$SOURCE_JPG" "$staged_jpg"
  cmp -s "$SOURCE_JPG" "$staged_jpg"
  sudo -n mv -f -- "$staged_jpg" "$TARGET_JPG"
  sync -f "$TARGET_JPG"
fi
