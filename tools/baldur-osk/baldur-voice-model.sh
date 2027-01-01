#!/bin/bash
# SPDX-License-Identifier: BSD-2-Clause-Patent
# On-demand SenseVoice int8 offline speech model manager for Baldur OSK (TouchKeys engine).
# Downloads and SHA-256 verifies the pinned sherpa-onnx SenseVoice model (~228 MB extracted)
# so Baldur's built-in TouchKeys keyboard automatically enables offline voice dictation.
set -euo pipefail

MODEL_NAME="sherpa-onnx-sense-voice-zh-en-ja-ko-yue-int8-2024-07-17"
MODEL_URL="${BALDUR_VOICE_MODEL_URL:-https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/${MODEL_NAME}.tar.bz2}"
MODEL_SHA256="7d1efa2138a65b0b488df37f8b89e3d91a60676e416f515b952358d83dfd347e"

if [ "$(id -u)" -eq 0 ]; then
  DEFAULT_DIR="/Library/Application Support/org.baldur.osk/voice"
else
  DEFAULT_DIR="$HOME/Library/Application Support/org.baldur.osk/voice"
fi
DEST_DIR="${BALDUR_VOICE_MODEL_DIR:-$DEFAULT_DIR}"

usage() {
  cat <<'EOF'
Usage: baldur-voice-model <install|status|uninstall>

Manage the SenseVoice int8 offline speech model (~228 MB) for TouchKeys in baldur-osk.
Once installed, reopen the keyboard (or long-press 中/英 -> 语音输入) to enable offline dictation.

Environment overrides:
  BALDUR_VOICE_MODEL_DIR  Override install directory
  BALDUR_VOICE_MODEL_URL  Override tarball download URL (mirror)
EOF
}

find_installed_dir() {
  local d
  for d in \
    "$DEST_DIR" \
    "$HOME/Library/Application Support/org.baldur.osk/voice" \
    "/Library/Application Support/org.baldur.osk/voice" \
    "/Applications/TouchKeys.app/Contents/Resources"; do
    if [ -r "$d/model.int8.onnx" ] && [ -r "$d/tokens.txt" ]; then
      printf '%s\n' "$d"
      return 0
    fi
  done
  return 1
}

cmd_status() {
  local found
  if found="$(find_installed_dir)"; then
    echo "INSTALLED: $found"
    ls -lh "$found/model.int8.onnx" "$found/tokens.txt"
    return 0
  fi
  echo "NOT INSTALLED (target: $DEST_DIR)"
  return 1
}

cmd_install() {
  local tmpdir archive
  tmpdir="$(mktemp -d "${TMPDIR:-/tmp}/baldur-voice.XXXXXX")"
  trap 'rm -rf "${tmpdir:-}"' EXIT
  archive="$tmpdir/${MODEL_NAME}.tar.bz2"

  echo "Downloading SenseVoice int8 model (~155 MB compressed)..."
  echo "  URL: $MODEL_URL"
  curl -fL --retry 3 --retry-delay 3 -o "$archive" "$MODEL_URL"

  echo "Verifying SHA-256..."
  if command -v shasum >/dev/null 2>&1; then
    printf '%s  %s\n' "$MODEL_SHA256" "$archive" | shasum -a 256 -c -
  else
    printf '%s  %s\n' "$MODEL_SHA256" "$archive" | sha256sum -c -
  fi

  echo "Extracting model.int8.onnx and tokens.txt..."
  tar -xjf "$archive" -C "$tmpdir" "${MODEL_NAME}/model.int8.onnx" "${MODEL_NAME}/tokens.txt"

  mkdir -p "$DEST_DIR"
  mv -f "$tmpdir/${MODEL_NAME}/model.int8.onnx" "$DEST_DIR/model.int8.onnx.new"
  mv -f "$tmpdir/${MODEL_NAME}/tokens.txt" "$DEST_DIR/tokens.txt.new"
  chmod 0644 "$DEST_DIR/model.int8.onnx.new" "$DEST_DIR/tokens.txt.new"
  mv -f "$DEST_DIR/model.int8.onnx.new" "$DEST_DIR/model.int8.onnx"
  mv -f "$DEST_DIR/tokens.txt.new" "$DEST_DIR/tokens.txt"

  echo "DONE: SenseVoice offline model installed at $DEST_DIR"
  echo "Reopen the virtual keyboard to use offline voice input (按住说)."
}

cmd_uninstall() {
  rm -f "$DEST_DIR/model.int8.onnx" "$DEST_DIR/tokens.txt"
  rmdir "$DEST_DIR" 2>/dev/null || true
  echo "REMOVED: $DEST_DIR"
}

case "${1:-}" in
  install)   cmd_install ;;
  status)    cmd_status ;;
  uninstall) cmd_uninstall ;;
  -h|--help) usage ;;
  *)         usage >&2; exit 2 ;;
esac
