#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BOARD="${1:-xiao}"
DEFAULT_VERSION="$(sed -n 's/^set(PROJECT_VER "\([^"]*\)")$/\1/p' "${ROOT_DIR}/CMakeLists.txt" | head -n 1)"
VERSION="${2:-${DEFAULT_VERSION}}"

case "${BOARD}" in
  xiao|xiao_esp32c6)
    BOARD="xiao"
    BUILD_DIR="${IDF_BUILD_DIR:-${ROOT_DIR}/builds/xiao_esp32c6}"
    ;;
  supermini|supermini_esp32c6)
    BOARD="supermini"
    BUILD_DIR="${IDF_BUILD_DIR:-${ROOT_DIR}/builds/supermini_esp32c6}"
    ;;
  *)
    echo "Usage: tools/package-release.sh [xiao|supermini] [version]"
    echo "Example: tools/package-release.sh xiao v1.2"
    exit 2
    ;;
esac

OUT_DIR="${ROOT_DIR}/builds/releases/${VERSION}"
OUT_BIN="${OUT_DIR}/wall_env_${BOARD}_${VERSION}.bin"
OUT_README="${OUT_DIR}/README_${BOARD}_${VERSION}.txt"

if [[ ! -f "${BUILD_DIR}/flasher_args.json" ]]; then
  echo "[package-release] Missing ${BUILD_DIR}/flasher_args.json. Run the matching board build first." >&2
  exit 2
fi
mkdir -p "${OUT_DIR}"
source "${HOME}/esp-idf/export.sh" >/dev/null
python3 "${ROOT_DIR}/tools/release_metadata.py" merge \
  "${BUILD_DIR}" "${OUT_BIN}" "${OUT_README}" "${BOARD}" "${VERSION}"

ls -lh "${OUT_BIN}" "${OUT_README}"
echo "[package-release] Wrote ${OUT_BIN}"
