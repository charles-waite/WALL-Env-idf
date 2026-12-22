#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REV_DIR="${ROOT_DIR}/sdkconfig.revisions"

usage() {
  cat <<USAGE
Usage:
  tools/build-revision.sh [v1|v2|--all] [--flash]

Examples:
  tools/build-revision.sh v1
  tools/build-revision.sh v2 --flash
  tools/build-revision.sh --all

Notes:
  - Revision overlays live in sdkconfig.revisions/<rev>.defaults
  - This script always runs set-target to regenerate sdkconfig from the selected defaults.
  - With no revision argument, a timed prompt is shown:
      A=v2, B=v1, C=both; timeout defaults to v2.
USAGE
}

choose_revision_timed() {
  local timeout_secs="${BUILD_REVISION_TIMEOUT_SECS:-5}"
  local choice=""

  echo "[build-revision] Select build target:" >&2
  echo "  A) v2 (default)" >&2
  echo "  B) v1" >&2
  echo "  C) both" >&2
  echo -n "[build-revision] Enter A/B/C within ${timeout_secs}s: " >&2
  if ! read -r -t "${timeout_secs}" choice; then
    printf '\n[build-revision] No selection received. Defaulting to v2.\n' >&2
    echo "v2"
    return 0
  fi

  case "${choice}" in
    [Aa]|"") echo "v2" ;;
    [Bb]) echo "v1" ;;
    [Cc]) echo "--all" ;;
    *)
      echo "[build-revision] Invalid selection '${choice}'. Defaulting to v2." >&2
      echo "v2"
      ;;
  esac
}

build_one() {
  local rev="$1"
  local do_flash="$2"
  local overlay="${REV_DIR}/${rev}.defaults"

  if [[ ! -f "${overlay}" ]]; then
    echo "Missing revision overlay: ${overlay}"
    exit 1
  fi

  local sdk_defaults="sdkconfig.defaults;${overlay}"
  local build_dir="${ROOT_DIR}/builds/revisions/${rev}_esp32c6"
  local out_dir="${ROOT_DIR}/builds/artifacts/${rev}"
  local sdk_config_args=(-D SDKCONFIG_DEFAULTS="${sdk_defaults}" -D SDKCONFIG="${build_dir}/sdkconfig")

  echo "[build-revision] Building revision '${rev}' with ${sdk_defaults}"
  IDF_BUILD_DIR="${build_dir}" "${ROOT_DIR}/tools/idf.sh" "${sdk_config_args[@]}" set-target esp32c6
  IDF_BUILD_DIR="${build_dir}" "${ROOT_DIR}/tools/idf.sh" "${sdk_config_args[@]}" build

  mkdir -p "${out_dir}"
  cp "${build_dir}/wall_env_idf.bin" "${out_dir}/wall_env_idf_${rev}.bin"
  cp "${build_dir}/wall_env_idf.elf" "${out_dir}/wall_env_idf_${rev}.elf"
  cp "${build_dir}/partition_table/partition-table.bin" "${out_dir}/partition-table_${rev}.bin"
  cp "${build_dir}/bootloader/bootloader.bin" "${out_dir}/bootloader_${rev}.bin"
  mkdir -p "${out_dir}/standard"
  cp "${build_dir}/wall_env_idf.bin" "${out_dir}/standard/wall-env-${rev}-standard.bin"

  echo "[build-revision] Artifacts exported to ${out_dir}"

  if [[ "${do_flash}" == "true" ]]; then
    echo "[build-revision] Flashing revision '${rev}'"
    IDF_BUILD_DIR="${build_dir}" "${ROOT_DIR}/tools/idf.sh" "${sdk_config_args[@]}" flash
  fi
}

rev_arg=""
flash="false"

for arg in "$@"; do
  case "${arg}" in
    -h|--help) usage; exit 0 ;;
    --flash) flash="true" ;;
    --mmws-compatible) echo "Matter temperature sharing is now included in the standard build." >&2 ;;
    --all|v1|v2) rev_arg="${arg}" ;;
    *)
      echo "Unknown argument: ${arg}"
      usage
      exit 2
      ;;
  esac
done

if [[ -z "${rev_arg}" ]]; then
  rev_arg="$(choose_revision_timed)"
fi

case "${rev_arg}" in
  --all)
    if [[ "${flash}" == "true" ]]; then
      echo "--flash is only supported with a single revision"
      exit 2
    fi
    build_one v1 false
    build_one v2 false
    ;;
  v1|v2)
    build_one "${rev_arg}" "${flash}"
    ;;
  *)
    usage
    exit 2
    ;;
esac
