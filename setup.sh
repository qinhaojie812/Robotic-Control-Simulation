#!/usr/bin/env bash

set -Eeuo pipefail

readonly WORKSPACE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
readonly ROS_DISTRO_NAME="${ROS_DISTRO:-jazzy}"
readonly ROS_SETUP_FILE="/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
readonly BUILD_TYPE="${BUILD_TYPE:-RelWithDebInfo}"
readonly MANIFEST="${WORKSPACE_ROOT}/dependencies.repos"
readonly CTC_PACKAGE="computed_torque_controller"

ctc_only=0
check_only=0

log() {
  printf '[Robotic_Dynamic_Control] %s\n' "$*"
}

fail() {
  printf '[Robotic_Dynamic_Control] ERROR: %s\n' "$*" >&2
  exit 1
}

usage() {
  printf '%s\n' \
    'Usage: ./setup.sh [--ctc-only] [--check]' \
    '  --ctc-only  Install and build the FR3 CTC dependency chain.' \
    '  --check     Verify local source pins and system dependencies without installing or building.' \
    '  --help      Show this help.' \
    'Defaults: build the full workspace; ROS_DISTRO=jazzy; BUILD_TYPE=RelWithDebInfo.'
}

for option in "$@"; do
  case "${option}" in
    --ctc-only) ctc_only=1 ;;
    --check) check_only=1 ;;
    --help|-h) usage; exit 0 ;;
    *) usage >&2; fail "Unknown option: ${option}" ;;
  esac
done

[[ -f "${ROS_SETUP_FILE}" ]] || fail \
  "ROS 2 ${ROS_DISTRO_NAME} was not found at ${ROS_SETUP_FILE}. Install it first or set ROS_DISTRO."

# ROS/ament setup hooks may read optional, unset environment variables.
set +u
# shellcheck disable=SC1090
source "${ROS_SETUP_FILE}"
set -u

for command_name in git vcs rosdep colcon python3; do
  command -v "${command_name}" >/dev/null 2>&1 || fail \
    "Missing '${command_name}'. See the bootstrap prerequisites in README.md."
done

cd "${WORKSPACE_ROOT}"

log "Checking pinned third-party repositories"
missing_manifest="$(python3 - "${MANIFEST}" "${WORKSPACE_ROOT}/src" "${check_only}" <<'PY'
import re
import subprocess
import sys
from pathlib import Path

import yaml

manifest, src, check_only = sys.argv[1:]
repositories = yaml.safe_load(Path(manifest).read_text(encoding="utf-8"))["repositories"]
missing = {}
errors = []


def git(path, *args):
    return subprocess.run(
        ["git", "--no-optional-locks", "-C", str(path), *args],
        capture_output=True, text=True, check=False,
    )


for name, spec in repositories.items():
    relative_path = Path(name)
    version = spec["version"]
    if (relative_path.is_absolute() or ".." in relative_path.parts
            or spec["type"] != "git" or not re.fullmatch(r"[0-9a-f]{40}", version)):
        errors.append(f"{name}: expected a relative path and a full Git commit hash")
        continue
    checkout = Path(src) / relative_path
    if not checkout.exists() and not checkout.is_symlink():
        if check_only == "1":
            errors.append(f"{name}: checkout missing; run setup without --check")
        else:
            missing[name] = spec
        continue

    root = git(checkout, "rev-parse", "--show-toplevel")
    head = git(checkout, "rev-parse", "HEAD")
    if root.returncode or head.returncode or Path(root.stdout.strip()) != checkout.resolve():
        errors.append(f"{name}: existing path is not the expected standalone Git checkout")
        continue
    if head.stdout.strip() != version:
        errors.append(f"{name}: HEAD {head.stdout.strip()} differs from pinned {version}")
        continue
    modules = git(checkout, "submodule", "status", "--recursive")
    if modules.returncode or any(line.startswith(("-", "+", "U")) for line in modules.stdout.splitlines()):
        errors.append(f"{name}: initialize or reconcile Git submodules before rerunning setup")
    dirty = git(checkout, "status", "--porcelain", "--untracked-files=no")
    if dirty.stdout:
        print(f"Warning: {name} contains local tracked changes; they will be used as-is.",
              file=sys.stderr)

if errors:
    print("\n".join(errors), file=sys.stderr)
    sys.exit(1)
if missing:
    print(yaml.safe_dump({"repositories": missing}, sort_keys=False), end="")
PY
)" || fail "Source check failed. Existing checkouts were left unchanged."

if [[ -n "${missing_manifest}" ]]; then
  mkdir -p src
  log "Importing missing third-party repositories"
  # Parent and nested repositories must be cloned in manifest order.
  vcs import src --recursive --retry 3 --workers 1 <<< "${missing_manifest}"
fi

build_selection=()
if (( ctc_only )); then
  build_selection=(--packages-up-to "${CTC_PACKAGE}")
fi
package_paths="$(colcon --log-base /dev/null list --base-paths src --paths-only \
  "${build_selection[@]}")"
[[ -n "${package_paths}" ]] || fail "No packages selected in src."
mapfile -t rosdep_paths <<< "${package_paths}"
rosdep_args=(--from-paths "${rosdep_paths[@]}" --ignore-src --rosdistro "${ROS_DISTRO_NAME}")

if (( check_only )); then
  rosdep check "${rosdep_args[@]}"
  log "Local source pins and system dependencies checked."
  exit 0
fi

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  command -v sudo >/dev/null 2>&1 || fail \
    "rosdep is not initialized and sudo is unavailable. Run 'sudo rosdep init' manually."
  log "Initializing rosdep (sudo may ask for your password)"
  sudo rosdep init
fi

log "Updating rosdep indexes"
rosdep update --rosdistro "${ROS_DISTRO_NAME}"

log "Installing system dependencies"
rosdep install "${rosdep_args[@]}" --yes

log "Building workspace (${BUILD_TYPE})"
colcon build \
  --base-paths src \
  --symlink-install \
  "${build_selection[@]}" \
  --cmake-args "-DCMAKE_BUILD_TYPE=${BUILD_TYPE}"

log "Setup complete"
printf '\nRun these in a fresh shell:\n  source %q\n  source %q\n' \
  "${ROS_SETUP_FILE}" "${WORKSPACE_ROOT}/install/local_setup.bash"
