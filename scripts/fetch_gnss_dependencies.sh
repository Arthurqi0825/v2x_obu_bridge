#!/usr/bin/env bash
set -euo pipefail

package_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source_dir="$(dirname "$package_dir")"

clone_pinned() {
  local name="$1"
  local url="$2"
  local revision="$3"
  local target="${source_dir}/${name}"

  if [[ -e "$target" ]]; then
    if git -C "$target" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
      echo "${name}: already present at $(git -C "$target" rev-parse --short HEAD)"
      return
    fi
    echo "${name}: ${target} exists but is not a Git repository" >&2
    return 1
  fi

  git clone "$url" "$target"
  git -C "$target" checkout --detach "$revision"
  echo "${name}: checked out ${revision}"
}

clone_pinned \
  gnss_comm \
  https://github.com/HKUST-Aerial-Robotics/gnss_comm.git \
  a2035fec1cc427bba184d25ff1fde8dcf23c9ce1
clone_pinned \
  ublox_driver \
  https://github.com/HKUST-Aerial-Robotics/ublox_driver.git \
  7961ab78d93f63077445698c16186b7bfb37fd14
