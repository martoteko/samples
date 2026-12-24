#!/bin/bash
# Installs WMX3 3.7 for x86_64 Linux and a Rerun environment.
#   sudo ./setup-linux.sh                    into /opt
#   ./setup-linux.sh --unprivileged [DIR]    without root, into DIR (default ~/wmx3)
set -euo pipefail
root=
if [ "${1:-}" = --unprivileged ]; then
  mkdir -p "${2:-$HOME/wmx3}"
  root=$(cd "${2:-$HOME/wmx3}" && pwd)
fi
url=https://github.com/movensys/wmx-r2/releases/download/release-0.3/20261113_WMX3_v3.7_Linux_x86.zip
sum=5d6d6daa54154cacb76c76c9a9a12702433246a2cd8f6f4101cb1c0f2a80b3b6
if [ -n "$root" ]; then [ -e "$root/opt/wmx3/.complete" ]; else dpkg -s wmx3-robot-installer >/dev/null 2>&1; fi || {
  d=$(mktemp -d)
  trap 'rm -rf "$d"' EXIT
  curl -fsSL --retry 3 -o "$d/wmx3.zip" "$url"
  echo "$sum  $d/wmx3.zip" | sha256sum -c -
  python3 -I -m zipfile -e "$d/wmx3.zip" "$d/x"
  # The default Module.ini needs a module from the second package.
  for package in wmx3-installer_x86.deb wmx3-robot-installer_x86.deb; do
    if [ -n "$root" ]; then dpkg-deb -x "$d/x/$package" "$root"; else dpkg -i "$d/x/$package"; fi
  done
  [ -z "$root" ] || touch "$root/opt/wmx3/.complete"
}
mkdir -p "$root/opt"
[ -x "$root/opt/rerun-venv/bin/pip" ] || python3 -m venv "$root/opt/rerun-venv"
"$root/opt/rerun-venv/bin/pip" install -q "rerun-sdk==0.47.0"
