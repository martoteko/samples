#!/bin/bash
# Installs WMX3 3.7 for x86_64 Linux and a Rerun environment. Run as root.
set -euo pipefail
url=https://github.com/movensys/wmx-r2/releases/download/release-0.3/20261113_WMX3_v3.7_Linux_x86.zip
sum=5d6d6daa54154cacb76c76c9a9a12702433246a2cd8f6f4101cb1c0f2a80b3b6
if ! dpkg -s wmx3-robot-installer >/dev/null 2>&1; then
  d=$(mktemp -d)
  trap 'rm -rf "$d"' EXIT
  curl -fsSL --retry 3 -o "$d/wmx3.zip" "$url"
  echo "$sum  $d/wmx3.zip" | sha256sum -c -
  python3 -I -m zipfile -e "$d/wmx3.zip" "$d/x"
  # The default Module.ini needs a module from the second package.
  dpkg -i "$d/x/wmx3-installer_x86.deb"
  dpkg -i "$d/x/wmx3-robot-installer_x86.deb"
fi
[ -x /opt/rerun-venv/bin/python ] || python3 -m venv /opt/rerun-venv
/opt/rerun-venv/bin/pip install -q "rerun-sdk==0.47.0"
