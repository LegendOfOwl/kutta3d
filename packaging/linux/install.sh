#!/bin/sh
# Installs Kutta 3D for the current user. Remove it with: ./install.sh --remove
set -e
here=$(cd "$(dirname "$0")" && pwd)
bin="$HOME/.local/bin"
data="${XDG_DATA_HOME:-$HOME/.local/share}"
apps="$data/applications"
icons="$data/icons/hicolor/256x256/apps"
if [ "$1" = "--remove" ]; then
    rm -f "$bin/kutta3d" "$apps/kutta3d.desktop" "$icons/kutta3d.png"
    echo "Removed."
    exit 0
fi
mkdir -p "$bin" "$apps" "$icons"
install -m 644 "$here/kutta3d.png" "$icons/kutta3d.png"
install -m 755 "$here/kutta3d" "$bin/kutta3d"
sed "s|^Exec=.*|Exec=\"$bin/kutta3d\"|" "$here/kutta3d.desktop" > "$apps/kutta3d.desktop"
echo "Installed: $bin/kutta3d"
