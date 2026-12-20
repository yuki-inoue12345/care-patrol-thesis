#!/bin/bash
set -e
here="$(cd "$(dirname "$0")" && pwd)"
root="$HOME/robotbase_ws_renya"
umask 077
mkdir -p "$HOME/.local/state/care_patrol_app"
exec >>"$HOME/.local/state/care_patrol_app/desktop.log" 2>&1
case "$1" in
  launcher)
    source "$root/bash/activate_koko_env.sh"
    cd "$root"
    exec /usr/bin/python3 -B "$here/normal_launcher.py" ;;
  patrol) exec /usr/bin/python3 -B "$here/care_patrol_app.py" --external-base ;;
  *) exit 2 ;;
esac
