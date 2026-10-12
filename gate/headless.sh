#!/usr/bin/env bash
# Run a command against a private virtual X display so no window ever appears
# on the user's screen. Starts Xvfb on :77 if it is not already up.
set -uo pipefail
XVFB="$HOME/.local/occt/usr/bin/Xvfb"
if ! pgrep -f 'Xvfb :77' >/dev/null 2>&1; then
  "$XVFB" :77 -screen 0 1920x1200x24 -nolisten tcp >/tmp/xvfb.log 2>&1 &
  for _ in $(seq 20); do [ -e /tmp/.X11-unix/X77 ] && break; sleep 0.2; done
fi
DISPLAY=:77 LIBGL_ALWAYS_SOFTWARE=1 exec "$@"
