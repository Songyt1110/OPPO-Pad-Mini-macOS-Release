#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Touch gestures, on-screen keyboard and pen are login agents. launchd holds those back until loginwindow has reopened the last
# session's windows (about 15 s after the desktop is there); a named start is not held back.
n=0
while [ $n -lt 240 ]; do
  u=$(/usr/bin/stat -f %u /dev/console 2>/dev/null)
  if [ -n "$u" ] && [ "$u" != 0 ] && /bin/launchctl print "gui/$u/org.unixnu.opd-touch-ui" >/dev/null 2>&1; then
    for a in opd-touch-ui opd-pen-bridge; do /bin/launchctl kickstart "gui/$u/org.unixnu.$a"; echo "$(/bin/date +%T) $a: $?"; done
    exit 0
  fi
  n=$((n+1)); /bin/sleep 0.25
done
echo "$(/bin/date +%T) no desktop within a minute"
