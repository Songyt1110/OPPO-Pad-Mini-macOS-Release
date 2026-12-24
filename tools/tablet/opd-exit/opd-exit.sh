#!/bin/bash
# SPDX-License-Identifier: BSD-2-Clause-Patent
# opd-exit.sh   makes shutdown and restart ~5 s shorter
# When the system goes down launchd asks every program to end (SIGTERM) and ends those that do not with SIGKILL after several seconds.
# Driver extensions, the helpers for USB stick file systems and hybridsearchd never react here, so every shutdown waits for that, and
# after 2 s macOS also records a "shutdown stall" report. This job sleeps until launchd asks it to end too and then ends the ones above at once.
# It does nothing while the desktop still runs, that is, when somebody only stops or replaces this job.
trap 'bye=1' TERM
while [ -z "$bye" ]; do sleep 86400 & p=$!; wait $p; done
kill $p 2>/dev/null
# By now pkill, pgrep and user names no longer work (they need services that are gone); ps does.
running() { ps axo pid,command | awk -v w="$1" '$0 ~ w && $0 !~ /awk/ {print $1}'; }
end() { local p; p=$(running "$1"); [ -n "$p" ] && kill -KILL $p && ended="$ended $(echo $p)"; }
for i in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15; do sleep 0.1; [ -z "$(running /WindowServer)" ] && break; done
[ -z "$(running /WindowServer)" ] || exit 0
for again in 1 2 3; do
    end 'DriverExtensions/.*[.]dext/'
    end '/usr/libexec/hybridsearchd'
    # A stick that can be written is left to its helper: it may still have data for it.
    # Without an answer from mount nobody knows, and it is left alone too.
    if list=$(mount) && [ -n "$list" ] && ! printf '%s\n' "$list" | grep fskit | grep -qv read-only; then end 'com[.]apple[.]fskit[.]'; fi
    sleep 0.2
done
echo "$(date '+%F %T') desktop gone after $i x 0.1 s, ended:$ended, left: $(ps axo comm | sed 1d | grep -vE 'defunct|^\(' | awk -F/ '{print $NF}' | grep -vE '^(launchd|bash|ps|sed|grep|awk|tr)$' | tr '\n' ' ')" >> /var/log/opd-exit.log
