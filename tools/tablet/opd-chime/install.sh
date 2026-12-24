#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# as root on the tablet: install.sh [remove]
cd "$(dirname "$0")" || exit 1; P=/Library/LaunchAgents/org.unixnu.opd-chime.plist; U=$(stat -f %u /dev/console)
[ "$U" = 0 ] && U=$(id -u "$(defaults read /Library/Preferences/com.apple.loginwindow lastUserName 2>/dev/null)" 2>/dev/null)
launchctl bootout "gui/$U/org.unixnu.opd-chime" 2>/dev/null
if [ "$1" = remove ]; then rm -f "$P" /usr/local/libexec/opd-chime; echo removed; exit 0; fi
clang -O2 -Wall -o opd-chime opd-chime.c -framework CoreFoundation -framework IOKit -framework AudioToolbox -framework SystemConfiguration || exit 1
mkdir -p /usr/local/libexec; install -o root -g wheel -m 755 opd-chime /usr/local/libexec/opd-chime && install -o root -g wheel -m 644 org.unixnu.opd-chime.plist "$P" && plutil -lint "$P" && launchctl bootstrap "gui/$U" "$P" && echo "installed for $U"
