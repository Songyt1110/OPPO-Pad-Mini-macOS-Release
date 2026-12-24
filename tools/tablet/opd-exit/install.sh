#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# as root on the tablet: install.sh [remove]
cd "$(dirname "$0")" || exit 1; P=/Library/LaunchDaemons/org.unixnu.opd-exit.plist
if [ "$1" = remove ]; then launchctl bootout system/org.unixnu.opd-exit 2>/dev/null; rm -f "$P" /usr/local/libexec/opd-exit.sh; echo removed; exit 0; fi
launchctl bootout system/org.unixnu.opd-exit 2>/dev/null; while launchctl print system/org.unixnu.opd-exit >/dev/null 2>&1; do sleep 0.5; done
mkdir -p /usr/local/libexec; install -o root -g wheel -m 755 opd-exit.sh /usr/local/libexec/opd-exit.sh && install -o root -g wheel -m 644 org.unixnu.opd-exit.plist "$P" && plutil -lint "$P" && launchctl bootstrap system "$P" && echo installed
