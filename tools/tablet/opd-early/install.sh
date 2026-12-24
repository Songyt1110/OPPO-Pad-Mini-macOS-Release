#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# as root on the tablet: install.sh [remove]
cd "$(dirname "$0")" || exit 1; P=/Library/LaunchDaemons/org.unixnu.opd-early.plist
if [ "$1" = remove ]; then launchctl bootout system/org.unixnu.opd-early 2>/dev/null; rm -f "$P" /usr/local/libexec/opd-early.sh; echo removed; exit 0; fi
mkdir -p /usr/local/libexec; install -o root -g wheel -m 755 opd-early.sh /usr/local/libexec/opd-early.sh && install -o root -g wheel -m 644 org.unixnu.opd-early.plist "$P" && plutil -lint "$P" && echo "installed, works from the next start on"
