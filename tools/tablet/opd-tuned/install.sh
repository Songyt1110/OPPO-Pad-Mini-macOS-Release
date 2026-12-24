#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# install.sh install <path of the built opd-tuned> | remove | status      run on the tablet as root
# opd-tuned passes macOS's energy mode to the driver and keeps the hardware settings of the control centre. "remove": the driver's defaults after a restart.
L=org.unixnu.opd-tuned; P=/Library/LaunchDaemons/$L.plist; B=/usr/local/libexec/opd-tuned; D="/Library/Application Support/org.unixnu.OPDTune"
[ "$(id -u)" = 0 ] || { echo "needs root"; exit 1; }
case "$1" in
install)
    [ -x "$2" ] || { echo "no program at $2"; exit 1; }
    launchctl bootout system/$L 2> /dev/null
    mkdir -p /usr/local/libexec "$D" && install -m 755 -o root -g wheel "$2" $B || exit 1
    chown root:admin "$D"; chmod 775 "$D"   # the control centre runs as the user, an administrator
    install -m 644 -o root -g wheel "$(dirname "$0")/$L.plist" $P && plutil -lint $P || exit 1
    launchctl enable system/$L; launchctl bootstrap system $P && echo "hardware settings are kept";;
remove) launchctl bootout system/$L 2> /dev/null; rm -f $P $B; echo "removed; $D is left";;
status) launchctl print system/$L 2> /dev/null | grep -E 'state =|pid =' | head -2; cat "$D/settings" 2> /dev/null; tail -12 /var/log/opd-tuned.log 2> /dev/null;;
*) sed -n 2,3p "$0"; exit 2;;
esac
