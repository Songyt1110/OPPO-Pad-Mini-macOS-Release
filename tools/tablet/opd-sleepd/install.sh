#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# install.sh install <path of the built opd-sleepd> [opd-sleepd options] | remove | status      run on the tablet as root
# Puts automatic sleep in place of org.unixnu.desktop-awake (caffeinate, which keeps the tablet awake for good). "remove" brings that back.
L=org.unixnu.opd-sleepd; P=/Library/LaunchDaemons/$L.plist; B=/usr/local/libexec/opd-sleepd; OLD=org.unixnu.desktop-awake
[ "$(id -u)" = 0 ] || { echo "needs root"; exit 1; }
case "$1" in
install)
    [ -x "$2" ] || { echo "no program at $2"; exit 1; }
    sysctl -n kern.opd2515.screen_wait > /dev/null 2>&1 || { echo "this kernel cannot do it"; exit 1; }
    src=$2; shift 2; launchctl bootout system/$L 2> /dev/null
    mkdir -p /usr/local/libexec && install -m 755 -o root -g wheel "$src" $B || exit 1
    args="<string>/bin/sh</string><string>-c</string><string>grep -q '^sleep.depth ' '/Library/Application Support/org.unixnu.OPDTune/settings' || /usr/sbin/sysctl -w kern.opd2515.sleep_depth=3; exec $B $*</string>"
    cat > $P <<X
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
<key>Label</key><string>$L</string>
<key>ProgramArguments</key><array>$args</array>
<key>RunAtLoad</key><true/><key>KeepAlive</key><true/><key>ThrottleInterval</key><integer>30</integer>
<key>StandardOutPath</key><string>/var/log/opd-sleepd.log</string><key>StandardErrorPath</key><string>/var/log/opd-sleepd.log</string>
</dict></plist>
X
    chown root:wheel $P; chmod 644 $P; plutil -lint $P || exit 1
    launchctl disable system/$OLD; launchctl bootout system/$OLD 2> /dev/null
    launchctl enable system/$L; launchctl bootstrap system $P && echo "automatic sleep is on";;
remove)
    launchctl bootout system/$L 2> /dev/null; rm -f $P $B
    launchctl enable system/$OLD; launchctl bootstrap system /Library/LaunchDaemons/$OLD.plist 2> /dev/null
    echo "automatic sleep is off, the tablet stays awake as before";;
status)
    launchctl print system/$L 2> /dev/null | grep -E 'state =|pid =' | head -2; launchctl print system/$OLD 2> /dev/null | grep -E 'state =' | head -1
    tail -12 /var/log/opd-sleepd.log 2> /dev/null;;
*) sed -n 2,3p "$0"; exit 2;;
esac
