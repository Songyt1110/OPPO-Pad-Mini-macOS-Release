#!/bin/bash
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Builds build/SwitchToMacOS.apk without Gradle. ANDROID_SDK = SDK folder with build-tools 36.0.0 and platform 36, JAVA_HOME = a JDK 17 or newer.
# KEYSTORE / KEYPASS = your own signing key; without them a throw-away key is made in build/ (an update then needs an uninstall first).
set -e; cd "$(dirname "$0")"; J=${JAVA_HOME:?set JAVA_HOME}; S=${ANDROID_SDK:?set ANDROID_SDK}; B="$S/build-tools/36.0.0"; A="$S/platforms/android-36/android.jar"
x() { local n=$1; shift; if [ -e "$B/$n.exe" ]; then "$B/$n.exe" "$@"; else "$B/$n" "$@"; fi; }
j() { local n=$1; shift; "$J/bin/java" -cp "$B/lib/$n.jar" "$@"; }
rm -rf build/cls build/*.apk build/*.zip build/classes.dex; mkdir -p build/cls
x aapt2 compile --dir res -o build/res.zip
x aapt2 link -o build/base.apk -I "$A" --manifest AndroidManifest.xml build/res.zip
"$J/bin/javac" -nowarn --release 17 -cp "$A" -d build/cls src/org/opdswitch/macos/*.java
j d8 com.android.tools.r8.D8 --release --min-api 34 --lib "$A" --output build build/cls/org/opdswitch/macos/*.class
"$J/bin/jar" -uf0 build/base.apk -C build classes.dex 2>/dev/null || "$J/bin/jar" --update --no-manifest --no-compress --file build/base.apk -C build classes.dex
x zipalign -f 4 build/base.apk build/al.apk
K=${KEYSTORE:-build/throwaway.jks}; P=${KEYPASS:-throwaway}
[ -f "$K" ] || "$J/bin/keytool" -genkeypair -keystore "$K" -storepass "$P" -alias switch -keyalg EC -groupname secp256r1 -validity 10000 -dname "CN=SwitchToMacOS"
j apksigner com.android.apksigner.ApkSignerTool sign --ks "$K" --ks-pass "pass:$P" --out build/SwitchToMacOS.apk build/al.apk
j apksigner com.android.apksigner.ApkSignerTool verify --verbose build/SwitchToMacOS.apk | head -4; ls -la build/SwitchToMacOS.apk
