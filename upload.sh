#!/usr/bin/env bash
# Builds the robot code and installs it on the Control Hub (Linux).
#   ./upload.sh          Control Hub plugged in with a USB-C cable
#   ./upload.sh wifi     laptop connected to the Control Hub's Wi-Fi
# Needs JDK 17 (JAVA_HOME, or ~/.jdks/temurin-17), the Android SDK (local.properties) and adb.
set -euo pipefail
cd "$(dirname "$0")"
export JAVA_HOME="${JAVA_HOME:-$HOME/.jdks/temurin-17}"
APP=com.qualcomm.ftcrobotcontroller

if [ "${1:-}" = wifi ]; then
    HUB=192.168.43.1:5555
    timeout 10 adb connect "$HUB" || true
else
    HUB=$(adb devices | awk 'NR > 1 && $2 == "device" && $1 !~ /:|^emulator-/ {print $1}')
    if [ "$(echo "$HUB" | grep -c .)" -gt 1 ]; then echo "More than one USB device is plugged in. Unplug the others."; exit 1; fi
fi
if [ -z "$HUB" ] || [ "$(adb -s "$HUB" get-state 2>/dev/null)" != device ]; then
    echo "No Control Hub found. Is the robot on, and the cable (or its Wi-Fi) connected? 'adb devices' shows:"
    adb devices
    exit 1
fi
# Never install on something that is not a robot controller, such as a phone that happens to be plugged in.
if ! adb -s "$HUB" shell pm list packages "$APP" | grep -q "$APP"; then
    echo "$HUB has no Robot Controller app, so it does not look like the Control Hub. Nothing installed."
    exit 1
fi

bash ./gradlew :TeamCode:assembleDebug --offline --no-daemon --max-workers=4 --console=plain -q
adb -s "$HUB" install -r TeamCode/build/outputs/apk/debug/TeamCode-debug.apk
adb -s "$HUB" shell am start -n "$APP/org.firstinspires.ftc.robotcontroller.internal.FtcRobotControllerActivity"
echo "Uploaded. Wait for the Driver Station to reconnect, then pick an OpMode."
