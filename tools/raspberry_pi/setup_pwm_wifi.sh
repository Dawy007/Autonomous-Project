#!/bin/bash
# One-time setup for the car's Raspberry Pi. Run:  sudo bash ~/hw_tests/setup_pwm_wifi.sh
#  1. Wi-Fi power saving off, now and after every boot (stops SSH dropouts).
#  2. Hardware PWM usable by the 'dialout' group (no sudo needed for the servo afterwards).
#  3. Test: hardware PWM on GPIO12 at 50 Hz, 1500 us (servo centre, 90 deg). Results go to a log.
LOG=/home/jarvis/hw_tests/setup_pwm_wifi.log
exec > >(tee "$LOG") 2>&1
[ "$(id -u)" -eq 0 ] || { echo "Run with sudo: sudo bash $0"; exit 1; }

echo "== 1. Wi-Fi power saving"
pkill -f servo_lgpio.py && echo "stopped leftover servo_lgpio.py"
iw dev wlan0 set power_save off
cat > /etc/udev/rules.d/70-wifi-powersave.rules <<'EOF'
ACTION=="add", SUBSYSTEM=="net", KERNEL=="wlan0", RUN+="/usr/sbin/iw dev wlan0 set power_save off"
EOF
iw dev wlan0 get power_save

echo "== 2. PWM permissions for group dialout"
cat > /etc/udev/rules.d/71-pwm-dialout.rules <<'EOF'
SUBSYSTEM=="pwm*", PROGRAM="/bin/sh -c 'chgrp -R dialout /sys/class/pwm/ /sys/devices/platform/soc/*.pwm/pwm/ && chmod -R g+rwX /sys/class/pwm/ /sys/devices/platform/soc/*.pwm/pwm/'"
EOF
udevadm control --reload-rules
P=/sys/class/pwm/pwmchip0
[ -d $P/pwm0 ] || echo 0 > $P/export
sleep 0.5
udevadm trigger --subsystem-match=pwm
sleep 0.5
chgrp -R dialout /sys/class/pwm/ /sys/devices/platform/soc/*.pwm/pwm/ 2>/dev/null
chmod -R g+rwX /sys/class/pwm/ /sys/devices/platform/soc/*.pwm/pwm/ 2>/dev/null
ls -l $P/pwm0/ | grep -E "period|duty|enable"

echo "== 3. Hardware PWM test: GPIO12, 20 ms period, 1500 us pulse"
for step in "enable 0" "period 20000000" "duty_cycle 1500000" "enable 1"; do
  set -- $step
  if echo "$2" > $P/pwm0/$1 2>/tmp/pwm_err; then echo "write $1=$2: ok"; else echo "write $1=$2: FAILED: $(cat /tmp/pwm_err)"; fi
done
echo "readback: period=$(cat $P/pwm0/period) duty=$(cat $P/pwm0/duty_cycle) enable=$(cat $P/pwm0/enable)"

echo "== diagnostics"
uname -r
grep -nE "^dtoverlay=pwm|^dtparam=audio" /boot/firmware/config.txt
ls /proc/device-tree/soc/ | grep -i pwm
for d in /proc/device-tree/soc/pwm@*; do printf "%s status=%s\n" "$d" "$(tr -d '\0' < $d/status 2>/dev/null)"; done
grep -iE "pwm" /sys/kernel/debug/clk/clk_summary 2>/dev/null | head -5
command -v pinctrl >/dev/null && pinctrl get 12
dmesg | grep -iE "pwm" | tail -8
echo "== done. Log saved to $LOG"
