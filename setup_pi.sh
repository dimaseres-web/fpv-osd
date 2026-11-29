#!/bin/bash
# One-time Pi setup for fpv-osd: UART for the FC, composite (PAL) TV out, packages, service.
# Run as the normal user with sudo rights, with overlayfs DISABLED. Reboot afterwards.
set -e
CFG=/boot/firmware/config.txt
CMD=/boot/firmware/cmdline.txt
sudo mount -o remount,rw /boot/firmware     # boot partition may be read-only (overlay protection)
sudo cp -n $CFG $CFG.bak-fpvosd || true
sudo cp -n $CMD $CMD.bak-fpvosd || true

# UART on GPIO14/15: no login console on it, hardware UART enabled, Bluetooth off so the
# full PL011 UART (stable baud rate) is the one on the pins -> /dev/serial0 = ttyAMA0.
sudo raspi-config nonint do_serial_cons 1
sudo raspi-config nonint do_serial_hw 0
grep -q '^dtoverlay=disable-bt' $CFG || echo 'dtoverlay=disable-bt' | sudo tee -a $CFG >/dev/null
sudo systemctl disable --now hciuart.service 2>/dev/null || true
# a login prompt on the FC UART steals bytes, one on tty1 draws over the TV picture
sudo systemctl mask --now serial-getty@ttyAMA0.service serial-getty@serial0.service serial-getty@ttyS0.service getty@tty1.service

# Composite video out (TV pad on the Zero), PAL; HDMI off so /dev/fb0 is the TV output.
sudo sed -i 's/^dtoverlay=vc4-kms-v3d$/dtoverlay=vc4-kms-v3d,composite/' $CFG
grep -q '^enable_tvout=1' $CFG || echo 'enable_tvout=1' | sudo tee -a $CFG >/dev/null
sudo sed -i 's/ video=[^ ]*//g; s/$/ video=Composite-1:720x576@50ie video=HDMI-A-1:d vt.global_cursor_default=0 consoleblank=0/' $CMD
# no text console drawn over the video
sudo sed -i 's/ console=tty1//' $CMD

sudo apt-get update
sudo apt-get install -y python3-opencv python3-numpy python3-serial v4l-utils python3-picamera2
pip3 install --break-system-packages --no-cache-dir onnxruntime

sudo cp ~/fpv-osd/fpv-osd.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable fpv-osd.service
echo "--- config.txt tail"; tail -6 $CFG
echo "--- cmdline"; cat $CMD
echo SETUP-DONE
