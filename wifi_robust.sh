#!/bin/bash
# Make Wi-Fi to the laptop hotspot "DIMA" stick: no power save, endless reconnects, and a
# watchdog that bounces Wi-Fi if the gateway stops answering. Writes into the protected
# lower layer when overlayfs is on, so it survives reboots without turning protection off.
set -e
ROOT=/
if findmnt -no FSTYPE / | grep -q overlay; then
  ROOT=/media/root-ro
  sudo mount -o remount,rw $ROOT
fi

sudo tee $ROOT/etc/NetworkManager/conf.d/90-fpv-wifi.conf >/dev/null <<'EOF'
[connection]
# 2 = disable Wi-Fi power saving (main cause of the Zero dropping off the network)
wifi.powersave=2
# 0 = retry autoconnect forever instead of giving up after 4 attempts
connection.autoconnect-retries=0
EOF

sudo tee $ROOT/usr/local/bin/wifi-watchdog >/dev/null <<'EOF'
#!/bin/bash
# Every 20 s ping the default gateway; after 3 misses in a row restart Wi-Fi.
miss=0
while true; do
  gw=$(ip -4 route show default dev wlan0 2>/dev/null | awk '{print $3; exit}')
  if [ -n "$gw" ] && ping -c1 -W3 "$gw" >/dev/null 2>&1; then
    miss=0
  else
    miss=$((miss+1))
  fi
  if [ $miss -ge 3 ]; then
    logger -t wifi-watchdog "gateway lost, restarting wlan0"
    nmcli radio wifi off; sleep 2; nmcli radio wifi on
    miss=0
    sleep 30
  fi
  sleep 20
done
EOF
sudo chmod 755 $ROOT/usr/local/bin/wifi-watchdog

sudo tee $ROOT/etc/systemd/system/wifi-watchdog.service >/dev/null <<'EOF'
[Unit]
Description=Restart Wi-Fi when the gateway stops answering
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
ExecStart=/usr/local/bin/wifi-watchdog
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
EOF
sudo ln -sf /etc/systemd/system/wifi-watchdog.service $ROOT/etc/systemd/system/multi-user.target.wants/wifi-watchdog.service

if [ "$ROOT" != / ]; then
  sync; sudo mount -o remount,ro $ROOT
  # also apply to the running system (overlay view)
  sudo cp $ROOT/etc/NetworkManager/conf.d/90-fpv-wifi.conf /etc/NetworkManager/conf.d/
  sudo cp $ROOT/usr/local/bin/wifi-watchdog /usr/local/bin/
  sudo cp $ROOT/etc/systemd/system/wifi-watchdog.service /etc/systemd/system/
fi
sudo systemctl daemon-reload
sudo systemctl enable --now wifi-watchdog.service
sudo iw dev wlan0 set power_save off
sudo nmcli general reload conf || true
echo "--- power save: $(iw dev wlan0 get power_save)"
echo "--- watchdog: $(systemctl is-active wifi-watchdog)"
echo "--- wifi: $(nmcli -t -f ACTIVE,SSID,SIGNAL dev wifi | grep '^yes')"
echo WIFI-DONE
