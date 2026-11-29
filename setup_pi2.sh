#!/bin/bash
# Second half of setup (after apt): onnxruntime + service. Safe to re-run.
set -e
# pip download/resolve of onnxruntime hangs the 512 MB Zero, so the wheel is copied from the
# laptop (wheels/) and its few runtime deps come from apt.
if ! python3 -c "import onnxruntime" 2>/dev/null; then
  sudo apt-get install -y python3-flatbuffers python3-packaging python3-protobuf
  # no pip on the image: a wheel is a zip, unpack it straight into site-packages
  SITE=/usr/local/lib/python3.13/dist-packages
  sudo mkdir -p $SITE
  sudo nice -n 10 python3 -m zipfile -e ~/fpv-osd/wheels/onnxruntime-*.whl $SITE
fi
python3 -c "import onnxruntime as o; print('ort', o.__version__)"
sudo cp ~/fpv-osd/fpv-osd.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable fpv-osd.service
echo "--- config.txt tail"; tail -6 /boot/firmware/config.txt
echo "--- cmdline"; cat /boot/firmware/cmdline.txt
echo SETUP-DONE
