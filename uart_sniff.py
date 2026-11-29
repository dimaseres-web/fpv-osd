"""Raw UART check: passive listen, then an MSP request, at a few baud rates."""
import serial, sys, time
port = sys.argv[1] if len(sys.argv) > 1 else "/dev/serial0"
for bd in (115200, 57600, 420000, 921600):
    s = serial.Serial(port, bd, timeout=0.2)
    s.reset_input_buffer()
    t = time.time(); passive = b""
    while time.time() - t < 1.2:
        passive += s.read(256)
    s.write(b"$M<\x00\x6c\x6c")          # MSP_ATTITUDE
    time.sleep(0.3)
    resp = s.read(256)
    print(f"{bd}: passive {len(passive)}B {passive[:24].hex(' ')} | msp-resp {len(resp)}B {resp[:24].hex(' ')}", flush=True)
    s.close()
