"""
Stage-1 Host Smoke Test (Python 3 + pyserial)
Matches Docs/SPEC.md v1.1: CRC-8 (poly=0x07, init=0x00), 921,600 bps 8N1.
"""
import argparse
import struct
import sys
import serial
from serial.tools import list_ports


def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if (c & 0x80) else (c << 1) & 0xFF
    return c


def send_cmd(ser: serial.Serial, cmd: int, payload: bytes = b"") -> tuple[int, bytes]:
    body = bytes([cmd, len(payload)]) + payload
    frame = b"\xAA\x55" + body + bytes([crc8(body)])
    ser.reset_input_buffer()
    ser.write(frame)

    prev = 0
    while True:
        b = ser.read(1)
        if not b:
            raise TimeoutError("Timeout waiting for 0xAA 0x55 sync header")
        val = b[0]
        if prev == 0xAA and val == 0x55:
            break
        prev = val

    hdr = ser.read(2)
    if len(hdr) < 2:
        raise TimeoutError("Timeout reading RSP/LEN")
    rsp, length = hdr[0], hdr[1]
    pay = ser.read(length) if length else b""
    rx_crc_b = ser.read(1)
    if len(pay) < length or len(rx_crc_b) < 1:
        raise TimeoutError("Timeout reading payload/CRC")
    calc = crc8(bytes([rsp, length]) + pay)
    if rx_crc_b[0] != calc:
        raise ValueError(f"CRC mismatch: got 0x{rx_crc_b[0]:02X}, expected 0x{calc:02X}")
    return rsp, pay


def main() -> int:
    # Self-check golden CRC-8 vectors from Docs/SPEC.md
    assert crc8(b"123456789") == 0xF4, "CRC8 golden vector 1 failed"
    assert crc8(b"\x01\x00") == 0x15, "CRC8 CMD_PING vector failed"

    ap = argparse.ArgumentParser(description="ET4356 Tang Nano 9K Stage-1 PING & Status Smoke Test")
    ap.add_argument("--port", default="", help="Serial COM port (e.g. COM5)")
    ap.add_argument("--baud", type=int, default=921600, help="Baud rate (default: 921600)")
    args = ap.parse_args()

    port = args.port
    if not port:
        ports = [p.device for p in list_ports.comports()]
        if not ports:
            print("ERROR: No COM ports found. Plug in Tang Nano 9K USB-C cable.")
            return 1
        print("Detected COM ports:", ", ".join(ports))
        port = ports[-1]
        print(f"Auto-selected {port}")

    with serial.Serial(port, args.baud, timeout=1.0) as ser:
        rsp, pay = send_cmd(ser, 0x01)
        assert rsp == 0x81 and len(pay) == 8, f"Unexpected PING reply: rsp=0x{rsp:02X} len={len(pay)}"
        ident = pay[:4].decode("ascii", errors="replace")
        fw_maj, fw_min, base_clk, feat = struct.unpack("<BBBB", pay[4:8])
        print(f"PASS RSP_PING: ID='{ident}' FW=v{fw_maj}.{fw_min} BaseClk={base_clk} MHz Features=0x{feat:02X}")

        rsp, pay = send_cmd(ser, 0x05)
        assert rsp == 0x85 and len(pay) == 6
        state, flags, live_ch, trig_off = struct.unpack("<BBHH", pay)
        print(f"PASS RSP_STATUS: State={state} PLL_Lock={flags & 1} Live_CH[15:0]=0x{live_ch:04X} ({live_ch:016b})")

    return 0


if __name__ == "__main__":
    sys.exit(main())
