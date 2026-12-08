"""
ET4356 — Live Hardware Blind Auto-Identify Test Harness (ESP32 COM11 -> Tang Nano 9K COM9)

Tests the REAL physical hardware chain across 3 runtime-switchable ESP32 stimulus profiles:
  - Profile 0 (Default Demo): UART 115200 8N1, SPI Mode 0 2MHz, I2C 0x50, 6-CH skew, 4-bit counter
  - Profile 1 (Blind Permuted): PWM 20kHz 25% (CH0), I2C 0x3C (CH1/2), PWM 50kHz 75% (CH4),
                                Manchester 100kbps (CH6), UART 57600 8E1 (CH7),
                                SPI Mode 2 1MHz (CH9..11), Clock 100kHz 50% (CH14)
  - Profile 2 (Blind Ambiguity/Edge): UART 115200 repeated 0xF0 x6 (CH0, both full RLE & truncated Raw),
                                      SPI Active-HIGH CS + const 0x00 (CH1..3),
                                      Short 1-byte I2C 0x20:W (CH4..5),
                                      SPI Active-LOW CS + const 0xFF (CH6..8),
                                      PWM 10kHz 30% (CH10), Clock 25kHz 50% (CH11)

Usage:
  python host/test_blind_live.py --la-port COM9 --esp-port COM11
"""
from __future__ import annotations

import argparse
import os
import sys
import time
import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from auto_identify import IdentifiedSignal, auto_identify_capture
from decoders import save_session
from protocol import (
    EDGE_FALL,
    EDGE_NONE,
    EDGE_RISE,
    CaptureResult,
    LogicAnalyzerClient,
)

CAP_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "captures"))


def switch_esp_profile(esp_port: str, profile: int) -> None:
    """Send '0'/'1'/'2' over ESP32 UART0 without resetting the chip."""
    ser = serial.Serial()
    ser.port = esp_port
    ser.baudrate = 115200
    ser.timeout = 0.2
    ser.dtr = False
    ser.rts = False
    ser.open()
    try:
        ser.dtr = False
        ser.rts = False
        time.sleep(0.05)
        ser.reset_input_buffer()
        ser.write(str(profile).encode("ascii"))
        ser.flush()
        deadline = time.time() + 2.0
        buf = ""
        target = f"PROFILE={profile}"
        while time.time() < deadline:
            chunk = ser.read(256).decode("ascii", errors="replace")
            if chunk:
                buf += chunk
                if target in buf:
                    break
        if target not in buf:
            # Query once more in case first byte hit mid-boot
            ser.write(b"?")
            ser.flush()
            time.sleep(0.2)
            buf += ser.read(512).decode("ascii", errors="replace")
        if target not in buf:
            raise RuntimeError(
                f"ESP32 on {esp_port} did not confirm '{target}'. Got: {buf!r}\n"
                "Make sure ESP32 is flashed with Multi-Profile v2.0 firmware."
            )
        time.sleep(0.15)  # Let new peripherals settle (2-3 cycles)
    finally:
        ser.close()


def print_findings(title: str, findings: list[IdentifiedSignal], res: CaptureResult) -> None:
    dur_ms = (res.total_ticks / res.sample_rate_hz) * 1e3
    mode = f"RLE {res.samples.size} recs" if res.is_rle else f"RAW {res.samples.size} smp"
    print(f"\n=== {title} ({mode}, {res.sample_rate_hz/1e6:.2f} MS/s, {dur_ms:.2f} ms) ===")
    for f in findings:
        warn = f"  [!] {f.warning}" if f.warning else ""
        print(f"  [{f.confidence:10s}] {f.protocol:18s} | {f.params_str} | {f.evidence}{warn}")


def _find(findings: list[IdentifiedSignal], proto: str, chs: set[int]) -> list[IdentifiedSignal]:
    return [f for f in findings if f.protocol == proto and set(f.channels) == chs]


def test_profile1_blind_permuted(la: LogicAnalyzerClient, esp_port: str) -> None:
    print("\n>>> Switching ESP32 to PROFILE 1 (Blind Permuted Multi-Protocol)...")
    switch_esp_profile(esp_port, 1)

    # Capture 1A: RLE at 90 MS/s (4096 records covers multiple 10ms frames cleanly at 11.1ns resolution)
    # Wait: CH0 (20kHz), CH4 (50kHz), CH14 (100kHz) are continuously toggling -> 100kHz = 200k edges/s
    # In 10ms, 100kHz generates ~2000 transitions, 50kHz ~1000, 20kHz ~400 -> ~3400 transitions per 10ms!
    # So 8192 RLE records at 90 MS/s covers ~24 ms = 2 full protocol bursts + hundreds of PWM cycles!
    res_rle = la.capture_once(
        sample_div=0,           # 90 MS/s
        total_entries=8192,
        pre_trig_entries=512,
        rle_en=True,
        force_trig=False,
        edge_mode=EDGE_FALL,
        trig_ch=11,             # Trigger on SPI CS (CH11) falling so burst starts right at trig_offset
        wait_timeout_s=5.0,
    )
    os.makedirs(CAP_DIR, exist_ok=True)
    save_session(os.path.join(CAP_DIR, "blind_p1_rle.la16.npz"), res_rle)

    findings = auto_identify_capture(res_rle)
    print_findings("LIVE PROFILE 1 — RLE 90 MS/s", findings, res_rle)

    # Assertions on REAL hardware capture
    # 1. CH0: PWM 20 kHz, 25% duty
    pwm0 = _find(findings, "PWM", {0})
    assert pwm0, f"Profile 1 missed CH0 PWM 20kHz 25%! Got: {findings}"
    assert "25." in pwm0[0].params_str or "24." in pwm0[0].params_str or "26." in pwm0[0].params_str, (
        f"Profile 1 CH0 PWM wrong duty: {pwm0[0].params_str}"
    )

    # 2. CH1 (SCL) + CH2 (SDA): I2C 0x3C:W 0x42 0x99
    i2c12 = _find(findings, "I2C", {1, 2})
    assert i2c12, f"Profile 1 missed I2C on CH1/CH2! Got: {findings}"
    assert i2c12[0].channel_roles == {"SCL": 1, "SDA": 2}, f"Wrong I2C roles: {i2c12[0].channel_roles}"
    assert "0x3C:W" in i2c12[0].evidence and "0x42" in i2c12[0].evidence and "0x99" in i2c12[0].evidence, (
        f"Wrong I2C decoded bytes: {i2c12[0].evidence}"
    )

    # 3. CH4: PWM 50 kHz, 75% duty
    pwm4 = _find(findings, "PWM", {4})
    assert pwm4, f"Profile 1 missed CH4 PWM 50kHz 75%! Got: {findings}"
    assert "75." in pwm4[0].params_str or "74." in pwm4[0].params_str or "76." in pwm4[0].params_str, (
        f"Profile 1 CH4 PWM wrong duty: {pwm4[0].params_str}"
    )

    # 4. CH7: UART 57600 8E1 "BLIND-57600"
    uart7 = _find(findings, "UART", {7})
    assert uart7, f"Profile 1 missed UART 57600 8E1 on CH7! Got: {findings}"
    assert uart7[0].apply_params.get("baud") == 57600, f"Wrong baud: {uart7[0].apply_params}"
    assert uart7[0].apply_params.get("parity") == "E", f"Wrong parity: {uart7[0].apply_params}"
    assert "BLIND-57600" in uart7[0].evidence, f"Wrong UART payload: {uart7[0].evidence}"

    # 5. CH9..11: SPI Mode 2 (SCLK=9, MOSI=10, CS=11) -> C3 3C 99 66
    spi9 = [f for f in findings if f.protocol == "SPI" and {9, 10, 11}.issubset(set(f.channels))]
    assert spi9, f"Profile 1 missed SPI Mode 2 on CH9..11! Got: {findings}"
    assert spi9[0].channel_roles.get("SCLK") == 9 and spi9[0].channel_roles.get("CS") == 11, (
        f"Wrong SPI roles: {spi9[0].channel_roles}"
    )
    assert spi9[0].apply_params.get("spi_mode") == 2, f"Expected SPI Mode 2, got {spi9[0].apply_params}"
    assert "C3" in spi9[0].evidence and "3C" in spi9[0].evidence and "99" in spi9[0].evidence and "66" in spi9[0].evidence, (
        f"Wrong SPI payload: {spi9[0].evidence}"
    )

    # 6. CH14: Clock / PWM 50% at 100 kHz
    clk14 = _find(findings, "Clock / PWM 50%", {14})
    assert clk14, f"Profile 1 missed CH14 100kHz 50% clock! Got: {findings}"

    # 7. CH6: Check Manchester 100 kbps
    ch6_f = [f for f in findings if 6 in f.channels]
    print(f"  -> CH6 (Manchester 100kbps burst) identified as: {[(f.protocol, f.confidence, f.params_str, f.evidence) for f in ch6_f]}")
    assert ch6_f and ch6_f[0].protocol == "Manchester", (
        f"Profile 1 CH6 Manchester not recognized: {ch6_f}"
    )

    print("  [PASS] LIVE PROFILE 1 (Blind Permuted Multi-Protocol) PASSED ALL ASSERTIONS!")


def test_profile2_blind_edge_cases(la: LogicAnalyzerClient, esp_port: str) -> None:
    print("\n>>> Switching ESP32 to PROFILE 2 (Blind Ambiguity & Edge-Case Stress)...")
    switch_esp_profile(esp_port, 2)

    # Capture 2A: RLE at 90 MS/s triggered on CH3 rising (SPI-A Active-HIGH CS)
    # CH10 (10kHz) + CH11 (25kHz) generate ~700 transitions per 10ms -> 8192 recs covers ~100ms (10 bursts!)
    res_rle = la.capture_once(
        sample_div=0,
        total_entries=8192,
        pre_trig_entries=256,
        rle_en=True,
        force_trig=False,
        edge_mode=EDGE_RISE,
        trig_ch=3,
        wait_timeout_s=5.0,
    )
    save_session(os.path.join(CAP_DIR, "blind_p2_rle.la16.npz"), res_rle)

    findings = auto_identify_capture(res_rle)
    print_findings("LIVE PROFILE 2A — RLE 90 MS/s (Full Idle)", findings, res_rle)

    # 1. CH0: UART 115200 8N1 repeated 0xF0 x 6 (with full idle, must be UART 115200!)
    uart0 = _find(findings, "UART", {0})
    assert uart0, f"Profile 2A missed UART 0xF0 on CH0! Got: {findings}"
    assert uart0[0].apply_params.get("baud") == 115200, f"Wrong baud on 0xF0: {uart0[0].apply_params}"
    assert "0xF0 0xF0 0xF0" in uart0[0].evidence, f"Wrong 0xF0 payload: {uart0[0].evidence}"

    # 2. CH1..3: SPI Active-HIGH CS + constant 0x00 MOSI (NO false UART on CH1!)
    spi_a = [f for f in findings if f.protocol == "SPI" and f.channel_roles.get("SCLK") == 1 and f.channel_roles.get("CS") == 3]
    assert spi_a, f"Profile 2A missed SPI Active-HIGH CS on CH1/CH3! Got: {findings}"
    assert spi_a[0].apply_params.get("cs_active_high") is True, f"Expected cs_active_high=True: {spi_a[0].apply_params}"
    assert not _find(findings, "UART", {1}), "Profile 2A falsely labeled SPI SCLK CH1 as UART!"

    # 3. CH4..5: Short 1-byte I2C (0x20:W ACK)
    i2c45 = _find(findings, "I2C", {4, 5})
    assert i2c45, f"Profile 2A missed short 1-byte I2C on CH4/CH5! Got: {findings}"
    assert "0x20:W" in i2c45[0].evidence, f"Wrong 1-byte I2C addr: {i2c45[0].evidence}"
    assert not [f for f in findings if f.channels == [4] and f.confidence == "HIGH"], (
        f"Profile 2A falsely gave CH4 HIGH clock label: {findings}"
    )

    # 4. CH6..8: SPI Active-LOW CS + constant 0xFF MOSI -> must NOT claim HIGH confidence!
    spi_b = [f for f in findings if f.protocol == "SPI" and f.channel_roles.get("SCLK") == 6 and f.channel_roles.get("CS") == 8]
    assert spi_b, f"Profile 2A missed SPI constant-0xFF on CH6/CH8! Got: {findings}"
    assert spi_b[0].confidence != "HIGH", f"Profile 2A claimed false HIGH on constant-0xFF SPI: {spi_b[0]}"

    # 5. CH10: PWM 10 kHz, 30% duty; CH11: Clock / PWM 50% 25 kHz
    pwm10 = _find(findings, "PWM", {10})
    assert pwm10 and ("30." in pwm10[0].params_str or "29." in pwm10[0].params_str or "31." in pwm10[0].params_str), (
        f"Profile 2A CH10 PWM 30% failed: {pwm10}"
    )
    clk11 = _find(findings, "Clock / PWM 50%", {11})
    assert clk11, f"Profile 2A CH11 25kHz 50% clock failed: {clk11}"

    # Capture 2B: Tight Raw window covering ONLY the 6-byte 0xF0 burst + short idle (~1.5 ms at 1 MS/s -> 1500 samples!)
    # At 90 MHz / 90 = 1.0 MS/s -> div=89. 6 bytes at 115200 bps = 521 us = 521 samples!
    # Wait: let's capture 1024 samples at 1.5 MS/s (div=59 -> 1.5 MS/s, 6 bytes = 781 samples, pre=64 -> ~180 samples idle tail!)
    div_1p5m = max(0, int(round(la.info.base_clk_mhz / 1.5)) - 1)
    res_raw_f0 = la.capture_once(
        sample_div=div_1p5m,    # ~1.5 MS/s
        total_entries=1024,     # ~682 us total -> tight around 521 us 0xF0 burst!
        pre_trig_entries=64,    # 42 us idle before start bit
        rle_en=False,
        force_trig=False,
        edge_mode=EDGE_FALL,
        trig_ch=0,
        wait_timeout_s=5.0,
    )
    save_session(os.path.join(CAP_DIR, "blind_p2_raw_f0_tight.la16.npz"), res_raw_f0)
    f_raw = auto_identify_capture(res_raw_f0)
    print_findings("LIVE PROFILE 2B — Tight RAW 1.5 MS/s on Repeated 0xF0 UART", f_raw, res_raw_f0)

    ch0_f = [f for f in f_raw if f.channels == [0]]
    assert not any(f.protocol in ("PWM", "Clock / PWM 50%") and f.confidence == "HIGH" for f in ch0_f), (
        f"Profile 2B FALSE PWM HIGH on tight 0xF0 capture! Got: {ch0_f}"
    )
    u0_raw = [f for f in ch0_f if f.protocol == "UART"]
    assert u0_raw and u0_raw[0].apply_params.get("baud") == 115200, (
        f"Profile 2B failed to propose UART 115200 on tight 0xF0 capture! Got: {ch0_f}"
    )

    print("  [PASS] LIVE PROFILE 2 (Blind Ambiguity & Edge-Case Stress) PASSED ALL ASSERTIONS!")


def test_profile0_regression(la: LogicAnalyzerClient, esp_port: str) -> None:
    print("\n>>> Restoring & verifying ESP32 PROFILE 0 (Default Demo)...")
    switch_esp_profile(esp_port, 0)
    res_rle = la.capture_once(
        sample_div=0,
        total_entries=4096,
        pre_trig_entries=256,
        rle_en=True,
        force_trig=True,
        wait_timeout_s=5.0,
    )
    findings = auto_identify_capture(res_rle)
    print_findings("LIVE PROFILE 0 — Default Demo Verification (RLE 90 MS/s)", findings, res_rle)
    assert _find(findings, "UART", {0}), "Profile 0 missed UART on CH0!"
    assert any(f.protocol == "SPI" and {1, 2, 3}.issubset(set(f.channels)) for f in findings), "Profile 0 missed SPI!"
    assert _find(findings, "I2C", {4, 5}), "Profile 0 missed I2C!"
    print("  [PASS] LIVE PROFILE 0 PASSED!")


def main() -> int:
    ap = argparse.ArgumentParser(description="Live Blind Auto-Identify Hardware Test")
    ap.add_argument("--la-port", default="COM9", help="Tang Nano 9K COM port")
    ap.add_argument("--esp-port", default="COM11", help="ESP32 Stimulus COM port")
    args = ap.parse_args()

    la = LogicAnalyzerClient(args.la_port)
    la.open()
    try:
        info = la.ping()
        print(f"Connected to Tang Nano 9K ({args.la_port}): {info}")
        test_profile1_blind_permuted(la, args.esp_port)
        test_profile2_blind_edge_cases(la, args.esp_port)
        test_profile0_regression(la, args.esp_port)
        print("\n========================================================")
        print("ALL LIVE BLIND HARDWARE TESTS PASSED (PROFILES 0, 1, 2)!")
        print("========================================================")
        return 0
    finally:
        try:
            switch_esp_profile(args.esp_port, 0)
        except Exception:
            pass
        la.close()


if __name__ == "__main__":
    raise SystemExit(main())
