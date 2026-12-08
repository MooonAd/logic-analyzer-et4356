"""
ET4356 — Comprehensive Live 108.000 MS/s Hardware-in-the-Loop (HIL) Verification Suite
Requires:
  - Tang Nano 9K running 108 MHz bitstream (COM9)
  - ESP32 Multi-Profile v2.0 stimulus (COM11) wired to J5-5..20

Covers non-PCB / non-button live gaps:
  HIL 1: UART 921,600 bps (BAUD_DIV=59, -0.69%) 60-capture soak test (30 Raw 16K + 30 RLE 4K)
  HIL 2: Multi-divider sample rate accuracy check against ESP32 100.000 kHz reference (Profile 1 CH14)
  HIL 3: Advanced triggers & Pre-Trigger sweep at 108 MS/s (P=0, 8192, 14745; FALL; ANY; Pattern; RLE Pattern)
  HIL 4: Live CMD_ABORT, BUSY (0x02) guard, & cancel_event hardware CDC check
  HIL 5: Live External Clock State Mode (CH15) at 108 MHz
  HIL 6: Fresh 108 MS/s capture archive (captures/esp32_108m_*.la16.npz + .sr) + 6-CH Skew measurement
"""
from __future__ import annotations

import argparse
import os
import sys
import threading
import time
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from decoders import decode_i2c, decode_spi, decode_uart, export_sigrok_sr, save_session
from metrics import measure_channel, measure_skew_table
from protocol import EDGE_ANY, EDGE_FALL, EDGE_NONE, EDGE_RISE, LogicAnalyzerClient
from test_blind_live import switch_esp_profile

CAP_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "captures"))


def test_hil1_uart_soak(la: LogicAnalyzerClient) -> None:
    print("\n>>> HIL 1: UART 921,600 bps (BAUD_DIV=59) Soak Test (30x Raw 16K + 30x RLE 4K @ 108 MS/s)...")
    raw_times: list[float] = []
    rle_times: list[float] = []
    for i in range(60):
        is_rle = (i % 2 == 1)
        n_ent = 4096 if is_rle else 16384
        res = la.capture_once(
            sample_div=0,
            total_entries=n_ent,
            pre_trig_entries=256,
            rle_en=is_rle,
            force_trig=True,
            edge_mode=EDGE_NONE,
            wait_timeout_s=5.0,
        )
        assert res.base_clk_mhz == 108
        assert res.samples.size == n_ent
        assert res.trig_offset == 256
        if is_rle:
            rle_times.append(res.transfer_ms)
        else:
            raw_times.append(res.transfer_ms)

    print(
        f"  PASS [HIL 1]: 60/60 captures CRC-OK (0 errors)! "
        f"Raw16K tx min/avg/max = {min(raw_times):.1f}/{sum(raw_times)/len(raw_times):.1f}/{max(raw_times):.1f} ms; "
        f"RLE4K tx avg = {sum(rle_times)/len(rle_times):.1f} ms"
    )


def test_hil2_divider_accuracy(la: LogicAnalyzerClient, esp_port: str) -> None:
    print("\n>>> HIL 2: Multi-Divider Sample Rate Accuracy (ESP32 Profile 1 CH14 = 100.000 kHz)...")
    switch_esp_profile(esp_port, 1)
    cases = [
        (0, 4096, True, "108 MS/s (div=0)"),
        (1, 4096, True, "54 MS/s (div=1)"),
        (5, 4096, True, "18 MS/s (div=5)"),
        (107, 16384, False, "1 MS/s (div=107 Raw)"),
    ]
    for div, n_ent, rle_en, desc in cases:
        res = la.capture_once(
            sample_div=div,
            total_entries=n_ent,
            pre_trig_entries=64,
            rle_en=rle_en,
            force_trig=True,
            wait_timeout_s=5.0,
        )
        m = measure_channel(res.samples, ch=14, fs_hz=res.sample_rate_hz, tick_starts=res.tick_starts)
        assert m.freq_hz is not None, f"No frequency on CH14 for {desc}"
        err_pct = abs(m.freq_hz - 100_000.0) / 100_000.0 * 100.0
        assert err_pct < 0.5, f"CH14 freq out of tolerance for {desc}: {m.freq_hz:.2f} Hz ({err_pct:.3f}%)"
        print(f"  PASS [{desc}]: CH14 = {m.freq_hz/1e3:.3f} kHz (duty {m.duty_pct:.2f}%, err {err_pct:.3f}%)")


def test_hil3_triggers_sweep(la: LogicAnalyzerClient, esp_port: str) -> None:
    print("\n>>> HIL 3: Advanced Trigger & Pre-Trigger Sweep @ 108 MS/s (Profile 0)...")
    switch_esp_profile(esp_port, 0)

    # 3a. Pre-Trigger P = 0, 8192 (50%), 14745 (90%) with EDGE_RISE CH6
    for p_pre in (0, 8192, 14745):
        res = la.capture_once(
            sample_div=0,
            total_entries=16384,
            pre_trig_entries=p_pre,
            rle_en=False,
            force_trig=False,
            edge_mode=EDGE_RISE,
            trig_ch=6,
            wait_timeout_s=5.0,
        )
        assert res.trig_offset == p_pre, f"trig_offset={res.trig_offset} exp {p_pre}"
        assert ((int(res.samples[p_pre]) >> 6) & 1) == 1, f"Trigger sample[P={p_pre}] CH6 != 1"
        if p_pre > 0:
            assert ((int(res.samples[p_pre - 1]) >> 6) & 1) == 0, f"Pre-trig sample[P-1] CH6 != 0"
        print(f"  PASS [PRE_TRIG P={p_pre}]: CH6 rising exact at index {p_pre}")

    # 3b. EDGE_FALL on CH3 (SPI CS)
    res_fall = la.capture_once(
        sample_div=0, total_entries=4096, pre_trig_entries=128,
        rle_en=False, force_trig=False, edge_mode=EDGE_FALL, trig_ch=3, wait_timeout_s=5.0,
    )
    assert ((int(res_fall.samples[128]) >> 3) & 1) == 0 and ((int(res_fall.samples[127]) >> 3) & 1) == 1
    print("  PASS [EDGE_FALL CH3]: exact falling edge at trig_offset=128")

    # 3c. EDGE_ANY on CH12 (50 Hz counter bit -> transition within 10 ms)
    res_any = la.capture_once(
        sample_div=0, total_entries=1024, pre_trig_entries=64,
        rle_en=False, force_trig=False, edge_mode=EDGE_ANY, trig_ch=12, wait_timeout_s=5.0,
    )
    b_prev = (int(res_any.samples[63]) >> 12) & 1
    b_trig = (int(res_any.samples[64]) >> 12) & 1
    assert b_prev != b_trig, f"EDGE_ANY CH12 did not see transition at trig: {b_prev} -> {b_trig}"
    print(f"  PASS [EDGE_ANY CH12]: transition {b_prev}->{b_trig} exact at trig_offset=64")

    # 3d. Pattern Only (CH12..15 counter == 0xA -> mask=0xF000, val=0xA000)
    res_pat = la.capture_once(
        sample_div=0, total_entries=512, pre_trig_entries=32,
        rle_en=False, force_trig=False, edge_mode=EDGE_NONE,
        trig_mask=0xF000, trig_val=0xA000, wait_timeout_s=5.0,
    )
    assert (int(res_pat.samples[32]) & 0xF000) == 0xA000
    print("  PASS [PATTERN RAW 0xA000]: matched CH12..15 == 0xA")

    # 3e. RLE Pattern Trigger (mask=0xF000, val=0xC000)
    res_rpat = la.capture_once(
        sample_div=0, total_entries=256, pre_trig_entries=16,
        rle_en=True, force_trig=False, edge_mode=EDGE_NONE,
        trig_mask=0xF000, trig_val=0xC000, wait_timeout_s=5.0,
    )
    assert res_rpat.is_rle and (int(res_rpat.samples[16]) & 0xF000) == 0xC000
    print("  PASS [PATTERN RLE 0xC000]: Rule B split record[16] with nibble == 0xC")


def test_hil4_abort_busy_and_cancel(la: LogicAnalyzerClient) -> None:
    print("\n>>> HIL 4: Live BUSY (0x02), CMD_ABORT, & cancel_event Thread CDC Check...")
    la.abort()
    # Non-matching pattern across CH12..15 cannot stay fixed, so combine with CH15=0 + CH15=1 contradiction?
    # Better: pattern 0xF000==0xF000? Wait, counter visits all 16 values! Instead wait on impossible combination?
    # CH12=0 & CH12=1 can't be masked on one bit, wait: CH6..11 (unused between bursts is 0) vs force_trig=False, edge=RISE on mask mismatch:
    # Actually mask=0xFFFF, val=0xFFFF never matches while UART(CH0)/counter/SPI all differ, OR check immediately right after arm!
    # CH15 stays 0 for 80ms every 160ms, and CH12..15 = 0x5 + 0xA impossible simultaneously, or CH3(CS) idle=1 & CH0(UART) idle=1 while trig_val=0x0000 with mask=0x8008?
    # CH15 toggles at 6.25 Hz (80ms periods), SPI CS(CH3) is HIGH except during short bursts, CH14 toggles at 12.5 Hz -> mask=0x0008 (CS=0) & mask=0xC000 takes up to 160ms; safest is CH4(I2C SCL)=1 & CH5(SDA)=1 & CH6..11=1 (CH6..11 toggle together, never == 0b101010!).
    # Because ESP32 sets CH6..11 atomically in GPIO_OUT_W1TS_REG, CH6==CH7 ALWAYS! So mask=0x00C0, val=0x0040 NEVER matches!
    la.configure(
        sample_div=0, total_entries=1024, pre_trig_entries=64,
        rle_en=False, force_trig=False, edge_mode=EDGE_NONE,
        trig_mask=0x00C0, trig_val=0x0040,
    )
    la.arm()
    st = la.status()
    assert st.state == 2, f"Expected ARMED(2), got {st.state_name}"

    try:
        la.arm()
        raise AssertionError("Expected CMD_ARM while ARMED to raise BUSY")
    except RuntimeError as exc:
        assert "0x02" in str(exc), f"Expected BUSY 0x02 error, got: {exc}"

    try:
        la.configure(sample_div=0, total_entries=16, pre_trig_entries=0, force_trig=True)
        raise AssertionError("Expected CMD_CONFIG while ARMED to raise BUSY")
    except RuntimeError as exc:
        assert "0x02" in str(exc), f"Expected BUSY 0x02 on CONFIG, got: {exc}"

    la.abort()
    assert la.status().state == 0, "Expected IDLE(0) after abort"

    # Now test threaded capture_once + cancel_event aborting cleanly in < 1.0 s
    cancel_evt = threading.Event()
    result_box: list[Exception] = []

    def _worker() -> None:
        try:
            la.capture_once(
                sample_div=0, total_entries=1024, pre_trig_entries=64,
                rle_en=False, force_trig=False, edge_mode=EDGE_NONE,
                trig_mask=0x00C0, trig_val=0x0040,
                wait_timeout_s=10.0, cancel_event=cancel_evt,
            )
        except Exception as exc:  # noqa: BLE001
            result_box.append(exc)

    th = threading.Thread(target=_worker, daemon=True)
    t0 = time.perf_counter()
    th.start()
    time.sleep(0.12)
    cancel_evt.set()
    th.join(timeout=2.0)
    elapsed = time.perf_counter() - t0
    assert not th.is_alive(), "capture_once thread hung after cancel_event"
    assert len(result_box) == 1 and "aborted" in str(result_box[0]).lower(), f"Got: {result_box}"
    assert elapsed < 1.0, f"Abort took too long: {elapsed:.2f}s"

    # Follow-up capture succeeds cleanly
    res_ok = la.capture_once(sample_div=0, total_entries=256, pre_trig_entries=16, force_trig=True)
    assert res_ok.samples.size == 256
    print(f"  PASS [HIL 4]: BUSY(0x02) guarded CONFIG & ARM; cancel_event aborted in {elapsed*1000:.0f} ms + clean follow-up OK")


def test_hil5_extclk(la: LogicAnalyzerClient) -> None:
    print("\n>>> HIL 5: Live External Clock State Mode (CH15) @ 108 MHz...")
    res = la.capture_once(
        sample_div=0,
        total_entries=4,
        pre_trig_entries=0,
        rle_en=False,
        ext_clk_en=True,
        force_trig=True,
        edge_mode=EDGE_NONE,
        wait_timeout_s=5.0,
    )
    assert res.ext_clk is True and res.samples.size == 4
    assert all(((int(s) >> 15) & 1) == 1 for s in res.samples), f"ExtClk sample without CH15=1: {res.samples}"
    print(f"  PASS [HIL 5]: ExtClk N=4 samples={[f'0x{int(s):04X}' for s in res.samples]}, CRC16=0x{res.crc16:04X}")
    return res


def test_hil6_fresh_108m_captures(la: LogicAnalyzerClient, res_extclk) -> None:
    print("\n>>> HIL 6: Archiving Fresh 108 MS/s Capture Set (esp32_108m_*) & 6-CH Skew Report...")
    # 6a. UART (1 MS/s -> div=107)
    res_u = la.capture_once(
        sample_div=107, total_entries=16384, pre_trig_entries=1024,
        rle_en=False, force_trig=False, edge_mode=EDGE_FALL, trig_ch=0, wait_timeout_s=5.0,
    )
    dec_u = decode_uart(res_u.samples, ch=0, fs_hz=res_u.sample_rate_hz, baud=115200)
    txt_u = "".join(chr(int(d.label.split()[0], 16)) for d in dec_u if not d.is_error and "0x" in d.label)
    assert "ET4356-LA16" in txt_u, f"108M UART decode failed: {dec_u}"
    save_session(os.path.join(CAP_DIR, "esp32_108m_uart.la16.npz"), res_u)

    # 6b. SPI (54 MS/s -> div=1)
    res_s = la.capture_once(
        sample_div=1, total_entries=16384, pre_trig_entries=512,
        rle_en=False, force_trig=False, edge_mode=EDGE_FALL, trig_ch=3, wait_timeout_s=5.0,
    )
    dec_s = decode_spi(res_s.samples, ch_sclk=1, ch_mosi=2, ch_miso=None, ch_cs=3, cpol=0, cpha=0)
    spi_str = " ".join(d.label for d in dec_s[:4])
    assert "MO:A5 MO:5A MO:12 MO:34" in spi_str, f"108M SPI decode failed: {spi_str}"
    save_session(os.path.join(CAP_DIR, "esp32_108m_spi.la16.npz"), res_s)

    # 6c. I2C (6 MS/s -> div=17)
    res_i = la.capture_once(
        sample_div=17, total_entries=16384, pre_trig_entries=512,
        rle_en=False, force_trig=False, edge_mode=EDGE_FALL, trig_ch=5, wait_timeout_s=5.0,
    )
    dec_i = decode_i2c(res_i.samples, ch_scl=4, ch_sda=5)
    i2c_str = " | ".join(d.label for d in dec_i)
    assert "0x50:W ACK | 0xDE ACK | 0xAD ACK" in i2c_str, f"108M I2C decode failed: {i2c_str}"
    save_session(os.path.join(CAP_DIR, "esp32_108m_i2c.la16.npz"), res_i)

    # 6d. Full RLE 8192 @ 108 MS/s + .sr export + 6-CH skew
    res_rle = la.capture_once(
        sample_div=0, total_entries=8192, pre_trig_entries=256,
        rle_en=True, force_trig=False, edge_mode=EDGE_RISE, trig_ch=6, wait_timeout_s=5.0,
    )
    save_session(os.path.join(CAP_DIR, "esp32_108m_rle_full.la16.npz"), res_rle)
    export_sigrok_sr(
        os.path.join(CAP_DIR, "esp32_108m_rle_full.sr"),
        res_rle.samples, res_rle.sample_rate_hz, counts=res_rle.counts,
    )

    # 6e. Raw 16K skew @ 108 MS/s + ExtClk save
    res_skew = la.capture_once(
        sample_div=0, total_entries=16384, pre_trig_entries=256,
        rle_en=False, force_trig=False, edge_mode=EDGE_RISE, trig_ch=6, wait_timeout_s=5.0,
    )
    save_session(os.path.join(CAP_DIR, "esp32_108m_skew.la16.npz"), res_skew)
    save_session(os.path.join(CAP_DIR, "esp32_108m_extclk.la16.npz"), res_extclk)

    skew_rows = measure_skew_table(
        res_rle.samples, res_rle.sample_rate_hz, ref_ch=6,
        edge_type="rising", max_window_samples=8, tick_starts=res_rle.tick_starts,
    )
    span_ms = res_rle.total_ticks / res_rle.sample_rate_hz * 1e3
    print(f"  PASS [HIL 6]: RLE 8192 @ 108 MS/s span={span_ms:.2f} ms ({res_rle.total_ticks} ticks); Skew ref CH6 (Ts=9.259 ns):")
    for r in skew_rows[6:12]:
        assert r.matched_edges >= 20 and abs(r.mean_skew_ns) < 10.0, f"Unexpected skew row: {r}"
        print(
            f"    CH{r.ch}: matched={r.matched_edges}, mean={r.mean_skew_ns:+.2f} ns, "
            f"min={r.min_skew_ns:+.2f} ns, max={r.max_skew_ns:+.2f} ns"
        )


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--la-port", default="COM9")
    ap.add_argument("--esp-port", default="COM11")
    args = ap.parse_args()

    os.makedirs(CAP_DIR, exist_ok=True)
    try:
        switch_esp_profile(args.esp_port, 0)
        with LogicAnalyzerClient(args.la_port, baud=921600) as la:
            print(f"Connected {args.la_port}: {la.info}")
            assert la.info is not None and la.info.base_clk_mhz == 108, f"Expected 108 MHz, got {la.info}"
            test_hil1_uart_soak(la)
            test_hil2_divider_accuracy(la, args.esp_port)
            test_hil3_triggers_sweep(la, args.esp_port)
            test_hil4_abort_busy_and_cancel(la)
            res_ext = test_hil5_extclk(la)
            test_hil6_fresh_108m_captures(la, res_ext)
    finally:
        try:
            switch_esp_profile(args.esp_port, 0)
        except Exception:
            pass

    print("\n========================================================")
    print("ALL 108 MS/s LIVE HIL STRESS & FEATURE TESTS PASSED (6/6)!")
    print("========================================================")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
