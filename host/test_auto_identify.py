r"""
Blind Adversarial & Real-Hardware Regression Suite for Auto Identify Engine (host/auto_identify.py)
Mandatory assertions covering EVERY edge case from peer review:
  1. Permuted multi-protocol simultaneous capture (I2C 0x3C, SPI Mode 2, UART 57600, PWM 26%, Sq 50%)
  2. Short 1-transaction I2C (START -> 0x20:W ACK -> STOP) whose SCL looks periodic
  3. UART repeated 0xF0 @ 115200 in BOTH 2000-sample AND short-idle 1500-sample Raw & RLE windows
  4. SPI with constant 0x00 MOSI, constant 0xFF MOSI (no false HIGH), and Active-HIGH CS
  5. Truncated slow signal in 182 us window -> INCOMPLETE with RLE advice
  6. Real Tang Nano 9K + ESP32 replay captures with STRICT assertions (no presets)
  7. GUI background AutoIdentifyWorker + stale table clearing on new capture/load
"""
from __future__ import annotations

import numpy as np
from auto_identify import auto_identify_capture
from decoders import detect_uart_baud, load_session
from protocol import CaptureResult


def _to_rle_capture(raw: np.ndarray, fs_hz: float) -> CaptureResult:
    """Compress a raw uint16 sample array into a valid RLE CaptureResult."""
    chg = np.flatnonzero(raw[1:] != raw[:-1]) + 1 if raw.size > 1 else np.array([], dtype=np.int64)
    starts = np.concatenate([np.array([0], dtype=np.int64), chg])
    ends = np.concatenate([chg, np.array([raw.size], dtype=np.int64)])
    vals = raw[starts].astype(np.uint16)
    cnts = (ends - starts).astype(np.uint16)
    return CaptureResult(
        samples=vals,
        sample_rate_hz=fs_hz,
        base_clk_mhz=90,
        sample_div=0,
        trig_offset=0,
        crc16=0,
        transfer_ms=0.0,
        is_rle=True,
        counts=cnts,
        tick_starts=starts.astype(np.uint64),
    )


def _gen_uart_wave(msg: bytes, fs_hz: float, baud: int, total_n: int, start_at: int = 100, gap_bits: int = 0) -> np.ndarray:
    arr = np.ones(total_n, dtype=np.uint8)
    spb = fs_hz / float(baud)
    t = float(start_at)
    for b in msg:
        bits = [0] + [(b >> i) & 1 for i in range(8)] + [1]
        for bit in bits:
            i0 = int(round(t))
            i1 = int(round(t + spb))
            if i0 < total_n:
                arr[i0:min(i1, total_n)] = bit
            t += spb
        t += gap_bits * spb
    return arr


def test_blind_permuted_multi_protocol():
    fs = 1_000_000.0
    n = 4000
    samples = np.zeros(n, dtype=np.uint16)

    u = _gen_uart_wave(b"HELLO-ET4356", fs, 57600, n, start_at=100, gap_bits=1)
    samples |= (u.astype(np.uint16) << 14)

    scl = np.ones(n, dtype=np.uint8)
    sda = np.ones(n, dtype=np.uint8)
    idx = 150
    for _rep in range(2):
        sda[idx:idx + 10] = 0; idx += 10
        scl[idx:idx + 10] = 0; sda[idx:idx + 10] = 0; idx += 10
        for byte in ((0x3C << 1) | 0, 0xAA, 0x55):
            for b in range(7, -1, -1):
                bit = (byte >> b) & 1
                scl[idx:idx + 6] = 0; sda[idx:idx + 6] = bit; idx += 6
                scl[idx:idx + 6] = 1; sda[idx:idx + 6] = bit; idx += 6
                scl[idx:idx + 4] = 0; sda[idx:idx + 4] = bit; idx += 4
            scl[idx:idx + 6] = 0; sda[idx:idx + 6] = 0; idx += 6
            scl[idx:idx + 6] = 1; sda[idx:idx + 6] = 0; idx += 6
            scl[idx:idx + 4] = 0; sda[idx:idx + 4] = 0; idx += 4
        scl[idx:idx + 6] = 0; sda[idx:idx + 6] = 0; idx += 6
        scl[idx:idx + 6] = 1; sda[idx:idx + 6] = 0; idx += 6
        scl[idx:idx + 10] = 1; sda[idx:idx + 10] = 1; idx += 10
        idx += 120
    samples |= (scl.astype(np.uint16) << 7) | (sda.astype(np.uint16) << 11)

    sclk = np.ones(n, dtype=np.uint8)
    cs = np.ones(n, dtype=np.uint8)
    mosi = np.zeros(n, dtype=np.uint8)
    idx = 200
    for _rep in range(2):
        cs[idx:idx + 320] = 0
        idx += 10
        for byte in (0xDE, 0xAD, 0xBE, 0xEF):
            for b in range(7, -1, -1):
                bit = (byte >> b) & 1
                sclk[idx:idx + 4] = 1; mosi[idx:idx + 4] = bit; idx += 4
                sclk[idx:idx + 5] = 0; mosi[idx:idx + 5] = bit; idx += 5
        idx += 220
    samples |= (sclk.astype(np.uint16) << 9) | (cs.astype(np.uint16) << 2) | (mosi.astype(np.uint16) << 13)

    t_idx = np.arange(n)
    samples |= (((t_idx % 50) < 13).astype(np.uint16) << 4)
    samples |= (((t_idx % 20) < 10).astype(np.uint16) << 1)

    res = CaptureResult(samples=samples, sample_rate_hz=fs, base_clk_mhz=90, sample_div=89, trig_offset=0, crc16=0, transfer_ms=0)
    findings = auto_identify_capture(res)
    by_proto = {f.protocol: f for f in findings}
    assert "I2C" in by_proto and by_proto["I2C"].channel_roles == {"SCL": 7, "SDA": 11} and "0x3C:W ACK" in by_proto["I2C"].evidence
    assert "SPI" in by_proto and by_proto["SPI"].channel_roles["SCLK"] == 9 and by_proto["SPI"].channel_roles["CS"] == 2
    assert "DE" in by_proto["SPI"].evidence and "EF" in by_proto["SPI"].evidence
    assert "UART" in by_proto and by_proto["UART"].channels == [14] and by_proto["UART"].apply_params["baud"] == 57600
    assert "HELLO-ET4356" in by_proto["UART"].evidence
    assert "PWM" in by_proto and by_proto["PWM"].channels == [4]
    assert "Clock / PWM 50%" in by_proto and by_proto["Clock / PWM 50%"].channels == [1]
    print("PASS [TEST 1]: Permuted 5-protocol simultaneous capture")


def test_short_single_i2c_transaction():
    """Bug #1 regression: single short I2C byte (START -> 0x20:W ACK -> STOP) whose SCL looks periodic!"""
    fs = 1_000_000.0
    n = 260
    scl = np.ones(n, dtype=np.uint8)
    sda = np.ones(n, dtype=np.uint8)
    idx = 20
    # START
    sda[idx:idx + 10] = 0; idx += 10
    scl[idx:idx + 10] = 0; sda[idx:idx + 10] = 0; idx += 10
    # Byte 0x20:W = 0x40 = 0100_0000 + ACK(0)
    for b in range(7, -1, -1):
        bit = (0x40 >> b) & 1
        scl[idx:idx + 10] = 0; sda[idx:idx + 10] = bit; idx += 10
        scl[idx:idx + 10] = 1; sda[idx:idx + 10] = bit; idx += 10
    scl[idx:idx + 10] = 0; sda[idx:idx + 10] = 0; idx += 10
    scl[idx:idx + 10] = 1; sda[idx:idx + 10] = 0; idx += 10
    # STOP
    scl[idx:idx + 10] = 0; sda[idx:idx + 10] = 0; idx += 10
    scl[idx:idx + 10] = 1; sda[idx:idx + 10] = 0; idx += 10
    scl[idx:] = 1; sda[idx:] = 1

    samples = (scl.astype(np.uint16) << 3) | (sda.astype(np.uint16) << 8)
    res = CaptureResult(samples=samples, sample_rate_hz=fs, base_clk_mhz=90, sample_div=89, trig_offset=0, crc16=0, transfer_ms=0)
    findings = auto_identify_capture(res)
    assert any(f.protocol == "I2C" and f.channel_roles == {"SCL": 3, "SDA": 8} and "0x20:W ACK" in f.evidence for f in findings), (
        f"Short I2C misclassified: {findings}"
    )
    assert not any(f.protocol.startswith("Clock") for f in findings), f"Short I2C SCL mislabeled as Clock: {findings}"
    print("PASS [TEST 2]: Short 1-byte I2C (START -> 0x20:W ACK -> STOP) identified accurately")


def test_uart_repeated_0xF0_long_and_short_windows():
    """Bug #2 regression: repeated 0xF0 @ 115200 in 2000-sample AND short-idle 1500-sample Raw & RLE."""
    fs = 2_000_000.0
    for win_n in (2000, 1500):
        u = _gen_uart_wave(b"\xF0\xF0\xF0\xF0\xF0\xF0", fs, 115200, win_n, start_at=80, gap_bits=3)
        raw = u.astype(np.uint16) << 5
        for mode_lbl, res in (
            ("RAW", CaptureResult(samples=raw, sample_rate_hz=fs, base_clk_mhz=90, sample_div=44, trig_offset=0, crc16=0, transfer_ms=0)),
            ("RLE", _to_rle_capture(raw, fs)),
        ):
            est = detect_uart_baud(res.samples, ch=5, fs_hz=fs, tick_starts=res.tick_starts, total_ticks=res.total_ticks)
            assert est == 115200, f"0xF0 Auto-Baud ({mode_lbl} n={win_n}) got {est}"
            findings = auto_identify_capture(res)
            has_uart_115200 = any(
                f.protocol == "UART" and f.apply_params.get("baud") == 115200 and "0xF0" in f.evidence
                for f in findings
            )
            false_high_pwm = any(f.protocol == "PWM" and f.confidence == "HIGH" for f in findings)
            assert has_uart_115200 and not false_high_pwm, f"0xF0 ({mode_lbl} n={win_n}) failed: {findings}"
    print("PASS [TEST 3]: Repeated 0xF0 UART (2000 & 1500 samples, Raw & RLE) shows UART 115200 & never false HIGH PWM")


def test_spi_constant_data_and_active_high_cs():
    """Bug #3 regression: SPI with MOSI=0x00, MOSI=0xFF (no false HIGH), and Active-HIGH CS."""
    fs = 10_000_000.0
    n = 2000

    # 4a) MOSI held constant 0x00 (only SCLK + active-LOW CS toggle)
    sclk = np.zeros(n, dtype=np.uint8)
    cs = np.ones(n, dtype=np.uint8)
    idx = 200
    cs[idx:idx + 340] = 0
    idx += 10
    for _ in range(16):  # 2 bytes of 0x00
        sclk[idx:idx + 10] = 0; idx += 10
        sclk[idx:idx + 10] = 1; idx += 10
    samples_00 = (sclk.astype(np.uint16) << 1) | (cs.astype(np.uint16) << 3)
    res_00 = CaptureResult(samples=samples_00, sample_rate_hz=fs, base_clk_mhz=90, sample_div=8, trig_offset=0, crc16=0, transfer_ms=0)
    f_00 = auto_identify_capture(res_00)
    assert any(f.protocol == "SPI" and f.channel_roles["SCLK"] == 1 and f.channel_roles["CS"] == 3 and f.confidence != "HIGH" for f in f_00), (
        f"SPI constant 0x00 missed: {f_00}"
    )

    # 4b) MOSI held constant 0xFF inside CS (toggles once outside CS or stays 1 -> MUST NOT claim HIGH wrong mode!)
    mosi_ff = np.zeros(n, dtype=np.uint8)
    mosi_ff[200:540] = 1  # High during entire CS active -> all 0xFF
    samples_ff = samples_00 | (mosi_ff.astype(np.uint16) << 2)
    res_ff = CaptureResult(samples=samples_ff, sample_rate_hz=fs, base_clk_mhz=90, sample_div=8, trig_offset=0, crc16=0, transfer_ms=0)
    f_ff = auto_identify_capture(res_ff)
    spi_ff = [f for f in f_ff if f.protocol == "SPI"]
    assert len(spi_ff) == 1 and spi_ff[0].confidence != "HIGH" and "A:FF" in spi_ff[0].evidence, (
        f"SPI constant 0xFF falsely claimed HIGH or missed: {f_ff}"
    )

    # 4c) SPI with Active-HIGH CS (CS=1 during burst, CS=0 idle), sending 0xA5, 0x3C
    cs_hi = np.zeros(n, dtype=np.uint8)
    sclk_hi = np.zeros(n, dtype=np.uint8)
    mosi_hi = np.zeros(n, dtype=np.uint8)
    idx = 200
    cs_hi[idx:idx + 340] = 1
    idx += 10
    for byte in (0xA5, 0x3C):
        for b in range(7, -1, -1):
            bit = (byte >> b) & 1
            sclk_hi[idx:idx + 10] = 0; mosi_hi[idx:idx + 10] = bit; idx += 10
            sclk_hi[idx:idx + 10] = 1; mosi_hi[idx:idx + 10] = bit; idx += 10
    samples_hi = (sclk_hi.astype(np.uint16) << 6) | (cs_hi.astype(np.uint16) << 4) | (mosi_hi.astype(np.uint16) << 7)
    res_hi = CaptureResult(samples=samples_hi, sample_rate_hz=fs, base_clk_mhz=90, sample_div=8, trig_offset=0, crc16=0, transfer_ms=0)
    f_hi = auto_identify_capture(res_hi)
    spi_hi = [f for f in f_hi if f.protocol == "SPI"]
    assert len(spi_hi) == 1 and spi_hi[0].channel_roles == {"SCLK": 6, "CS": 4, "DATA A": 7}, f"Active-HIGH CS SPI missed: {f_hi}"
    assert "Active-HIGH" in spi_hi[0].params_str and "A:A5 A:3C" in spi_hi[0].evidence, f"Active-HIGH CS SPI decode bad: {spi_hi}"
    assert not any(f.protocol == "UART" for f in f_hi), f"Active-HIGH CS SCLK mislabeled as UART: {f_hi}"
    print("PASS [TEST 4]: SPI constant 0x00, constant 0xFF (no false HIGH), and Active-HIGH CS all handled accurately")


def test_truncation_warning():
    n = 16384
    samples = np.ones(n, dtype=np.uint16) << 3
    samples[5000:14375] = 0
    res = CaptureResult(samples=samples, sample_rate_hz=90e6, base_clk_mhz=90, sample_div=0, trig_offset=0, crc16=0, transfer_ms=0)
    findings = auto_identify_capture(res)
    assert len(findings) == 1 and findings[0].confidence == "INCOMPLETE" and "RLE" in findings[0].warning
    print("PASS [TEST 5]: Truncated slow signal flagged INCOMPLETE with RLE advice")


def test_real_esp32_captures_strict():
    """Strict assertions on real Tang Nano 9K + ESP32 saved captures (ZERO presets)."""
    # 1) esp32_uart.la16.npz (RAW 1 MS/s)
    res_u, _ = load_session(r"d:\Documents\et4356\captures\esp32_uart.la16.npz")
    fu = auto_identify_capture(res_u)
    assert any(f.protocol == "UART" and f.channels == [0] and f.apply_params.get("baud") == 115200 and "ET4356-LA16" in f.evidence for f in fu), fu
    assert any(f.protocol == "I2C" and f.channel_roles == {"SCL": 4, "SDA": 5} and "0x50:W ACK" in f.evidence for f in fu), fu

    # 2) esp32_spi.la16.npz (RAW 45 MS/s)
    res_s, _ = load_session(r"d:\Documents\et4356\captures\esp32_spi.la16.npz")
    fs_f = auto_identify_capture(res_s)
    assert any(f.protocol == "SPI" and f.channel_roles == {"SCLK": 1, "CS": 3, "DATA A": 2} and "A:A5 A:5A A:12 A:34" in f.evidence for f in fs_f), fs_f
    assert any(f.protocol == "I2C" and f.channel_roles == {"SCL": 4, "SDA": 5} for f in fs_f), fs_f

    # 3) esp32_i2c.la16.npz (RAW 5 MS/s)
    res_i, _ = load_session(r"d:\Documents\et4356\captures\esp32_i2c.la16.npz")
    fi = auto_identify_capture(res_i)
    assert any(f.protocol == "I2C" and f.channel_roles == {"SCL": 4, "SDA": 5} and "0x50:W ACK | 0xDE ACK | 0xAD ACK" in f.evidence for f in fi), fi
    assert any(f.protocol == "SPI" and f.channel_roles == {"SCLK": 1, "CS": 3, "DATA A": 2} for f in fi), fi
    assert any(f.protocol == "UART" and f.channels == [0] and f.apply_params.get("baud") == 115200 for f in fi), fi

    # 4) esp32_rle_full.la16.npz (RLE 90 MS/s)
    res_r, _ = load_session(r"d:\Documents\et4356\captures\esp32_rle_full.la16.npz")
    fr = auto_identify_capture(res_r)
    assert any(f.protocol == "I2C" and f.channel_roles == {"SCL": 4, "SDA": 5} for f in fr), fr
    assert any(f.protocol == "SPI" and f.channel_roles == {"SCLK": 1, "CS": 3, "DATA A": 2} for f in fr), fr
    assert any(f.protocol == "UART" and f.channels == [0] and f.apply_params.get("baud") == 115200 and "ET4356-LA16" in f.evidence for f in fr), fr
    for ch_skew in range(6, 12):
        assert any(f.protocol == "Pulse Burst" and f.channels == [ch_skew] for f in fr), f"CH{ch_skew} mislabeled in RLE: {fr}"
    for ch_cnt in (12, 13, 14):
        assert any(f.protocol == "Clock / PWM 50%" and f.channels == [ch_cnt] for f in fr), f"CH{ch_cnt} mislabeled in RLE: {fr}"
    assert any(f.confidence == "INCOMPLETE" and f.channels == [15] for f in fr), fr
    print("PASS [TEST 6]: All 4 real Tang Nano 9K + ESP32 captures passed strict protocol & anti-mislabel assertions")


def test_gui_background_worker_and_stale_clearing():
    """Bug #4 regression: Auto Identify runs on background QThread and clears completely on new capture."""
    from PySide6.QtCore import QEventLoop
    from PySide6.QtWidgets import QApplication
    import app

    qapp = QApplication.instance() or QApplication([])
    w = app.LogicAnalyzerWindow()
    res_r, _ = load_session(r"d:\Documents\et4356\captures\esp32_rle_full.la16.npz")
    w._on_capture_ok(res_r)

    loop = QEventLoop()
    w._run_auto_identify()
    assert w.ai_worker is not None and w.ai_worker.isRunning()
    w.ai_worker.finished.connect(loop.quit)
    loop.exec()
    qapp.processEvents()
    assert w.tbl_auto_id.rowCount() >= 10 and len(w.last_auto_id) >= 10

    # Load all-zero capture -> MUST immediately wipe stale Auto Identify & Decoder tables!
    zeros = CaptureResult(
        samples=np.zeros(1024, dtype=np.uint16),
        sample_rate_hz=90e6, base_clk_mhz=90, sample_div=0, trig_offset=0, crc16=0, transfer_ms=0.0,
    )
    w._on_capture_ok(zeros)
    assert w.tbl_auto_id.rowCount() == 0 and len(w.last_auto_id) == 0, "Stale Auto Identify rows were NOT cleared!"
    assert w.tbl_dec.rowCount() == 0, "Stale Decoder rows were NOT cleared!"
    w.close()
    print("PASS [TEST 7]: GUI background AutoIdentifyWorker + stale-table clearing verified")


def test_unassigned_spi_apply():
    from PySide6.QtWidgets import QApplication
    from app import LogicAnalyzerWindow
    from pathlib import Path

    qapp = QApplication.instance() or QApplication([])
    w = LogicAnalyzerWindow()
    res, _ = load_session(str(Path(__file__).resolve().parents[1] / "captures/blind_p2_rle.la16.npz"))
    w._on_capture_ok(res)
    w.last_auto_id = auto_identify_capture(res)
    checked = set()
    for row, finding in enumerate(w.last_auto_id):
        if finding.protocol != "SPI":
            continue
        sclk = finding.channel_roles["SCLK"]
        data_ch, byte = {1: (2, "00"), 6: (7, "FF")}[sclk]
        checked.add(sclk)
        w.cb_dec_b.setCurrentIndex(0)
        w._apply_auto_id_row(row)
        assert w.cb_dec_b.currentData() is None and w.cb_dec_c.currentData() is None
        assert w.tbl_dec.rowCount() == 0 and not w.decoded_spans and not w.overlay_items
        w.cb_dec_b.setCurrentIndex(data_ch)
        w._run_decoder()
        assert w.tbl_dec.rowCount() > 0 and w.tbl_dec.item(0, 3).text() == "A:" + byte
    assert checked == {1, 6}
    w.close()
    print("PASS [TEST 8]: Unknown SPI data stays unassigned until channel selection")


def test_duplex_and_irregular():
    from decoders import decode_spi
    from measure_skew16 import measure
    raw = np.full(3200, 1 << 3, np.uint16)
    for start in (100, 1400):
        raw[start:start + 720] = 0
        for i in range(32):
            tick = start + 20 + 20 * i
            shift = 7 - i % 8
            mo = (bytes.fromhex("DE AD BE EF")[i // 8] >> shift) & 1
            mi = (bytes.fromhex("35 27 46 D2")[i // 8] >> shift) & 1
            raw[tick:tick + 20] |= mo << 12 | mi << 2
            raw[tick + 10:tick + 20] |= 1 << 9

    def captures(samples):
        return (CaptureResult(samples, 10e6, 90, 8, 0, 0, 0), _to_rle_capture(samples, 10e6))

    for res in captures(raw):
        spi, = auto_identify_capture(res)
        assert spi.channel_roles == {"SCLK": 9, "CS": 3, "DATA A": 2, "DATA B": 12}
        assert "A:35 B:DE A:27 B:AD" in spi.evidence and spi.apply_params["spi_mode"] == 0
        words = decode_spi(res.samples, 9, 2, 12, 3, tick_starts=res.tick_starts, data_a_is_miso=True)
        assert words[0].label == "MI:35 MO:DE"
    for seed in range(1, 6):
        widths = np.random.default_rng(seed).integers(3, 70, size=80)
        pulses = np.repeat(np.arange(80, dtype=np.uint16) % 2, widths)
        for res in (CaptureResult(pulses, 1e6, 90, 89, 0, 0, 0), _to_rle_capture(pulses, 1e6)):
            finding, = auto_identify_capture(res)
            assert finding.protocol == "Xung chưa xác định", finding
    ticks = np.arange(1200)
    common = np.zeros(1200, dtype=np.uint16)
    for ch in range(16):
        common |= (((ticks - ch % 3) % 40 < 12).astype(np.uint16) << ch)
    for res in captures(common):
        assert all(np.all(offsets == (ch % 3) * 100) for ch, offsets in enumerate(measure(res, 4)))
    for res in captures(common & 0x7fff):
        try:
            measure(res, 4)
        except ValueError as exc:
            assert "CH15" in str(exc)
        else:
            raise AssertionError("Absent CH15 was accepted for skew measurement")
    print("PASS [TEST 9]: Duplex SPI roles, irregular pulses and skew pairing (Raw/RLE)")


if __name__ == "__main__":
    test_blind_permuted_multi_protocol()
    test_short_single_i2c_transaction()
    test_uart_repeated_0xF0_long_and_short_windows()
    test_spi_constant_data_and_active_high_cs()
    test_truncation_warning()
    test_real_esp32_captures_strict()
    test_gui_background_worker_and_stale_clearing()
    test_unassigned_spi_apply()
    test_duplex_and_irregular()
    print("\nALL 9 REGRESSION GROUPS PASSED!")
