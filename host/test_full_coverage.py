"""
Full-coverage offline regression suite for Host decoders, exporters, metrics, and GUI flows.
Closes test gaps:
  1. export_sigrok_sr (Raw, RLE, max_expand_samples truncation, probe names, 108 MHz) & export_csv (Timing + ExtClk)
  2. decode_spi across Mode 1/2/3, full-duplex MOSI+MISO, LSB-first, and ch_cs=None (Raw & RLE)
  3. decode_i2c Read (:R), NACK (is_error=True), and Repeated-START (Sr)
  4. decode_manchester G.E. Thomas convention + auto-bitrate
  5. metrics.measure_all_channels edge cases (LOW/HIGH/single-edge/RLE) & measure_skew_table with deskew_ns
  6. GUI end-to-end: load blind_p1_rle -> AutoIdentifyWorker -> Apply row -> Cursors A/B & _zoom_to_cursors -> config JSON reload
"""
from __future__ import annotations

import csv
import json
import os
import sys
import tempfile
import zipfile
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from decoders import (
    decode_i2c,
    decode_manchester,
    decode_spi,
    export_csv,
    export_sigrok_sr,
    load_session,
)
from metrics import measure_all_channels, measure_skew_table
from protocol import CaptureResult


def _to_rle(raw: np.ndarray, fs_hz: float, ext_clk: bool = False) -> CaptureResult:
    if raw.size == 0:
        raise ValueError("empty")
    chg = np.flatnonzero(raw[1:] != raw[:-1]) + 1
    starts = np.concatenate(([0], chg))
    ends = np.concatenate((chg, [raw.size]))
    vals = raw[starts].astype(np.uint16)
    cnts = (ends - starts).astype(np.uint16)
    tick_starts = np.concatenate(([0], np.cumsum(cnts[:-1], dtype=np.uint64)))
    return CaptureResult(
        samples=vals,
        sample_rate_hz=fs_hz,
        base_clk_mhz=108,
        sample_div=0,
        trig_offset=0,
        crc16=0,
        transfer_ms=0.0,
        is_rle=True,
        ext_clk=ext_clk,
        counts=cnts,
        tick_starts=tick_starts,
    )


def test_export_sigrok_and_csv() -> None:
    raw = np.array([0x0001, 0x0001, 0x8002, 0x8002, 0x8002, 0x0003], dtype=np.uint16)
    names = [f"SIG{i}" for i in range(16)]
    rle_res = _to_rle(raw, 108e6)

    with tempfile.TemporaryDirectory() as td:
        # 1a. Sigrok Raw @ 108 MHz
        sr_raw = os.path.join(td, "raw.sr")
        n_w, trunc = export_sigrok_sr(sr_raw, raw, 108e6, channel_names=names)
        assert n_w == raw.size and not trunc
        with zipfile.ZipFile(sr_raw, "r") as zf:
            assert zf.read("version").decode() == "2"
            meta = zf.read("metadata").decode("utf-8")
            assert "samplerate=108 MHz" in meta
            assert "total probes=16" in meta
            assert "probe1=SIG0" in meta and "probe16=SIG15" in meta
            got = np.frombuffer(zf.read("logic-1-1"), dtype="<u2")
            assert np.array_equal(got, raw)

        # 1b. Sigrok RLE expanded + truncated check
        sr_rle = os.path.join(td, "rle_full.sr")
        n_r, trunc_r = export_sigrok_sr(sr_rle, rle_res.samples, 108e6, counts=rle_res.counts)
        assert n_r == raw.size and not trunc_r
        with zipfile.ZipFile(sr_rle, "r") as zf:
            got_r = np.frombuffer(zf.read("logic-1-1"), dtype="<u2")
            assert np.array_equal(got_r, raw)

        sr_trunc = os.path.join(td, "rle_trunc.sr")
        n_t, trunc_t = export_sigrok_sr(
            sr_trunc, rle_res.samples, 108e6, counts=rle_res.counts, max_expand_samples=4
        )
        assert n_t == 4 and trunc_t is True
        with zipfile.ZipFile(sr_trunc, "r") as zf:
            got_t = np.frombuffer(zf.read("logic-1-1"), dtype="<u2")
            assert np.array_equal(got_t, raw[:4])

        # 1c. CSV Timing Mode (transition-only rows + trigger offset)
        csv_t = os.path.join(td, "timing.csv")
        rows_t = export_csv(
            csv_t, rle_res.samples, 108e6, channel_names=names,
            tick_starts=rle_res.tick_starts, trig_tick=2, ext_clk=False,
        )
        assert rows_t == 3
        with open(csv_t, "r", encoding="utf-8") as f:
            data_t = list(csv.reader(f))
        assert data_t[0][0] == "Time[s]" and data_t[0][1] == "SIG0" and data_t[0][16] == "SIG15"
        assert abs(float(data_t[1][0]) - (-2 / 108e6)) < 1e-11
        assert abs(float(data_t[2][0]) - 0.0) < 1e-11
        assert data_t[2][1] == "0" and data_t[2][2] == "1" and data_t[2][16] == "1"

        # 1d. CSV ExtClk State Mode
        csv_e = os.path.join(td, "extclk.csv")
        rows_e = export_csv(csv_e, raw, 1.0, channel_names=names, trig_tick=1, ext_clk=True)
        assert rows_e == 3
        with open(csv_e, "r", encoding="utf-8") as f:
            data_e = list(csv.reader(f))
        assert data_e[0][0] == "Cycle"
        assert [int(r[0]) for r in data_e[1:]] == [-1, 1, 4]

    print("PASS [TEST 1]: export_sigrok_sr (Raw/RLE/trunc) & export_csv (Timing/ExtClk)")


def _gen_spi_word(
    mosi_byte: int,
    miso_byte: int,
    cpol: int,
    cpha: int,
    msb_first: bool = True,
    cs_active_low: bool = True,
    with_cs: bool = True,
) -> np.ndarray:
    idle_clk = cpol
    active_cs = 0 if cs_active_low else 1
    idle_cs = 1 if cs_active_low else 0
    sclk, mosi, miso, cs = [idle_clk] * 3, [0] * 3, [0] * 3, [idle_cs] * 3
    indices = range(7, -1, -1) if msb_first else range(8)
    for b in indices:
        bmo = (mosi_byte >> b) & 1
        bmi = (miso_byte >> b) & 1
        first_edge_clk = 1 - idle_clk
        second_edge_clk = idle_clk
        if cpha == 0:
            # Data valid before first clock edge (leading edge samples)
            sclk.extend([idle_clk, first_edge_clk, first_edge_clk, second_edge_clk])
        else:
            # Leading edge shifts data, trailing edge samples
            sclk.extend([first_edge_clk, first_edge_clk, second_edge_clk, second_edge_clk])
        mosi.extend([bmo] * 4)
        miso.extend([bmi] * 4)
        cs.extend([active_cs] * 4)
    sclk.extend([idle_clk] * 3)
    mosi.extend([0] * 3)
    miso.extend([0] * 3)
    cs.extend([idle_cs] * 3)
    if with_cs:
        arr = [sclk[i] | (mosi[i] << 1) | (miso[i] << 2) | (cs[i] << 3) for i in range(len(sclk))]
    else:
        arr = [sclk[i] | (mosi[i] << 1) | (miso[i] << 2) for i in range(len(sclk))]
    return np.array(arr, dtype=np.uint16)


def test_spi_all_modes_and_nocs() -> None:
    for cpol, cpha in [(0, 0), (0, 1), (1, 0), (1, 1)]:
        raw = _gen_spi_word(0xA5, 0x3C, cpol=cpol, cpha=cpha, msb_first=True, with_cs=True)
        rle = _to_rle(raw, 108e6)
        dec_raw = decode_spi(raw, ch_sclk=0, ch_mosi=1, ch_miso=2, ch_cs=3, cpol=cpol, cpha=cpha)
        dec_rle = decode_spi(
            rle.samples, ch_sclk=0, ch_mosi=1, ch_miso=2, ch_cs=3,
            cpol=cpol, cpha=cpha, tick_starts=rle.tick_starts,
        )
        assert len(dec_raw) == 1 and dec_raw[0].label == "MO:A5 MI:3C", f"Mode {(cpol, cpha)} raw: {dec_raw}"
        assert len(dec_rle) == 1 and dec_rle[0].label == "MO:A5 MI:3C", f"Mode {(cpol, cpha)} rle: {dec_rle}"

    # LSB-first + ch_cs=None
    raw_lsb = _gen_spi_word(0x96, 0x53, cpol=1, cpha=1, msb_first=False, with_cs=False)
    dec_lsb = decode_spi(raw_lsb, ch_sclk=0, ch_mosi=1, ch_miso=2, ch_cs=None, cpol=1, cpha=1, msb_first=False)
    assert len(dec_lsb) == 1 and dec_lsb[0].label == "MO:96 MI:53", f"LSB no-CS failed: {dec_lsb}"
    print("PASS [TEST 2]: SPI Modes 0/1/2/3, full-duplex, LSB-first, and ch_cs=None (Raw & RLE)")


def test_i2c_read_nack_repeated_start() -> None:
    # S -> 0x50:W (0xA0) ACK -> 0x0F ACK -> Sr -> 0x50:R (0xA1) ACK -> 0xAB NACK -> P
    scl = [1, 1, 1, 0]
    sda = [1, 1, 0, 0]  # START

    def emit_byte(val: int, nack: bool) -> None:
        for b in range(7, -1, -1):
            bit = (val >> b) & 1
            scl.extend([0, 1, 0])
            sda.extend([bit, bit, bit])
        ack_bit = 1 if nack else 0
        scl.extend([0, 1, 0])
        sda.extend([ack_bit, ack_bit, ack_bit])

    emit_byte(0xA0, nack=False)
    emit_byte(0x0F, nack=False)
    # Prepare Repeated START: SDA goes HIGH while SCL LOW, then SCL HIGH, then SDA drops H->L while SCL HIGH
    scl.extend([0, 1, 1, 0])
    sda.extend([1, 1, 0, 0])
    emit_byte(0xA1, nack=False)
    emit_byte(0xAB, nack=True)
    # STOP: SDA LOW while SCL LOW, then SCL HIGH, then SDA L->H while SCL HIGH
    scl.extend([0, 1, 1])
    sda.extend([0, 0, 1])

    raw = np.array([scl[i] | (sda[i] << 1) for i in range(len(scl))], dtype=np.uint16)
    items = decode_i2c(raw, ch_scl=0, ch_sda=1)
    labels = [d.label for d in items]
    exp = ["S", "0x50:W ACK", "0x0F ACK", "Sr", "0x50:R ACK", "0xAB NACK", "P"]
    assert labels == exp, f"I2C Read/Sr/NACK mismatch: {labels} vs {exp}"
    err_flags = [d.is_error for d in items]
    assert err_flags == [False, False, False, False, False, True, False], f"is_error mismatch: {err_flags}"

    # Verify RLE parity too
    rle = _to_rle(raw, 108e6)
    items_rle = decode_i2c(rle.samples, ch_scl=0, ch_sda=1, tick_starts=rle.tick_starts)
    assert [d.label for d in items_rle] == exp
    print("PASS [TEST 3]: I2C Read (:R), Repeated-START (Sr), and NACK error flagging")


def test_manchester_thomas() -> None:
    # G.E. Thomas: 0 = L->H, 1 = H->L; start with idle low then sync prefix [0] + 0xA5 + 0x3C
    seq = [0] + [(0xA5 >> i) & 1 for i in range(7, -1, -1)] + [(0x3C >> i) & 1 for i in range(7, -1, -1)]
    bits = [0] * 10
    for b in seq:
        bits.extend(([1] * 10 + [0] * 10) if b == 1 else ([0] * 10 + [1] * 10))
    bits.extend([0] * 20)
    raw = np.array(bits, dtype=np.uint16)
    dec_th, rate = decode_manchester(raw, ch=0, fs_hz=10e6, bitrate_hz=0.0, convention="thomas")
    assert 480e3 <= rate <= 520e3, f"Bad Thomas bitrate {rate}"
    hex_vals = [d.label.split()[0] for d in dec_th]
    assert "0xA5" in hex_vals and "0x3C" in hex_vals, f"Thomas decode failed: {dec_th}"
    print(f"PASS [TEST 4]: Manchester G.E. Thomas auto-bitrate ({rate / 1e3:.1f} kbps) -> {hex_vals}")


def test_metrics_edge_cases_and_deskew() -> None:
    # CH0: 108 MHz / 108 = 1 MHz square wave (period 108 ticks -> 54 high, 54 low)
    # CH1: shifted +2 ticks (+18.5185 ns @ 108 MS/s)
    # CH2: constant LOW; CH3: constant HIGH; CH4: single rising edge only
    n_ticks = 108 * 6
    t = np.arange(n_ticks, dtype=np.int64)
    ch0 = ((t % 108) < 54).astype(np.uint16)
    ch1 = (((t - 2) % 108) < 54).astype(np.uint16)
    ch3 = np.full(n_ticks, 1 << 3, dtype=np.uint16)
    ch4 = ((t >= 100).astype(np.uint16) << 4)
    raw = ch0 | (ch1 << 1) | ch3 | ch4
    rle = _to_rle(raw, 108e6)

    ms = measure_all_channels(rle.samples, 108e6, tick_starts=rle.tick_starts)
    assert abs(ms[0].freq_hz - 1e6) < 1.0 and abs(ms[0].duty_pct - 50.0) < 0.01
    assert ms[2].level_str == "LOW (0)" and ms[2].freq_hz is None
    assert ms[3].level_str == "HIGH (1)" and ms[3].freq_hz is None
    assert ms[4].level_str == "ACTIVE" and ms[4].edge_count == 1 and ms[4].freq_hz is None

    skew_no_cal = measure_skew_table(rle.samples, 108e6, ref_ch=0, tick_starts=rle.tick_starts)
    expected_ns = 2.0 * (1e9 / 108e6)
    assert skew_no_cal[1].matched_edges >= 4 and abs(skew_no_cal[1].mean_skew_ns - expected_ns) < 1e-6

    deskew = [0.0] * 16
    deskew[1] = -expected_ns  # Adding negative deskew cancels +2 tick physical delay -> 0 ns
    skew_cal = measure_skew_table(rle.samples, 108e6, ref_ch=0, tick_starts=rle.tick_starts, deskew_ns=deskew)
    assert abs(skew_cal[1].mean_skew_ns) < 1e-6
    print("PASS [TEST 5]: metrics edge cases (LOW/HIGH/1-edge/RLE 108M) & skew deskew compensation")


def test_gui_end_to_end() -> None:
    from PySide6.QtCore import QEventLoop, Qt
    from PySide6.QtWidgets import QApplication
    import app

    qapp = QApplication.instance() or QApplication([])
    w = app.LogicAnalyzerWindow()
    w.setAttribute(Qt.WA_DontShowOnScreen, True)
    try:
        cap_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "captures", "blind_p1_rle.la16.npz")
        res, meta = load_session(os.path.abspath(cap_path))
        w._on_capture_ok(res)

        loop = QEventLoop()
        w._run_auto_identify()
        assert w.ai_worker is not None
        w.ai_worker.finished_ok.connect(lambda _g, _r: loop.quit())
        loop.exec()
        qapp.processEvents()

        assert len(w.last_auto_id) >= 5 and w.tbl_auto_id.rowCount() >= 5
        # Apply first row (I2C/SPI/etc.) and confirm decoded overlay items rendered
        w._apply_auto_id_row(0)
        qapp.processEvents()
        assert w.tbl_dec.rowCount() > 0

        # Cursors A/B + Zoom between cursors + hover readout
        w.cursor_a.setValue(10.0)
        w.cursor_b.setValue(110.0)
        w._update_cursors()
        assert "100.000 us" in w.lbl_cursor.text()
        w._zoom_to_cursors()
        (x0, x1), _ = w.plot.viewRange()
        assert x0 < 10.0 and x1 > 110.0

        # Channel config JSON round-trip
        with tempfile.TemporaryDirectory() as td:
            cfg_path = os.path.join(td, "test_la_cfg.json")
            cfg_data = {
                "names": ["UART_RX"] + [f"CH{i}" for i in range(1, 16)],
                "visible": [True] * 16,
                "deskew_ns": [12.5] + [0.0] * 15,
            }
            with open(cfg_path, "w", encoding="utf-8") as f:
                json.dump(cfg_data, f)
            w._load_config_silent(cfg_path)
            assert w.ch_names[0] == "UART_RX" and abs(w.ch_deskew_ns[0] - 12.5) < 1e-6
    finally:
        w.close()
    print("PASS [TEST 6]: GUI end-to-end (AutoIdentifyWorker -> Apply -> Cursors/Zoom -> Config JSON)")


if __name__ == "__main__":
    test_export_sigrok_and_csv()
    test_spi_all_modes_and_nocs()
    test_i2c_read_nack_repeated_start()
    test_manchester_thomas()
    test_metrics_edge_cases_and_deskew()
    test_gui_end_to_end()
    print("\nALL HOST & GUI FULL-COVERAGE TESTS PASSED (6/6)!")
