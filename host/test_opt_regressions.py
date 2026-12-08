"""
TDD regression tests for host protocol/decoder optimizations:
  1. crc16_ccitt_false parity (golden vectors + empty + random 32 KiB)
  2. decode_uart RLE & Raw edge cases (false-start glitch, back-to-back, PE/FE, inverted, real captures)
  3. LogicAnalyzerClient.capture_once(..., cancel_event=...) clean abort without race
"""
from __future__ import annotations

import os
import sys
import threading
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from decoders import decode_uart, load_session
from protocol import CaptureStatus, LogicAnalyzerClient, crc16_ccitt_false


def _ref_crc16(data: bytes) -> int:
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if (c & 0x8000) else (c << 1) & 0xFFFF
    return c


def _to_rle(samples: np.ndarray) -> tuple[np.ndarray, np.ndarray, int]:
    if samples.size == 0:
        return samples, np.array([], dtype=np.uint64), 0
    chg = np.flatnonzero(samples[1:] != samples[:-1]) + 1
    starts = np.concatenate(([0], chg))
    ends = np.concatenate((chg, [samples.size]))
    counts = (ends - starts).astype(np.uint64)
    tick_starts = np.zeros(starts.size, dtype=np.uint64)
    if starts.size > 1:
        tick_starts[1:] = np.cumsum(counts[:-1], dtype=np.uint64)
    return samples[starts].copy(), tick_starts, int(samples.size)


def _uart_frame_bits(val: int, spb: int = 10, parity: str = "N", invert: bool = False) -> list[int]:
    bits = [0] * spb  # start
    ones = 0
    for b in range(8):
        bit = (val >> b) & 1
        ones += bit
        bits.extend([bit] * spb)
    if parity == "E":
        bits.extend([ones % 2] * spb)
    elif parity == "O":
        bits.extend([(ones + 1) % 2] * spb)
    bits.extend([1] * spb)  # stop
    if invert:
        bits = [1 - x for x in bits]
    return bits


def test_crc16_parity():
    assert crc16_ccitt_false(b"") == 0xFFFF
    assert crc16_ccitt_false(b"123456789") == 0x29B1
    rng = np.random.default_rng(42)
    payload = rng.integers(0, 256, size=32768, dtype=np.uint8).tobytes()
    assert crc16_ccitt_false(payload) == _ref_crc16(payload)
    print("PASS: crc16_ccitt_false parity (empty, golden, 32 KiB random)")


def test_decode_uart_edge_cases_raw_and_rle():
    spb = 10
    fs = 115200.0 * spb

    # Case 1: False-start 1-tick glitch at idle, followed 3 ticks later by a REAL start bit
    # (earlier than failed frame's mid_start/end! Must NOT skip the real frame.)
    seq = [1] * 20 + [0, 1, 1, 1] + _uart_frame_bits(0x41, spb=spb) + [1] * 15
    raw = np.array(seq, dtype=np.uint16)
    rle_s, rle_ts, n_tot = _to_rle(raw)
    for is_rle, s, ts, nt in [(False, raw, None, raw.size), (True, rle_s, rle_ts, n_tot)]:
        items = decode_uart(s, 0, fs, baud=115200, tick_starts=ts, total_ticks=nt)
        assert len(items) == 1, f"rle={is_rle}: expected 1 frame, got {items}"
        assert items[0].label == "0x41 'A'" and not items[0].is_error, items[0]

    # Case 2: Back-to-back frames + parity error + framing error + inverted polarity
    bad_par = [0] * spb + [1] * spb + [0] * (7 * spb) + [0] * spb + [1] * spb  # 0x01 with 8E1 wrong parity(0)
    bad_stop = [0] * spb + [1] * spb + [0] * (7 * spb) + [1] * spb + [0] * spb  # 0x01 with 8E1 right parity(1) & stop=0 (FE)
    seq2 = [1] * 15 + _uart_frame_bits(0x55, spb=spb, parity="E") + bad_par + [1] * 12 + bad_stop + [1] * 20
    raw2 = np.array(seq2, dtype=np.uint16)
    rle_s2, rle_ts2, n_tot2 = _to_rle(raw2)
    items_raw = decode_uart(raw2, 0, fs, baud=115200, parity="E")
    items_rle = decode_uart(rle_s2, 0, fs, baud=115200, parity="E", tick_starts=rle_ts2, total_ticks=n_tot2)
    assert [(i.start_idx, i.end_idx, i.label, i.is_error) for i in items_raw] == [
        (i.start_idx, i.end_idx, i.label, i.is_error) for i in items_rle
    ]
    assert len(items_rle) == 3
    assert items_rle[0].label == "0x55 'U'" and not items_rle[0].is_error
    assert "[PE]" in items_rle[1].label and items_rle[1].is_error
    assert "[FE]" in items_rle[2].label and items_rle[2].is_error

    # Case 3: Inverted polarity Raw vs RLE
    raw_inv = 1 - raw
    rle_si, rle_tsi, nt_i = _to_rle(raw_inv)
    items_inv = decode_uart(rle_si, 0, fs, baud=115200, idle_high=False, tick_starts=rle_tsi, total_ticks=nt_i)
    assert len(items_inv) == 1 and items_inv[0].label == "0x41 'A'" and not items_inv[0].is_error
    print("PASS: decode_uart Raw/RLE edge cases (false-start glitch, PE/FE, inverted)")


def _ref_decode_uart(samples: np.ndarray, ch: int, fs_hz: float, baud: int, parity: str, idle_high: bool, tick_starts, total_ticks: int):
    from decoders import _bit_at_tick
    from metrics import extract_channel
    bits = extract_channel(samples, ch)
    if not idle_high:
        bits = 1 - bits
    spb = fs_hz / float(baud)
    has_par = parity in ("E", "O")
    diff = np.diff(bits.astype(np.int8))
    fall_idx = np.flatnonzero(diff == -1) + 1
    fall_ticks = tick_starts[fall_idx].astype(np.int64) if tick_starts is not None else fall_idx.astype(np.int64)
    out = []
    min_next = 0
    for ft in fall_ticks:
        sp = int(ft)
        if sp < min_next:
            continue
        ms = int(round(sp + 0.5 * spb))
        if ms >= total_ticks:
            break
        if _bit_at_tick(bits, tick_starts, ms) != 0:
            continue
        val = 0
        ok = True
        for b in range(8):
            pos = int(round(sp + (1.5 + b) * spb))
            if pos >= total_ticks:
                ok = False
                break
            if _bit_at_tick(bits, tick_starts, pos):
                val |= 1 << b
        if not ok:
            break
        pe = False
        if has_par:
            pp = int(round(sp + 9.5 * spb))
            if pp >= total_ticks:
                break
            pb = _bit_at_tick(bits, tick_starts, pp)
            ones = val.bit_count() + pb
            pe = (ones % 2 != 0) if parity == "E" else (ones % 2 == 0)
        stop_idx = 8 + (1 if has_par else 0)
        stop_pos = int(round(sp + (1.5 + stop_idx) * spb))
        if stop_pos >= total_ticks:
            break
        fe = _bit_at_tick(bits, tick_starts, stop_pos) != 1
        end_pos = min(total_ticks - 1, int(round(sp + (2.0 + stop_idx) * spb)))
        out.append((sp, end_pos, val, pe or fe))
        min_next = stop_pos
    return out


def test_decode_uart_real_captures_parity():
    cap_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "captures"))
    checks = [
        ("blind_p1_rle.la16.npz", 7, 57600, "E", b"BLIND-57600"),
        ("blind_p2_rle.la16.npz", 0, 115200, "N", b"\xF0\xF0\xF0"),
        ("esp32_rle_full.la16.npz", 0, 115200, "N", b"ET4356-LA16"),
        ("esp32_uart.la16.npz", 0, 115200, "N", b"ET4356-LA16"),
    ]
    for fname, ch, baud, par, expected_bytes in checks:
        cap, _ = load_session(os.path.join(cap_dir, fname))
        items = decode_uart(
            cap.samples, ch, cap.sample_rate_hz, baud=baud, parity=par,
            tick_starts=cap.tick_starts, total_ticks=cap.total_ticks,
        )
        ref = _ref_decode_uart(cap.samples, ch, cap.sample_rate_hz, baud, par, True, cap.tick_starts, cap.total_ticks)
        got = [(i.start_idx, i.end_idx, int(i.label.split()[0], 16), i.is_error) for i in items]
        assert got == ref, f"{fname}: parity mismatch vs reference!"
        raw_bytes = bytes(x[2] for x in got)
        assert expected_bytes in raw_bytes, f"{fname}: missing {expected_bytes!r} in {raw_bytes!r}"
    print("PASS: decode_uart exact reference parity on 4 real captures")


def test_capture_once_cancel_event():
    class StubClient(LogicAnalyzerClient):
        def __init__(self):
            super().__init__("COM_STUB")
            self.calls = []
            self.status_count = 0

        def abort(self):
            self.calls.append("abort")

        def configure(self, **kwargs):
            self.calls.append("configure")

        def arm(self):
            self.calls.append("arm")

        def status(self):
            self.status_count += 1
            if self.status_count >= 2:
                ev.set()
            return CaptureStatus(state=2, pll_locked=True, rle_en=False, triggered=False, captured_entries=0, trig_offset=0)

        def read_data(self):
            raise AssertionError("read_data must not be called after cancel")

    ev = threading.Event()
    cli = StubClient()
    try:
        cli.capture_once(wait_timeout_s=2.0, cancel_event=ev)
    except RuntimeError as exc:
        assert "abort" in str(exc).lower(), exc
        assert cli.calls == ["abort", "configure", "arm", "abort"], cli.calls
    else:
        raise AssertionError("Expected RuntimeError when cancel_event is set")
    print("PASS: capture_once cancel_event aborts cleanly")


if __name__ == "__main__":
    test_crc16_parity()
    test_decode_uart_edge_cases_raw_and_rle()
    test_decode_uart_real_captures_parity()
    test_capture_once_cancel_event()
    print("\nALL OPTIMIZATION REGRESSION TESTS PASSED!")
