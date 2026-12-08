"""
Pulse Metrics & 16-Channel Inter-Channel Skew Analyzer (Raw + Native RLE Support)
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional
import numpy as np


@dataclass
class ChannelMetrics:
    ch: int
    edge_count: int
    rise_count: int
    fall_count: int
    freq_hz: Optional[float]
    period_ns: Optional[float]
    t_high_ns: Optional[float]
    t_low_ns: Optional[float]
    duty_pct: Optional[float]
    level_str: str


@dataclass
class SkewRow:
    ch: int
    ref_ch: int
    matched_edges: int
    mean_skew_ns: Optional[float]
    min_skew_ns: Optional[float]
    max_skew_ns: Optional[float]
    std_skew_ns: Optional[float]


def extract_channel(samples: np.ndarray, ch: int) -> np.ndarray:
    return ((samples >> ch) & 1).astype(np.uint8)


def _edge_ticks(samples: np.ndarray, ch: int, tick_starts: Optional[np.ndarray] = None) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    bits = extract_channel(samples, ch)
    if bits.size < 2:
        return bits, np.array([], dtype=np.int64), np.array([], dtype=np.int64)
    diff = np.diff(bits.astype(np.int8))
    r_idx = np.flatnonzero(diff == 1) + 1
    f_idx = np.flatnonzero(diff == -1) + 1
    if tick_starts is not None:
        return bits, tick_starts[r_idx].astype(np.int64), tick_starts[f_idx].astype(np.int64)
    return bits, r_idx.astype(np.int64), f_idx.astype(np.int64)


def measure_channel(
    samples: np.ndarray,
    ch: int,
    fs_hz: float,
    tick_starts: Optional[np.ndarray] = None,
) -> ChannelMetrics:
    bits, rises, falls = _edge_ticks(samples, ch, tick_starts)
    total_edges = int(rises.size + falls.size)
    if bits.size < 2:
        return ChannelMetrics(ch, 0, 0, 0, None, None, None, None, None, "N/A")
    if total_edges == 0:
        lvl = "HIGH (1)" if bits[0] == 1 else "LOW (0)"
        return ChannelMetrics(ch, 0, 0, 0, None, None, None, None, None, lvl)

    ts_ns = 1e9 / fs_hz
    freq_hz = period_ns = t_high_ns = t_low_ns = duty_pct = None

    if rises.size >= 2:
        period_ns = float(np.median(np.diff(rises) * ts_ns))
        if period_ns > 0:
            freq_hz = 1e9 / period_ns
    elif falls.size >= 2:
        period_ns = float(np.median(np.diff(falls) * ts_ns))
        if period_ns > 0:
            freq_hz = 1e9 / period_ns

    if rises.size >= 1 and falls.size >= 1:
        f_pos = np.searchsorted(falls, rises)
        valid_h = f_pos < falls.size
        if np.any(valid_h):
            hw = (falls[f_pos[valid_h]] - rises[valid_h]) * ts_ns
            if hw.size:
                t_high_ns = float(np.median(hw))
        r_pos = np.searchsorted(rises, falls)
        valid_l = r_pos < rises.size
        if np.any(valid_l):
            lw = (rises[r_pos[valid_l]] - falls[valid_l]) * ts_ns
            if lw.size:
                t_low_ns = float(np.median(lw))
        if t_high_ns is not None and t_low_ns is not None and (t_high_ns + t_low_ns) > 0:
            duty_pct = 100.0 * t_high_ns / (t_high_ns + t_low_ns)

    return ChannelMetrics(ch, total_edges, int(rises.size), int(falls.size), freq_hz, period_ns, t_high_ns, t_low_ns, duty_pct, "ACTIVE")


def measure_all_channels(
    samples: np.ndarray,
    fs_hz: float,
    tick_starts: Optional[np.ndarray] = None,
) -> list[ChannelMetrics]:
    return [measure_channel(samples, ch, fs_hz, tick_starts) for ch in range(16)]


def measure_skew_table(
    samples: np.ndarray,
    fs_hz: float,
    ref_ch: int = 0,
    edge_type: str = "rising",
    max_window_samples: int = 10,
    tick_starts: Optional[np.ndarray] = None,
    deskew_ns: Optional[list[float]] = None,
) -> list[SkewRow]:
    _, ref_r, ref_f = _edge_ticks(samples, ref_ch, tick_starts)
    ref_edges = ref_r if edge_type == "rising" else ref_f
    ts_ns = 1e9 / fs_hz
    ref_off = deskew_ns[ref_ch] if deskew_ns else 0.0
    rows: list[SkewRow] = []

    for ch in range(16):
        if ch == ref_ch:
            rows.append(SkewRow(ch, ref_ch, int(ref_edges.size), 0.0, 0.0, 0.0, 0.0))
            continue
        if ref_edges.size == 0:
            rows.append(SkewRow(ch, ref_ch, 0, None, None, None, None))
            continue

        _, r_e, f_e = _edge_ticks(samples, ch, tick_starts)
        edges = r_e if edge_type == "rising" else f_e
        if edges.size == 0:
            rows.append(SkewRow(ch, ref_ch, 0, None, None, None, None))
            continue

        ch_off = deskew_ns[ch] if deskew_ns else 0.0
        deltas = []
        idx = np.searchsorted(edges, ref_edges)
        for i, r in enumerate(ref_edges):
            best = None
            for cand in (idx[i] - 1, idx[i]):
                if 0 <= cand < edges.size:
                    d = int(edges[cand]) - int(r)
                    if abs(d) <= max_window_samples and (best is None or abs(d) < abs(best)):
                        best = d
            if best is not None:
                deltas.append(best * ts_ns + (ch_off - ref_off))

        if not deltas:
            rows.append(SkewRow(ch, ref_ch, 0, None, None, None, None))
        else:
            arr = np.array(deltas, dtype=np.float64)
            rows.append(
                SkewRow(
                    ch=ch,
                    ref_ch=ref_ch,
                    matched_edges=int(arr.size),
                    mean_skew_ns=float(np.mean(arr)),
                    min_skew_ns=float(np.min(arr)),
                    max_skew_ns=float(np.max(arr)),
                    std_skew_ns=float(np.std(arr)),
                )
            )
    return rows
