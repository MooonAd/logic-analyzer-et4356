r"""
ET4356 16-Channel Logic Analyzer — Multi-Group Signal Auto-Identification Engine (v1.6)
Automatically analyzes 16-channel Raw or RLE captures without prior knowledge of protocol or pinout.

Design principles:
  1. Never drop valid candidates prematurely (e.g., short 1-byte I2C whose SCL looks periodic).
  2. When a waveform fits multiple hypotheses (e.g., short-idle repeated UART 0xF0 vs PWM, or
     low-activity SPI MOSI across multiple CPHA modes), report BOTH candidates / cap confidence
     instead of claiming a false HIGH label.
  3. Recognize SPI from CS (active-LOW or active-HIGH) + regular SCLK burst structure even when
     data lines stay constant 0x00 / 0xFF.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional
import numpy as np

from decoders import (
    STD_UART_BAUDS,
    decode_i2c,
    decode_manchester,
    decode_spi,
    decode_uart,
)
from metrics import extract_channel, measure_channel
from protocol import CaptureResult


@dataclass
class IdentifiedSignal:
    protocol: str               # "I2C", "SPI", "UART", "PWM", "Clock / PWM 50%", "Pulse Burst", "Manchester", ...
    confidence: str             # "HIGH", "MEDIUM", "CANDIDATE", "INCOMPLETE"
    channels: list[int]         # Involved channel indices
    channel_roles: dict[str, int]
    params_str: str             # Human-readable parameters
    evidence: str               # Decoded bytes / measured metrics
    warning: str = ""           # Truncation, ambiguity, or recapture recommendation
    apply_params: dict = field(default_factory=dict)  # One-click transfer to GUI decoder


def _channel_edges_ticks(
    samples: np.ndarray,
    ch: int,
    tick_starts: Optional[np.ndarray],
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return (bits, edge_indices, edge_ticks_float64)."""
    bits = extract_channel(samples, ch)
    if bits.size < 2:
        return bits, np.array([], dtype=np.int64), np.array([], dtype=np.float64)
    diff = np.diff(bits.astype(np.int8))
    edges = np.flatnonzero(diff != 0) + 1
    if edges.size == 0:
        return bits, edges, np.array([], dtype=np.float64)
    et = tick_starts[edges].astype(np.float64) if tick_starts is not None else edges.astype(np.float64)
    return bits, edges, et


def _time_weighted_mean(bits: np.ndarray, tick_starts: Optional[np.ndarray], total_ticks: int) -> float:
    if bits.size == 0:
        return 0.0
    if tick_starts is not None and bits.size == tick_starts.size:
        durs = np.empty(bits.size, dtype=np.float64)
        if bits.size > 1:
            durs[:-1] = tick_starts[1:].astype(np.float64) - tick_starts[:-1].astype(np.float64)
        durs[-1] = max(1.0, float(total_ticks) - float(tick_starts[-1]))
        return float(np.sum(bits.astype(np.float64) * durs) / max(float(np.sum(durs)), 1.0))
    return float(np.mean(bits))


def _check_periodic(
    samples: np.ndarray,
    ch: int,
    fs_hz: float,
    tick_starts: Optional[np.ndarray],
    total_ticks: Optional[int] = None,
) -> Optional[dict]:
    """Return periodicity stats if channel has continuous regular repeating period across the window."""
    bits, edges, et = _channel_edges_ticks(samples, ch, tick_starts)
    if edges.size < 4:
        return None
    n_ticks = total_ticks if total_ticks is not None else int(samples.size)
    diff = np.diff(bits.astype(np.int8))
    r_idx = np.flatnonzero(diff == 1) + 1
    f_idx = np.flatnonzero(diff == -1) + 1
    r_t = tick_starts[r_idx].astype(np.float64) if tick_starts is not None else r_idx.astype(np.float64)
    f_t = tick_starts[f_idx].astype(np.float64) if tick_starts is not None else f_idx.astype(np.float64)

    periods = np.diff(r_t) if r_t.size >= 3 else np.diff(f_t)
    if periods.size < 2:
        return None
    med_p = float(np.median(periods))
    if med_p <= 0:
        return None
    # Distinguish continuous periodic PWM/Clock from finite bursts with long idle regions
    if et[0] > 2.5 * med_p or (float(n_ticks) - et[-1]) > 2.5 * med_p:
        return None
    cv_p = float(np.std(periods)) / med_p
    dts = np.diff(et)
    if dts.size < 3:
        return None
    even_dts = dts[0::2]
    odd_dts = dts[1::2]
    cv_e = float(np.std(even_dts)) / max(float(np.median(even_dts)), 1.0)
    cv_o = float(np.std(odd_dts)) / max(float(np.median(odd_dts)), 1.0)

    max_quant_cv = 1.6 / med_p
    if cv_p <= max(0.04, max_quant_cv) and max(cv_e, cv_o) <= max(0.08, 2.5 / max(float(np.min(dts)), 1.0)):
        m = measure_channel(samples, ch, fs_hz, tick_starts)
        return {
            "freq_hz": m.freq_hz or (fs_hz / med_p),
            "period_ns": m.period_ns or (med_p * 1e9 / fs_hz),
            "duty_pct": m.duty_pct if m.duty_pct is not None else 50.0,
            "t_high_ns": m.t_high_ns,
            "t_low_ns": m.t_low_ns,
            "cycles": int(periods.size),
            "cv_p": cv_p,
            "med_p": med_p,
            "idle_head": float(et[0]),
            "idle_tail": float(n_ticks) - float(et[-1]),
        }
    return None


def _detect_i2c_pairs(
    res: CaptureResult,
    active_chs: list[int],
) -> tuple[list[IdentifiedSignal], set[int]]:
    """
    Scan all active (SCL, SDA) channel pairs for valid I2C framing.
    Does NOT pre-exclude periodic channels (so short 1-transaction I2C is always found!).
    Instead, distinguishes real I2C from continuous PWM/Clock by verifying that:
      - Almost all SCL clocks happen INSIDE START..STOP windows (>= 85%)
      - Each S..P transaction has 9*k (+0 or +1 STOP-setup) SCL rising edges
      - SDA toggles data bits while SCL==0 and stays stable while SCL==1 (except S/Sr/P)
    """
    results: list[IdentifiedSignal] = []
    used: set[int] = set()
    candidates: list[tuple[float, int, int, list, bool]] = []

    # Pre-check continuous free-running clocks/PWMs (>=20 uninterrupted cycles) — never valid I2C SDA
    continuous_periodic: set[int] = set()
    for ch in active_chs:
        p = _check_periodic(res.samples, ch, res.sample_rate_hz, res.tick_starts, res.total_ticks)
        if p is not None and p["cycles"] >= 20 and p["idle_head"] <= 1.2 * p["med_p"] and p["idle_tail"] <= 1.2 * p["med_p"]:
            continuous_periodic.add(ch)

    for ch_scl in active_chs:
        scl = extract_channel(res.samples, ch_scl)
        # Real I2C SCL idles HIGH (open-drain pull-up), so time-weighted mean is >= 0.30 even at 100% bus utilization
        if _time_weighted_mean(scl, res.tick_starts, res.total_ticks) < 0.25:
            continue
        scl_diff = np.diff(scl.astype(np.int8))
        scl_rises = np.flatnonzero(scl_diff == 1) + 1
        if scl_rises.size < 9:
            continue
        for ch_sda in active_chs:
            if ch_sda == ch_scl or ch_sda in continuous_periodic:
                continue
            sda = extract_channel(res.samples, ch_sda)
            sda_diff = np.diff(sda.astype(np.int8))
            sda_chg = np.flatnonzero(sda_diff != 0) + 1
            if sda_chg.size < 3:
                continue

            chg_while_scl_hi = int(np.sum((scl[sda_chg] == 1) & (scl[sda_chg - 1] == 1)))
            chg_while_scl_lo = int(sda_chg.size) - chg_while_scl_hi
            # Real I2C SDA toggles data bits while SCL == 0 (rejects flat SPI CS lines)
            if chg_while_scl_lo < 1:
                continue

            start_idx = sda_chg[(sda_diff[sda_chg - 1] == -1) & (scl[sda_chg] == 1) & (scl[sda_chg - 1] == 1)]
            stop_idx = sda_chg[(sda_diff[sda_chg - 1] == 1) & (scl[sda_chg] == 1) & (scl[sda_chg - 1] == 1)]
            if start_idx.size == 0:
                continue

            items = decode_i2c(res.samples, ch_scl, ch_sda, tick_starts=res.tick_starts)
            byte_items = [it for it in items if it.label not in ("S", "Sr", "P")]
            n_sp = sum(1 for it in items if it.label in ("S", "Sr", "P"))
            if not byte_items:
                continue

            # Anti-false-positive #1: Real I2C has >= 1 byte per START/STOP pair (rejects S|P|P|S noise)
            if n_sp > len(byte_items) * 2 + 2:
                continue
            extra_hi_glitches = chg_while_scl_hi - n_sp
            if extra_hi_glitches > max(1, int(len(byte_items) * 0.15)):
                continue

            # Anti-false-positive #2: Walk NON-OVERLAPPING S..P transactions so clocks are never double-counted
            # and empty S..P glitches (0 clocks, e.g. uncorrelated PWM + SPI SCLK) are explicitly rejected!
            good_9clk_tx = 0
            bad_clk_tx = 0
            empty_tx = 0
            in_tx_mask = np.zeros(scl_rises.size, dtype=bool)
            last_p = -1
            for s_i in start_idx:
                if int(s_i) < last_p:
                    continue
                nxt_p = stop_idx[stop_idx > s_i]
                if nxt_p.size == 0:
                    # Open/truncated transaction at end of buffer
                    in_tx_mask |= (scl_rises > s_i)
                    break
                p_i = int(nxt_p[0])
                last_p = p_i
                w_mask = (scl_rises > s_i) & (scl_rises < p_i)
                n_clks = int(np.sum(w_mask))
                in_tx_mask |= w_mask
                if n_clks == 0:
                    empty_tx += 1
                elif n_clks >= 9 and ((n_clks % 9 == 0) or ((n_clks - 1) % 9 == 0)):
                    good_9clk_tx += 1
                else:
                    bad_clk_tx += 1

            clks_inside_tx = int(np.sum(in_tx_mask))
            # Ensure SCL isn't a free-running continuous PWM clocking outside I2C transactions
            if scl_rises.size > 0 and (clks_inside_tx / float(scl_rises.size)) < 0.85:
                continue
            if stop_idx.size > 0 and good_9clk_tx == 0:
                continue
            if bad_clk_tx > good_9clk_tx:
                continue
            if empty_tx > max(1, good_9clk_tx):
                continue

            # Reject degenerate all-zero / all-FF streams or NACK-flooded open runs (e.g. free-running clock + SPI CS)
            unique_vals = set(it.label.split()[0] for it in byte_items)
            ack_cnt = sum(1 for it in byte_items if "ACK" in it.label and "NACK" not in it.label)
            n_degen = sum(1 for it in byte_items if it.label.split()[0] in ("0x00:W", "0x00", "0x7F:R", "0xFF"))
            if unique_vals <= {"0x00:W", "0x00", "0x7F:R", "0xFF"} and (
                len(byte_items) >= 3 or ack_cnt == 0 or chg_while_scl_lo < 2
            ):
                continue
            if len(byte_items) >= 4 and (n_degen / float(len(byte_items))) >= 0.80 and ack_cnt == 0:
                continue
            # Reject open/unterminated Sr-spam with ZERO STOPs and ZERO ACKs
            if stop_idx.size == 0 and ack_cnt == 0 and start_idx.size >= 2:
                continue
            # If SCL is a continuous free-running periodic clock across the whole capture (>=20 cycles, no idle gap),
            # require real STOP-framed 9-clock transactions, real ACKs, and real SDA bit activity per byte!
            if ch_scl in continuous_periodic:
                if good_9clk_tx == 0 or ack_cnt == 0 or chg_while_scl_lo < len(byte_items):
                    continue

            has_stop = stop_idx.size > 0
            truncated = (start_idx.size > stop_idx.size) or (not has_stop)
            score = (
                good_9clk_tx * 30.0
                + len(byte_items) * 10.0
                + ack_cnt * 4.0
                + (15.0 if has_stop else 0.0)
                - bad_clk_tx * 20.0
                - extra_hi_glitches * 10.0
            )
            if score >= 20.0:
                candidates.append((score, ch_scl, ch_sda, items, truncated))

    candidates.sort(key=lambda x: x[0], reverse=True)
    for score, ch_scl, ch_sda, items, truncated in candidates:
        if ch_scl in used or ch_sda in used:
            continue
        used.add(ch_scl)
        used.add(ch_sda)
        labels = [it.label for it in items[:12]]
        preview = " | ".join(labels) + (" ..." if len(items) > 12 else "")
        byte_items = [it for it in items if it.label not in ("S", "Sr", "P")]
        m_scl = measure_channel(res.samples, ch_scl, res.sample_rate_hz, res.tick_starts)
        clk_str = f" (~{m_scl.freq_hz / 1e3:.0f} kHz)" if (not res.ext_clk and m_scl.freq_hz) else ""
        conf = "HIGH" if (not truncated and len(byte_items) >= 1) else "MEDIUM"
        warn = "Giao dịch I2C cuối chưa thấy STOP (có thể bị cắt cuối buffer)." if truncated else ""

        results.append(
            IdentifiedSignal(
                protocol="I2C",
                confidence=conf,
                channels=[ch_scl, ch_sda],
                channel_roles={"SCL": ch_scl, "SDA": ch_sda},
                params_str=f"SCL=CH{ch_scl}, SDA=CH{ch_sda}{clk_str}",
                evidence=preview,
                warning=warn,
                apply_params={"proto": "I2C", "ch_a": ch_scl, "ch_b": ch_sda},
            )
        )
    return results, used


def _detect_spi_groups(
    res: CaptureResult,
    active_chs: list[int],
    exclude: set[int],
) -> tuple[list[IdentifiedSignal], set[int]]:
    """
    Detect SPI groups from structural CS + regular SCLK bursts FIRST:
      - Supports BOTH active-LOW CS and active-HIGH CS!
      - Works even if MOSI/MISO stays constant 0x00 or 0xFF (reports candidate modes & low-activity warning
        instead of dropping SPI or falsely claiming HIGH on the wrong mode!).
    """
    results: list[IdentifiedSignal] = []
    used: set[int] = set()
    rem = [c for c in active_chs if c not in exclude]
    if len(rem) < 2:
        return results, used

    spi_groups: list[dict] = []

    # Pre-check continuous periodic channels so free-running PWM/Clock isn't mistaken for CS-gated SCLK
    periodic_sclk_set: set[int] = set()
    for ch in rem:
        p = _check_periodic(res.samples, ch, res.sample_rate_hz, res.tick_starts, res.total_ticks)
        if p is not None and p["cycles"] >= 16:
            periodic_sclk_set.add(ch)

    for ch_sclk in rem:
        sclk, s_edges, s_et = _channel_edges_ticks(res.samples, ch_sclk, res.tick_starts)
        if s_edges.size < 14:
            continue
        s_diff = np.diff(sclk.astype(np.int8))
        rises = np.flatnonzero(s_diff == 1) + 1
        falls = np.flatnonzero(s_diff == -1) + 1
        if rises.size < 7:
            continue
        rise_ticks = res.tick_starts[rises].astype(np.float64) if res.tick_starts is not None else rises.astype(np.float64)
        all_rise_dts = np.diff(rise_ticks)
        med_sclk_p = float(np.median(all_rise_dts)) if all_rise_dts.size else 0.0

        best_cs_info = None
        for ch_cs in rem:
            if ch_cs == ch_sclk:
                continue
            cs_bits = extract_channel(res.samples, ch_cs)
            cs_diff = np.diff(cs_bits.astype(np.int8))
            cs_edges = np.flatnonzero(cs_diff != 0) + 1
            if cs_edges.size == 0 or s_edges.size < cs_edges.size * 6:
                continue

            # Test BOTH active-LOW (active_val=0) and active-HIGH (active_val=1) CS!
            for active_val in (0, 1):
                active_rises = int(np.sum(cs_bits[rises] == active_val))
                if active_rises < max(7, int(rises.size * 0.90)):
                    continue

                mean_active = _time_weighted_mean(
                    (cs_bits == active_val).astype(np.uint8), res.tick_starts, res.total_ticks
                )
                # Physics Check 1: A continuous free-running periodic PWM/Clock across the whole capture
                # paired with a mostly-idle data line (mean_active > 0.85) is NEVER a CS-gated SPI SCLK!
                if ch_sclk in periodic_sclk_set and mean_active > 0.80:
                    continue
                # Physics Check 2: SCLK must actually be GATED by CS (edge density while CS inactive << active!)
                active_ticks = mean_active * float(res.total_ticks)
                idle_ticks = (1.0 - mean_active) * float(res.total_ticks)
                idle_rises = int(rises.size) - active_rises
                if med_sclk_p > 0 and idle_ticks > 2.5 * med_sclk_p and active_ticks > 0:
                    rate_act = active_rises / active_ticks
                    rate_idl = idle_rises / idle_ticks
                    if rate_idl >= 0.25 * rate_act:
                        continue

                # Find asserted windows [start_edge .. end_edge]
                start_edges = np.flatnonzero(cs_diff == (-1 if active_val == 0 else 1)) + 1
                end_edges = np.flatnonzero(cs_diff == (1 if active_val == 0 else -1)) + 1
                if start_edges.size == 0 and cs_bits[0] == active_val:
                    start_edges = np.array([0], dtype=np.int64)

                good_windows = 0
                bad_windows = 0
                empty_windows = 0
                trunc = False
                reg_scores = []

                for se in start_edges:
                    nxt_e = end_edges[end_edges > se]
                    if nxt_e.size == 0:
                        trunc = True
                        win_r = rises[rises > se]
                        if win_r.size >= 8:
                            w_rt = rise_ticks[rises > se]
                            dts = np.diff(w_rt)
                            if dts.size >= 4 and (float(np.std(dts)) / max(float(np.median(dts)), 1.0)) <= 0.25:
                                reg_scores.append(1.0)
                        continue
                    ee = int(nxt_e[0])
                    mask_w = (rises > se) & (rises < ee)
                    cnt_clk = int(np.sum(mask_w))
                    if cnt_clk < 7:
                        if cnt_clk == 0:
                            empty_windows += 1
                        else:
                            bad_windows += 1
                        continue
                    # Intra-burst SCLK regularity check (rejects random UART bitstreams masquerading as SCLK!)
                    w_rt = rise_ticks[mask_w]
                    dts = np.diff(w_rt)
                    med_dt = float(np.median(dts)) if dts.size else 0.0
                    # Ignore up to 1 single-edge ringing glitch when checking burst clock regularity
                    if dts.size >= 4 and med_dt > 0:
                        lo_b = min(0.65 * med_dt, med_dt - 1.1)
                        hi_b = max(1.45 * med_dt, med_dt + 1.1)
                        inliers = dts[(dts >= lo_b) & (dts <= hi_b)]
                        inlier_ratio = inliers.size / float(dts.size)
                        if inlier_ratio < 0.78:
                            bad_windows += 1
                            continue
                        reg_scores.append(inlier_ratio)

                    if (cnt_clk >= 8 and cnt_clk % 8 == 0) or (cnt_clk > 8 and cnt_clk % 8 in (1, 7)):
                        good_windows += 1
                    else:
                        bad_windows += 1

                if good_windows == 0 and not (trunc and reg_scores):
                    continue
                if bad_windows > good_windows:
                    continue
                # Physics Check 3: Reject fake CS lines (like MOSI) that pulse many times with 0 clocks inside!
                if empty_windows > max(2, good_windows):
                    continue

                # Prefer natural CS polarity where CS is idle most of the time
                pol_bonus = 6.0 if active_val == 0 else 0.0
                if mean_active > 0.85:
                    pol_bonus -= 8.0
                c_score = good_windows * 25.0 + active_rises * 0.25 - bad_windows * 18.0 - empty_windows * 8.0 + pol_bonus
                if best_cs_info is None or c_score > best_cs_info["score"]:
                    best_cs_info = {
                        "score": c_score,
                        "ch_cs": ch_cs,
                        "active_val": active_val,
                        "trunc": trunc,
                        "good_windows": good_windows,
                    }

        if best_cs_info is None:
            continue

        ch_cs = best_cs_info["ch_cs"]
        active_val = best_cs_info["active_val"]
        cs_active_low = (active_val == 0)
        cs_bits = extract_channel(res.samples, ch_cs)

        # Find data lines whose transitions occur inside CS-asserted windows
        data_chs: list[int] = []
        for ch_d in rem:
            if ch_d in (ch_sclk, ch_cs):
                continue
            _, d_edges, _ = _channel_edges_ticks(res.samples, ch_d, res.tick_starts)
            if d_edges.size == 0:
                continue
            in_cs = int(np.sum(cs_bits[d_edges] == active_val))
            if in_cs >= max(1, int(d_edges.size * 0.75)):
                data_chs.append(ch_d)

        # Idle SCLK level while CS is deasserted gives CPOL directly!
        idle = cs_bits != active_val
        high_idle = _time_weighted_mean(idle & (sclk == 1), res.tick_starts, res.total_ticks)
        low_idle = _time_weighted_mean(idle & (sclk == 0), res.tick_starts, res.total_ticks)
        cpol_est = int(high_idle > low_idle)

        # Evaluate modes & data activity
        plausible_modes = [cpol_est * 2, cpol_est * 2 + 1]
        best_dec = []
        best_mode = cpol_est * 2
        mode_ambiguous = True
        data_constant = False

        if data_chs:
            primary_data = data_chs[0]
            miso_ch = data_chs[1] if len(data_chs) > 1 else None
            # Count transitions of primary data line strictly inside CS active
            _, d0_edges, data_ticks = _channel_edges_ticks(res.samples, primary_data, res.tick_starts)
            d0_in_cs = int(np.sum(cs_bits[d0_edges] == active_val)) if d0_edges.size else 0

            mode_scores: list[tuple[float, int, list, float]] = []
            for mode in range(4):
                cpol = (mode >> 1) & 1
                cpha = mode & 1
                sample_rising = (cpol == cpha)
                s_idx = rises if sample_rising else falls
                s_idx = s_idx[cs_bits[s_idx] == active_val]
                if s_idx.size < 8:
                    continue
                # Compare one sampling tick around each clock edge in either storage format.
                times = res.tick_starts[s_idx].astype(np.int64) if res.is_rle else s_idx
                left = np.searchsorted(data_ticks, times)
                right = np.searchsorted(data_ticks, times + 1, side="right")
                stab_ratio = float(np.mean(left == right))
                cpol_bonus = 0.30 if cpol == cpol_est else 0.0
                dec = decode_spi(
                    res.samples, ch_sclk, primary_data, miso_ch, ch_cs,
                    cpol=cpol, cpha=cpha, cs_active_low=cs_active_low, tick_starts=res.tick_starts, neutral_data=True,
                )
                if dec:
                    mode_scores.append((stab_ratio + cpol_bonus, mode, dec, stab_ratio))

            if mode_scores:
                mode_scores.sort(key=lambda x: x[0], reverse=True)
                top_sc = mode_scores[0][0]
                best_mode = mode_scores[0][1]
                best_dec = mode_scores[0][2]
                plausible_modes = [m for sc, m, _, _ in mode_scores if sc >= top_sc - 0.12]
                vals_mo = {it.label.split()[0] for it in best_dec}
                data_constant = (d0_in_cs < 2) or (vals_mo <= {"A:00", "A:FF"})
                mode_ambiguous = (len(plausible_modes) > 1) or data_constant
        else:
            # No toggling data channel found — still keep SPI (SCLK + CS) because MOSI/MISO may be constant 0x00 or 0xFF!
            data_constant = True
            mode_ambiguous = True

        spi_groups.append(
            {
                "score": best_cs_info["score"] + len(best_dec) * 2.5 + (0.0 if data_constant else 10.0),
                "ch_sclk": ch_sclk,
                "ch_cs": ch_cs,
                "cs_active_low": cs_active_low,
                "data_chs": data_chs[:2],
                "best_mode": best_mode,
                "modes": plausible_modes,
                "dec": best_dec,
                "trunc": best_cs_info["trunc"],
                "mode_ambiguous": mode_ambiguous,
                "data_constant": data_constant,
            }
        )

    spi_groups.sort(key=lambda x: x["score"], reverse=True)
    for g in spi_groups:
        ch_sclk, ch_cs, data_chs = g["ch_sclk"], g["ch_cs"], g["data_chs"]
        grp_chs = [ch_sclk, ch_cs] + data_chs
        if any(c in used for c in grp_chs):
            continue
        used.update(grp_chs)
        m_sclk = measure_channel(res.samples, ch_sclk, res.sample_rate_hz, res.tick_starts)
        clk_str = f" (~{m_sclk.freq_hz / 1e6:.2f} MHz)" if (not res.ext_clk and m_sclk.freq_hz) else ""
        cs_pol_str = "" if g["cs_active_low"] else " [CS Active-HIGH]"
        roles = {"SCLK": ch_sclk, "CS": ch_cs}
        if len(data_chs) >= 1:
            roles["DATA A"] = data_chs[0]
        if len(data_chs) >= 2:
            roles["DATA B"] = data_chs[1]

        modes = g["modes"]
        best_mode = g["best_mode"]
        mode_note = (
            f"Mode {best_mode}" if not g["mode_ambiguous"]
            else f"Mode {best_mode} (ứng viên: {','.join(map(str, modes))})"
        )

        warns = []
        if data_chs:
            warns.append("Chiều truyền chưa xác định. Đối chiếu sơ đồ để gán MOSI/MISO.")
        if not data_chs:
            warns.append("Nhận dạng cụm SCLK+CS nhưng chưa có kênh dữ liệu đổi trạng thái (MOSI/MISO có thể giữ cố định 0x00/0xFF).")
        elif g["data_constant"]:
            warns.append(f"Dữ liệu ít chuyển mức (toàn 0x00/0xFF) — không đủ cạnh chốt duy nhất CPHA (xem ứng viên Mode {','.join(map(str, modes))}).")
        elif len(modes) > 1:
            warns.append(f"Nhiều SPI Mode ứng viên ({', '.join(f'Mode {m}' for m in modes)}) — cần đối chiếu CPOL/CPHA.")
        if not g["cs_active_low"]:
            warns.append("Phát hiện CS tích cực mức CAO (Active-HIGH).")
        if g["trunc"]:
            warns.append("Giao dịch SPI cuối bị cắt — tăng Depth hoặc bật RLE.")

        if not data_chs or g["data_constant"]:
            conf = "CANDIDATE"
        elif g["mode_ambiguous"] or g["trunc"]:
            conf = "MEDIUM"
        else:
            conf = "HIGH"

        preview = (
            (" ".join(it.label for it in g["dec"][:10]) + (" ..." if len(g["dec"]) > 10 else ""))
            if g["dec"] else "SCLK + CS bursts detected (constant/unassigned data line)"
        )
        apply_p = {
            "proto": "SPI",
            "ch_a": ch_sclk,
            "ch_d": ch_cs,
            "spi_mode": best_mode,
            "cs_active_high": not g["cs_active_low"],
        }
        if data_chs:
            apply_p["ch_b"] = data_chs[0]
            apply_p["ch_c"] = data_chs[1] if len(data_chs) > 1 else None

        results.append(
            IdentifiedSignal(
                protocol="SPI",
                confidence=conf,
                channels=grp_chs,
                channel_roles=roles,
                params_str=f"SCLK=CH{ch_sclk}, CS=CH{ch_cs}{cs_pol_str}"
                + "".join(f", {role}=CH{channel}" for role, channel in roles.items() if role.startswith("DATA"))
                + ("" if data_chs else ", DATA=?")
                + f" · {mode_note}{clk_str}",
                evidence=preview,
                warning=" ".join(warns),
                apply_params=apply_p,
            )
        )
    return results, used


def _has_pulse_burst(rising_ticks: np.ndarray, edge_ticks: np.ndarray, total_ticks: int) -> bool:
    """Require a train of regularly spaced pulses separated from idle time."""
    periods = np.diff(rising_ticks)
    if periods.size < 4:
        return False
    period = float(np.median(periods))
    gaps = periods > 4 * period
    if not (gaps.any() or edge_ticks[0] > 4 * period or total_ticks - edge_ticks[-1] > 4 * period):
        return False
    # Ignore the long idle periods; require most remaining periods to fit the train.
    regular = np.abs(periods - period) <= max(2, 0.12 * period)
    if regular.sum() < 0.85 * np.count_nonzero(~gaps):
        return False
    return bool(np.any(np.convolve(regular.astype(int), [1, 1, 1, 1], mode="valid") == 4))


def score_uart_channel(
    samples: np.ndarray,
    ch: int,
    fs_hz: float,
    tick_starts: Optional[np.ndarray] = None,
    total_ticks: Optional[int] = None,
) -> tuple[Optional[dict], list[dict], bool]:
    """
    Multi-candidate UART hypothesis tester (handles repeated 0xF0 / short-idle / RLE glitches).
    Returns (best_candidate_dict, top_candidates, looks_truncated).
    """
    bits, edges, et = _channel_edges_ticks(samples, ch, tick_starts)
    n_ticks = total_ticks if total_ticks is not None else int(samples.size)
    if edges.size < 2:
        return None, [], (edges.size == 1)

    dts = np.diff(et)
    med_dt = float(np.median(dts)) if dts.size else 0.0
    valid_dts = dts[dts >= max(2.0, med_dt * 0.05)] if med_dt >= 20.0 else dts[dts >= 2.0]
    if valid_dts.size == 0:
        valid_dts = dts[dts >= 2.0]
    if valid_dts.size == 0:
        return None, [], False

    p5 = float(np.percentile(valid_dts, 5))
    short_cluster = valid_dts[valid_dts <= p5 * 1.35]
    min_pw = float(np.mean(short_cluster)) if short_cluster.size else p5
    p10_pw = float(np.percentile(valid_dts, 10))

    cand_bauds: set[int] = set()
    for std in STD_UART_BAUDS:
        spb = fs_hz / float(std)
        if 3.0 <= spb <= n_ticks / 9.0:
            cand_bauds.add(std)
    for mult in (1, 2, 3, 4, 5):
        raw_b = (fs_hz / min_pw) * mult
        snapped = None
        for std in STD_UART_BAUDS:
            if abs(raw_b - std) / float(std) <= 0.06:
                snapped = std
                break
        if snapped is not None:
            spb = fs_hz / float(snapped)
            if 3.0 <= spb <= n_ticks / 9.0:
                cand_bauds.add(snapped)
        elif mult == 1:
            b_int = int(round(raw_b))
            spb = fs_hz / float(max(b_int, 1))
            if 3.0 <= spb <= n_ticks / 9.0 and 300 <= b_int <= 2_000_000:
                cand_bauds.add(b_int)

    short_dts = valid_dts[valid_dts <= np.percentile(valid_dts, 80) * 1.5]
    is_uniform_burst = (
        short_dts.size >= 6
        and (float(np.std(short_dts)) / max(float(np.median(short_dts)), 1.0)) < 0.12
    )
    mean_level = _time_weighted_mean(bits, tick_starts, n_ticks)

    looks_truncated = False
    scored: list[dict] = []

    for baud in sorted(cand_bauds):
        spb = fs_hz / float(baud)
        if p10_pw < 0.60 * spb:
            continue
        pols = []
        if mean_level >= 0.20:
            pols.append(True)
        if mean_level <= 0.35 and baud in STD_UART_BAUDS and not is_uniform_burst:
            pols.append(False)
        if not pols:
            continue

        for idle_high in pols:
            for parity in ("N", "E", "O"):
                items = decode_uart(
                    samples, ch, fs_hz, baud=baud, parity=parity, idle_high=idle_high,
                    tick_starts=tick_starts, total_ticks=n_ticks,
                )
                if not items:
                    continue
                n_tot = len(items)
                n_err = sum(1 for it in items if it.is_error)
                n_ok = n_tot - n_err
                if n_ok == 0:
                    continue
                err_rate = n_err / float(n_tot)
                if err_rate > 0.25:
                    continue

                align_errs = []
                for it in items[:20]:
                    in_frame = et[(et >= it.start_idx) & (et <= it.end_idx)]
                    if in_frame.size >= 2:
                        phases = (in_frame - float(it.start_idx)) / spb
                        align_errs.extend(np.abs(phases - np.round(phases)).tolist())
                mean_align = float(np.mean(align_errs)) if align_errs else 0.5
                if mean_align > 0.22:
                    continue

                vals = []
                ascii_ok = 0
                for it in items:
                    try:
                        v = int(it.label.split()[0], 16)
                        vals.append(v)
                        if (32 <= v <= 126) or v in (9, 10, 13):
                            ascii_ok += 1
                    except Exception:
                        pass
                if not vals:
                    continue
                if len(set(vals)) == 1 and vals[0] in (0x00, 0xFF):
                    continue
                if baud not in STD_UART_BAUDS and len(set(vals)) == 1 and vals[0] in (0x55, 0xAA, 0xF0):
                    continue

                ascii_ratio = ascii_ok / float(len(vals))
                par_bias = 0.0 if parity == "N" else -1.5
                std_bonus = 3.0 if baud in STD_UART_BAUDS else 0.0
                pw_ratio = min_pw / spb
                int_mult_err = abs(pw_ratio - max(1.0, round(pw_ratio)))
                grid_bonus = max(0.0, 12.0 * (1.0 - mean_align / 0.22)) + max(0.0, 6.0 * (1.0 - int_mult_err * 3.0))

                score = (
                    min(n_ok, 40) * 2.5
                    - err_rate * 85.0
                    + grid_bonus
                    + ascii_ratio * 8.0
                    + std_bonus
                    + par_bias
                    + (2.0 if idle_high else 0.0)
                )
                if n_ok == 1 and n_ticks < int(spb * 22):
                    looks_truncated = True

                scored.append(
                    {
                        "score": score,
                        "baud": baud,
                        "parity": parity,
                        "idle_high": idle_high,
                        "items": items,
                        "n_ok": n_ok,
                        "n_err": n_err,
                        "mean_align": mean_align,
                        "unique_vals": set(vals),
                    }
                )

    if not scored:
        if edges.size >= 2 and (n_ticks / fs_hz) < 0.002:
            looks_truncated = True
        return None, [], looks_truncated

    scored.sort(key=lambda x: x["score"], reverse=True)
    best = scored[0]
    last_e = float(et[-1])
    spb_best = fs_hz / float(best["baud"])
    if (n_ticks - last_e) < 10.0 * spb_best and best["n_ok"] < 3:
        looks_truncated = True

    top_unique: list[dict] = []
    seen_keys = set()
    for c in scored:
        key = (c["baud"], c["parity"], c["idle_high"])
        if key not in seen_keys and c["score"] >= best["score"] - 4.0:
            seen_keys.add(key)
            top_unique.append(c)
        if len(top_unique) >= 3:
            break

    return best, top_unique, looks_truncated


def _build_uart_finding(ch: int, best_u: dict, top_u: list[dict], u_trunc: bool, force_candidate: bool = False, extra_warn: str = "") -> IdentifiedSignal:
    items = best_u["items"]
    chars = []
    for it in items[:24]:
        try:
            b = int(it.label.split()[0], 16)
            chars.append(chr(b) if 32 <= b <= 126 else f"\\x{b:02X}")
        except Exception:
            pass
    hex_preview = " ".join(it.label.split()[0] for it in items[:8])
    ascii_preview = "".join(chars)
    pol_str = "" if best_u["idle_high"] else " Inv"
    cfg_str = f"{best_u['baud']} 8{best_u['parity']}1{pol_str}"
    cand_note = ""
    if len(top_u) > 1:
        others = [f"{c['baud']} 8{c['parity']}1" for c in top_u[1:]]
        cand_note = f" (ứng viên khác: {', '.join(others)})"
    warn_parts = []
    if extra_warn:
        warn_parts.append(extra_warn)
    if u_trunc:
        warn_parts.append("Khung UART có dấu hiệu bị cắt cuối cửa sổ — nên giảm Rate hoặc bật RLE.")
    if best_u["n_err"] > 0:
        warn_parts.append(f"Có {best_u['n_err']}/{len(items)} byte lỗi khung/parity.")

    if force_candidate:
        conf = "CANDIDATE"
    elif best_u["n_ok"] >= 3 and best_u["n_err"] == 0 and best_u["mean_align"] < 0.12:
        conf = "HIGH"
    else:
        conf = "MEDIUM"

    return IdentifiedSignal(
        protocol="UART",
        confidence=conf,
        channels=[ch],
        channel_roles={"RX/TX": ch},
        params_str=f"CH{ch} · {cfg_str}{cand_note}",
        evidence=f"{len(items)}B: '{ascii_preview}' [{hex_preview}]",
        warning=" ".join(warn_parts),
        apply_params={
            "proto": "UART",
            "ch_a": ch,
            "baud": best_u["baud"],
            "parity": best_u["parity"],
            "invert": not best_u["idle_high"],
        },
    )


def auto_identify_capture(res: CaptureResult, channel_names: Optional[list[str]] = None) -> list[IdentifiedSignal]:
    """
    Main entry point: analyze all 16 channels in `res` (Raw or RLE) and return a list of
    independent IdentifiedSignal groups.
    """
    findings: list[IdentifiedSignal] = []
    active_chs: list[int] = []
    edge_counts: dict[int, int] = {}
    for ch in range(16):
        _, edges, _ = _channel_edges_ticks(res.samples, ch, res.tick_starts)
        edge_counts[ch] = int(edges.size)
        if edges.size > 0:
            active_chs.append(ch)

    if not active_chs:
        return [
            IdentifiedSignal(
                protocol="No Activity",
                confidence="INCOMPLETE",
                channels=[],
                channel_roles={},
                params_str="Tất cả 16 kênh đều tĩnh (0 cạnh)",
                evidence="-",
                warning="Kiểm tra dây nối GND/tín hiệu hoặc thử tăng cửa sổ thu (giảm Sample Rate / bật RLE).",
            )
        ]

    # 1. Detect I2C pairs (scores all pairs including short 1-transaction I2C!)
    i2c_list, used_i2c = _detect_i2c_pairs(res, active_chs)
    findings.extend(i2c_list)

    # 2. Detect SPI groups (CS active-LOW/HIGH + regular SCLK bursts, even if data is constant!)
    spi_list, used_spi = _detect_spi_groups(res, active_chs, exclude=used_i2c)
    findings.extend(spi_list)

    claimed = used_i2c | used_spi
    remaining = [c for c in active_chs if c not in claimed]

    if res.ext_clk:
        if remaining:
            findings.append(
                IdentifiedSignal(
                    protocol="State Bus (ExtClk)",
                    confidence="CANDIDATE",
                    channels=remaining,
                    channel_roles={"BASE": remaining[0]},
                    params_str=f"CH{remaining[0]}..CH{remaining[-1]} (chế độ Clock ngoài CH15)",
                    evidence=f"{len(remaining)} kênh hoạt động theo cạnh lên CH15",
                    warning="Tắt Ext Clk để nhận dạng tự động UART / PWM / Manchester theo thời gian thực.",
                )
            )
        return findings

    # 3. Remaining channels: evaluate Periodic/PWM AND UART JOINTLY before assigning labels!
    for ch in remaining:
        ec = edge_counts[ch]
        if ec < 3:
            findings.append(
                IdentifiedSignal(
                    protocol="Chưa đủ dữ liệu",
                    confidence="INCOMPLETE",
                    channels=[ch],
                    channel_roles={"CH": ch},
                    params_str=f"CH{ch} chỉ có {ec} cạnh trong cửa sổ thu",
                    evidence=f"Span = {res.total_ticks / res.sample_rate_hz * 1e6:.1f} µs",
                    warning="Cửa sổ thu quá ngắn — hãy giảm tốc độ lấy mẫu hoặc bật RLE để thu dài hơn.",
                )
            )
            continue

        per = _check_periodic(res.samples, ch, res.sample_rate_hz, res.tick_starts, res.total_ticks)
        best_u, top_u, u_trunc = score_uart_channel(
            res.samples, ch, res.sample_rate_hz,
            tick_starts=res.tick_starts, total_ticks=res.total_ticks,
        )

        # Does a clean standard-baud UART candidate exist?
        strong_uart = (
            best_u is not None
            and best_u["score"] >= 14.0
            and best_u["baud"] in STD_UART_BAUDS
            and best_u["n_err"] == 0
            and best_u["n_ok"] >= 2
            and best_u["mean_align"] <= 0.10
        )

        if per is not None:
            duty = per["duty_pct"]
            freq = per["freq_hz"]
            if freq >= 1e6:
                f_str = f"{freq / 1e6:.4f} MHz"
            elif freq >= 1e3:
                f_str = f"{freq / 1e3:.3f} kHz"
            else:
                f_str = f"{freq:.2f} Hz"

            is_sq50 = 48.0 <= duty <= 52.0
            proto_lbl = "Clock / PWM 50%" if is_sq50 else "PWM"
            th_s = f"{per['t_high_ns']:.1f} ns" if per["t_high_ns"] is not None else "-"
            tl_s = f"{per['t_low_ns']:.1f} ns" if per["t_low_ns"] is not None else "-"

            # Check genuine PWM vs repeated-byte UART ambiguity (e.g. repeated 0xF0 with short idle tail!)
            # Note: A long uninterrupted continuous clock (>=24 crystal-regular cycles with zero idle pause)
            # is overwhelmingly Clock/PWM rather than 2000+ back-to-back 0xF0 UART bytes!
            is_long_continuous_clock = (
                per["cycles"] >= 24
                and per["idle_head"] <= 1.2 * per["med_p"]
                and per["idle_tail"] <= 1.2 * per["med_p"]
            )
            uart_ambiguous = False
            if strong_uart and best_u["n_ok"] >= 3 and not is_long_continuous_clock:
                spb_u = res.sample_rate_hz / float(best_u["baud"])
                p_bits = per["med_p"] / spb_u
                low_bits = (per["t_low_ns"] * 1e-9 * res.sample_rate_hz) / spb_u if per["t_low_ns"] else 0.0
                # Exact UART bit-grid match (e.g., 10..15 bits/period AND integer bit-width LOW pulse like 5.0 for 0xF0!)
                if (
                    9.5 <= p_bits <= 16.5
                    and abs(p_bits - round(p_bits)) <= 0.12
                    and abs(low_bits - max(1.0, round(low_bits))) <= 0.15
                ):
                    uart_ambiguous = True

            if uart_ambiguous:
                amb_warn = (
                    f"Mơ hồ giữa {proto_lbl} ({f_str}, duty {duty:.1f}%) và UART {best_u['baud']} 8{best_u['parity']}1 "
                    f"lặp byte — hiển thị cả 2 ứng viên, thu cửa sổ dài hơn (RLE) để xác nhận khoảng nghỉ."
                )
                findings.append(
                    IdentifiedSignal(
                        protocol=proto_lbl,
                        confidence="CANDIDATE",
                        channels=[ch],
                        channel_roles={"SIG": ch},
                        params_str=f"CH{ch} · {f_str} · duty {duty:.1f}% (ứng viên)",
                        evidence=f"T_high={th_s}, T_low={tl_s} ({per['cycles']} chu kỳ)",
                        warning=amb_warn,
                    )
                )
                findings.append(_build_uart_finding(ch, best_u, top_u, u_trunc, force_candidate=True, extra_warn=amb_warn))
            else:
                warn = (
                    "Xung vuông ~50% có thể là Clock hoặc PWM 50% (chỉ phân biệt được khi biết ngữ cảnh mạch)."
                    if is_sq50 else ""
                )
                findings.append(
                    IdentifiedSignal(
                        protocol=proto_lbl,
                        confidence="HIGH",
                        channels=[ch],
                        channel_roles={"SIG": ch},
                        params_str=f"CH{ch} · {f_str} · duty {duty:.1f}%",
                        evidence=f"T_high={th_s}, T_low={tl_s} ({per['cycles']} chu kỳ)",
                        warning=warn,
                    )
                )
            continue

        if best_u is not None and best_u["score"] >= 14.0:
            findings.append(_build_uart_finding(ch, best_u, top_u, u_trunc))
            continue

        # Try Manchester bimodal line-code check
        bits, edges, et = _channel_edges_ticks(res.samples, ch, res.tick_starts)
        dts = np.diff(et)
        valid_dts = dts[dts >= 2.0]
        manch_found = False
        if valid_dts.size >= 8:
            p15 = float(np.percentile(valid_dts, 15))
            p85 = float(np.percentile(valid_dts, 85))
            ratio = p85 / max(p15, 1.0)
            if 1.75 <= ratio <= 2.25:
                m_items, m_rate = decode_manchester(
                    res.samples, ch, res.sample_rate_hz, bitrate_hz=0.0,
                    convention="ieee", tick_starts=res.tick_starts,
                )
                if len(m_items) >= 2:
                    manch_found = True
                    preview = " ".join(it.label.split()[0] for it in m_items[:10])
                    findings.append(
                        IdentifiedSignal(
                            protocol="Manchester",
                            confidence="CANDIDATE",
                            channels=[ch],
                            channel_roles={"DATA": ch},
                            params_str=f"CH{ch} · ~{m_rate / 1e3:.1f} kbps (IEEE/Thomas ứng viên)",
                            evidence=f"{len(m_items)}B (IEEE): {preview}",
                            warning="Thử cả chuẩn IEEE 802.3 và G.E. Thomas trong tab Decoder để đối chiếu.",
                            apply_params={"proto": "Manchester", "ch_a": ch},
                        )
                    )
        if manch_found:
            continue

        # Periodic pulse bursts (e.g., 10-pulse skew bursts repeating every 10 ms)
        m_ch = measure_channel(res.samples, ch, res.sample_rate_hz, res.tick_starts)
        if m_ch.freq_hz and m_ch.duty_pct is not None and _has_pulse_burst(et[bits[edges] == 1], et, res.total_ticks):
            f = m_ch.freq_hz
            f_str = f"{f / 1e6:.4f} MHz" if f >= 1e6 else (f"{f / 1e3:.2f} kHz" if f >= 1e3 else f"{f:.2f} Hz")
            findings.append(
                IdentifiedSignal(
                    protocol="Pulse Burst",
                    confidence="MEDIUM",
                    channels=[ch],
                    channel_roles={"SIG": ch},
                    params_str=f"CH{ch} · ~{f_str} · duty {m_ch.duty_pct:.1f}% ({ec} cạnh)",
                    evidence=f"T_high={m_ch.t_high_ns or 0:.1f} ns, T_low={m_ch.t_low_ns or 0:.1f} ns",
                    warning="Xung theo cụm (burst) hoặc không liên tục — kiểm tra waveform để xác nhận.",
                )
            )
            continue

        warn_msg = (
            "Tín hiệu có thể bị cắt hoặc chưa đủ chu kỳ — thử giảm Sample Rate / bật RLE, hoặc xuất .sr mở trong PulseView."
            if u_trunc or ec < 10
            else "Chưa khớp chắc chắn UART/SPI/I2C/PWM — dùng Cursor đo thủ công hoặc xuất .sr mở trong PulseView."
        )
        findings.append(
            IdentifiedSignal(
                protocol="Xung chưa xác định",
                confidence="INCOMPLETE" if (u_trunc or ec < 10) else "CANDIDATE",
                channels=[ch],
                channel_roles={"CH": ch},
                params_str=f"CH{ch} ({ec} cạnh)",
                evidence=f"{ec} cạnh, khoảng cách cạnh {dts.min() * 1e6 / res.sample_rate_hz:.3g}–{dts.max() * 1e6 / res.sample_rate_hz:.3g} µs",
                warning=warn_msg,
            )
        )

    return findings
