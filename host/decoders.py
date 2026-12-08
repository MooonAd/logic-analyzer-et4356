"""
Protocol Decoders (UART, SPI, I2C) & IEEE 1364 VCD Exporter (Raw + Native RLE Support)
All DecodedItem start_idx / end_idx are in absolute sample ticks (works identically for Raw & RLE).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional
import csv
import json
import zipfile
import numpy as np
from metrics import extract_channel
from protocol import CaptureResult


@dataclass
class DecodedItem:
    protocol: str
    start_idx: int
    end_idx: int
    label: str
    detail: str
    is_error: bool = False


def _bit_at_tick(bits: np.ndarray, tick_starts: Optional[np.ndarray], tick: int) -> int:
    if tick_starts is None:
        return int(bits[tick])
    idx = int(np.searchsorted(tick_starts, tick, side="right")) - 1
    idx = max(0, min(idx, bits.size - 1))
    return int(bits[idx])


STD_UART_BAUDS = (
    1200, 2400, 4800, 9600, 14400, 19200, 38400, 57600,
    115200, 230400, 460800, 500000, 921600, 1000000, 2000000,
)


def detect_uart_baud(
    samples: np.ndarray,
    ch: int,
    fs_hz: float,
    tick_starts: Optional[np.ndarray] = None,
    total_ticks: Optional[int] = None,
) -> Optional[int]:
    """
    Estimate UART baud rate via multi-candidate framing/alignment scoring
    (handles tricky patterns like repeated 0xF0 where min pulse width = 5 * T_bit!).
    """
    from auto_identify import score_uart_channel

    best, _, _ = score_uart_channel(samples, ch, fs_hz, tick_starts=tick_starts, total_ticks=total_ticks)
    if best is not None:
        return int(best["baud"])

    # Fallback: shortest pulse cluster if capture is too short for a full frame
    bits = extract_channel(samples, ch)
    if bits.size < 3:
        return None
    diff = np.diff(bits.astype(np.int8))
    edges = np.flatnonzero(diff != 0) + 1
    if edges.size < 3:
        return None
    edge_ticks = tick_starts[edges].astype(np.float64) if tick_starts is not None else edges.astype(np.float64)
    dts = np.diff(edge_ticks)
    if dts.size == 0:
        return None
    med = float(np.median(dts))
    valid_dts = dts[dts >= max(2.0, med * 0.05)] if med >= 10.0 else dts[dts >= 2.0]
    if valid_dts.size == 0:
        valid_dts = dts
    p5 = float(np.percentile(valid_dts, 5))
    if p5 <= 0:
        return None
    bit_cluster = valid_dts[valid_dts <= p5 * 1.35]
    min_pw = float(np.mean(bit_cluster)) if bit_cluster.size else p5
    raw_baud = fs_hz / min_pw
    for std in STD_UART_BAUDS:
        if abs(raw_baud - std) / float(std) <= 0.06:
            return std
    return max(300, int(round(raw_baud)))


def decode_uart(
    samples: np.ndarray,
    ch: int,
    fs_hz: float,
    baud: int = 115200,
    data_bits: int = 8,
    parity: str = "N",
    idle_high: bool = True,
    tick_starts: Optional[np.ndarray] = None,
    total_ticks: Optional[int] = None,
) -> list[DecodedItem]:
    bits = extract_channel(samples, ch)
    if not idle_high:
        bits = 1 - bits
    if bits.size < 2:
        return []
    n_ticks = total_ticks if total_ticks is not None else int(bits.size)
    spb = fs_hz / float(baud)
    if spb < 2.0 or n_ticks < int(spb * 2):
        return []
    parity_u = (parity or "N").upper()
    has_parity = parity_u in ("E", "O")

    # Falling edges in tick coordinates (O(N_records), never expands RLE!)
    diff = np.diff(bits.astype(np.int8))
    fall_idx = np.flatnonzero(diff == -1) + 1
    if fall_idx.size == 0:
        return []
    fall_ticks = tick_starts[fall_idx].tolist() if tick_starts is not None else fall_idx.tolist()

    # For RLE, build a compact transition table and walk a monotonic cursor
    # instead of calling np.searchsorted per bit (~855k scalar calls -> linear scan).
    is_rle = tick_starts is not None
    if is_rle:
        changes = np.flatnonzero(diff != 0) + 1
        t_list = [int(tick_starts[0])] + tick_starts[changes].astype(np.int64).tolist()
        v_list = [int(bits[0])] + bits[changes].astype(np.int64).tolist()
        m_trans = len(t_list)
        frame_cur = 0
        raw_bits = None
    else:
        t_list = []
        v_list = []
        m_trans = 0
        frame_cur = 0
        raw_bits = bits.tolist()

    items: list[DecodedItem] = []
    min_next_tick = 0
    stop_bit_idx = data_bits + (1 if has_parity else 0)
    for ft in fall_ticks:
        start_pos = int(ft)
        if start_pos < min_next_tick:
            continue
        mid_start = int(round(start_pos + 0.5 * spb))
        if mid_start >= n_ticks:
            break
        if is_rle:
            while frame_cur + 1 < m_trans and t_list[frame_cur + 1] <= start_pos:
                frame_cur += 1
            p = frame_cur
            while p + 1 < m_trans and t_list[p + 1] <= mid_start:
                p += 1
            if v_list[p] != 0:
                continue
        else:
            if raw_bits[mid_start] != 0:
                continue

        val = 0
        valid = True
        for b in range(data_bits):
            pos = int(round(start_pos + (1.5 + b) * spb))
            if pos >= n_ticks:
                valid = False
                break
            if is_rle:
                while p + 1 < m_trans and t_list[p + 1] <= pos:
                    p += 1
                bit_v = v_list[p]
            else:
                bit_v = raw_bits[pos]
            if bit_v:
                val |= (1 << b)
        if not valid:
            break

        par_err = False
        if has_parity:
            par_pos = int(round(start_pos + (1.5 + data_bits) * spb))
            if par_pos >= n_ticks:
                break
            if is_rle:
                while p + 1 < m_trans and t_list[p + 1] <= par_pos:
                    p += 1
                par_bit = v_list[p]
            else:
                par_bit = raw_bits[par_pos]
            ones = val.bit_count() + par_bit
            par_err = (ones % 2 != 0) if parity_u == "E" else (ones % 2 == 0)

        stop_pos = int(round(start_pos + (1.5 + stop_bit_idx) * spb))
        if stop_pos >= n_ticks:
            break
        if is_rle:
            while p + 1 < m_trans and t_list[p + 1] <= stop_pos:
                p += 1
            stop_bit = v_list[p]
        else:
            stop_bit = raw_bits[stop_pos]
        frame_err = (stop_bit != 1)
        end_pos = min(n_ticks - 1, int(round(start_pos + (2.0 + stop_bit_idx) * spb)))
        ch_txt = chr(val) if 32 <= val <= 126 else "."
        err_tags = []
        if par_err:
            err_tags.append("PE")
        if frame_err:
            err_tags.append("FE")
        err_suffix = f" [{'/'.join(err_tags)}]" if err_tags else ""
        lbl = f"0x{val:02X} '{ch_txt}'{err_suffix}" if not err_tags else f"0x{val:02X}{err_suffix}"
        items.append(
            DecodedItem(
                protocol="UART",
                start_idx=start_pos,
                end_idx=end_pos,
                label=lbl,
                detail=f"Byte=0x{val:02X} ({val}) ASCII='{ch_txt}' {data_bits}{parity_u}1"
                + (" PARITY_ERR" if par_err else "")
                + (" FRAME_ERR" if frame_err else ""),
                is_error=(frame_err or par_err),
            )
        )
        min_next_tick = stop_pos
    return items


def decode_spi(
    samples: np.ndarray,
    ch_sclk: int,
    ch_mosi: int,
    ch_miso: Optional[int],
    ch_cs: Optional[int],
    cpol: int = 0,
    cpha: int = 0,
    cs_active_low: bool = True,
    bits_per_word: int = 8,
    msb_first: bool = True,
    tick_starts: Optional[np.ndarray] = None,
    neutral_data: bool = False,
    data_a_is_miso: bool = False,
) -> list[DecodedItem]:
    sclk = extract_channel(samples, ch_sclk)
    mosi = extract_channel(samples, ch_mosi)
    miso = extract_channel(samples, ch_miso) if ch_miso is not None else None
    cs = extract_channel(samples, ch_cs) if ch_cs is not None else None

    sample_rising = (cpol == cpha)
    diff = np.diff(sclk.astype(np.int8))
    edges = (np.flatnonzero(diff == 1) + 1) if sample_rising else (np.flatnonzero(diff == -1) + 1)

    items: list[DecodedItem] = []
    bit_cnt = 0
    mosi_val = 0
    miso_val = 0
    word_start = 0
    prev_edge_idx = 0

    for idx in edges:
        idx = int(idx)
        t_tick = int(tick_starts[idx]) if tick_starts is not None else idx
        if cs is not None:
            # Check if CS was deasserted at ANY sample between previous SCLK edge and current edge
            # (fixes merging two separate SPI transactions when CS pulses high between SCLK edges)
            if bit_cnt > 0 and idx > prev_edge_idx:
                seg = cs[prev_edge_idx:idx + 1]
                cs_deasserted = np.any(seg == 1) if cs_active_low else np.any(seg == 0)
                if cs_deasserted:
                    bit_cnt = 0
            active = (cs[idx] == 0) if cs_active_low else (cs[idx] == 1)
            if not active:
                bit_cnt = 0
                prev_edge_idx = idx
                continue

        prev_edge_idx = idx
        if bit_cnt == 0:
            word_start = t_tick
            mosi_val = 0
            miso_val = 0

        b_mo = int(mosi[idx])
        b_mi = int(miso[idx]) if miso is not None else 0
        if msb_first:
            mosi_val = (mosi_val << 1) | b_mo
            miso_val = (miso_val << 1) | b_mi
        else:
            mosi_val |= (b_mo << bit_cnt)
            miso_val |= (b_mi << bit_cnt)

        bit_cnt += 1
        if bit_cnt == bits_per_word:
            a, b = ("A", "B") if neutral_data else ("MO", "MI")
            a_name, b_name = ("DATA A", "DATA B") if neutral_data else ("MOSI", "MISO")
            if data_a_is_miso and not neutral_data:
                a, b = b, a
                a_name, b_name = b_name, a_name
            lbl = f"{a}:{mosi_val:02X}" + (f" {b}:{miso_val:02X}" if miso is not None else "")
            items.append(
                DecodedItem(
                    protocol="SPI",
                    start_idx=word_start,
                    end_idx=t_tick,
                    label=lbl,
                    detail=f"{a_name}=0x{mosi_val:02X}" + (f", {b_name}=0x{miso_val:02X}" if miso is not None else ""),
                )
            )
            bit_cnt = 0
    return items


def decode_i2c(
    samples: np.ndarray,
    ch_scl: int,
    ch_sda: int,
    tick_starts: Optional[np.ndarray] = None,
) -> list[DecodedItem]:
    scl = extract_channel(samples, ch_scl)
    sda = extract_channel(samples, ch_sda)
    if scl.size < 2:
        return []

    changed = np.flatnonzero((np.diff(scl) != 0) | (np.diff(sda) != 0)) + 1
    items: list[DecodedItem] = []

    in_frame = False
    expect_addr = False
    bit_cnt = 0
    cur_byte = 0
    byte_start = 0

    for idx in changed:
        idx = int(idx)
        t_tick = int(tick_starts[idx]) if tick_starts is not None else idx
        scl_prev, scl_curr = int(scl[idx - 1]), int(scl[idx])
        sda_prev, sda_curr = int(sda[idx - 1]), int(sda[idx])

        if scl_prev == 1 and scl_curr == 1 and sda_prev == 1 and sda_curr == 0:
            lbl = "Sr" if in_frame else "S"
            items.append(DecodedItem("I2C", t_tick, t_tick, lbl, "RESTART" if in_frame else "START"))
            in_frame = True
            expect_addr = True
            bit_cnt = 0
            cur_byte = 0
            continue

        if scl_prev == 1 and scl_curr == 1 and sda_prev == 0 and sda_curr == 1:
            items.append(DecodedItem("I2C", t_tick, t_tick, "P", "STOP"))
            in_frame = False
            expect_addr = False
            bit_cnt = 0
            continue

        if in_frame and scl_prev == 0 and scl_curr == 1:
            if bit_cnt < 8:
                if bit_cnt == 0:
                    byte_start = t_tick
                    cur_byte = 0
                cur_byte = (cur_byte << 1) | sda_curr
                bit_cnt += 1
            else:
                ack_str = "ACK" if sda_curr == 0 else "NACK"
                if expect_addr:
                    addr7 = (cur_byte >> 1) & 0x7F
                    rw = "R" if (cur_byte & 1) else "W"
                    items.append(
                        DecodedItem(
                            "I2C",
                            byte_start,
                            t_tick,
                            f"0x{addr7:02X}:{rw} {ack_str}",
                            f"Addr=0x{addr7:02X} ({rw}) {ack_str}",
                            is_error=(sda_curr == 1),
                        )
                    )
                    expect_addr = False
                else:
                    items.append(
                        DecodedItem(
                            "I2C",
                            byte_start,
                            t_tick,
                            f"0x{cur_byte:02X} {ack_str}",
                            f"Data=0x{cur_byte:02X} {ack_str}",
                            is_error=(sda_curr == 1),
                        )
                    )
                bit_cnt = 0
    return items


def decode_manchester(
    samples: np.ndarray,
    ch: int,
    fs_hz: float,
    bitrate_hz: float = 0.0,
    convention: str = "ieee",
    bits_per_word: int = 8,
    msb_first: bool = True,
    tick_starts: Optional[np.ndarray] = None,
) -> tuple[list[DecodedItem], float]:
    """
    Manchester Line-Code Decoder (Raw + Native RLE).
    - convention='ieee'   : 0 = High->Low (falling), 1 = Low->High (rising)
    - convention='thomas' : 0 = Low->High (rising),  1 = High->Low (falling)
    - bitrate_hz <= 0     : auto-detect bitrate from bimodal (T_half / T_bit) edge intervals.
    Returns (decoded_items, effective_bitrate_hz).
    """
    bits = extract_channel(samples, ch)
    if bits.size < 4:
        return [], 0.0
    diff = np.diff(bits.astype(np.int8))
    edges = np.flatnonzero(diff != 0) + 1
    if edges.size < 4:
        return [], 0.0

    edge_ticks = tick_starts[edges].astype(np.float64) if tick_starts is not None else edges.astype(np.float64)
    edge_dirs = diff[edges - 1]  # +1 = rising, -1 = falling
    dts = np.diff(edge_ticks)

    if bitrate_hz > 0.0:
        t_half = fs_hz / (2.0 * bitrate_hz)
        eff_rate = float(bitrate_hz)
    else:
        valid = dts[dts >= 2.0]
        if valid.size < 2:
            return [], 0.0
        # Manchester edges cluster at 1*T_half and 2*T_half; estimate T_half from lower cluster
        p15 = float(np.percentile(valid, 15))
        short_cluster = valid[valid <= p15 * 1.45]
        t_half = float(np.median(short_cluster)) if short_cluster.size else p15
        if t_half <= 0.0:
            return [], 0.0
        eff_rate = fs_hz / (2.0 * t_half)

    t_bit = 2.0 * t_half
    ieee_mode = (convention.lower() != "thomas")

    # Decode mid-bit transitions:
    # Start synchronization on first 2*T_half gap (guaranteed mid-bit -> mid-bit!) if present
    start_k = 0
    for k in range(dts.size):
        if 1.45 * t_half <= dts[k] <= 2.6 * t_half:
            start_k = k + 1
            break

    decoded_bits: list[tuple[int, int]] = []  # (tick, bit_val)
    last_mid = edge_ticks[start_k]
    first_bit = (1 if edge_dirs[start_k] > 0 else 0) if ieee_mode else (0 if edge_dirs[start_k] > 0 else 1)
    decoded_bits.append((int(round(last_mid)), first_bit))

    for k in range(start_k + 1, edge_ticks.size):
        dt = edge_ticks[k] - last_mid
        if dt < 0.72 * t_bit:
            # Inter-bit boundary transition (~0.5 * T_bit) -> skip
            continue
        if dt > 1.45 * t_bit:
            # Idle gap between frames -> resync cleanly on this transition
            last_mid = edge_ticks[k]
            # Pad/flush partial byte boundary marker (-1)
            decoded_bits.append((-1, -1))
            b_val = (1 if edge_dirs[k] > 0 else 0) if ieee_mode else (0 if edge_dirs[k] > 0 else 1)
            decoded_bits.append((int(round(last_mid)), b_val))
            continue
        # Valid mid-bit transition (~1.0 * T_bit)
        last_mid = edge_ticks[k]
        b_val = (1 if edge_dirs[k] > 0 else 0) if ieee_mode else (0 if edge_dirs[k] > 0 else 1)
        decoded_bits.append((int(round(last_mid)), b_val))

    items: list[DecodedItem] = []
    cur_bits: list[tuple[int, int]] = []
    for tick, b_val in decoded_bits:
        if b_val < 0:
            cur_bits.clear()
            continue
        cur_bits.append((tick, b_val))
        if len(cur_bits) == bits_per_word:
            val = 0
            for idx_b, (_, bv) in enumerate(cur_bits):
                if msb_first:
                    val = (val << 1) | bv
                else:
                    val |= (bv << idx_b)
            t0 = max(0, int(round(cur_bits[0][0] - t_half)))
            t1 = int(round(cur_bits[-1][0] + t_half))
            ch_txt = chr(val) if 32 <= val <= 126 else "."
            lbl = f"0x{val:02X} '{ch_txt}'" if bits_per_word == 8 else f"0x{val:X}"
            items.append(
                DecodedItem(
                    protocol="MANCH",
                    start_idx=t0,
                    end_idx=t1,
                    label=lbl,
                    detail=f"Manchester({'IEEE' if ieee_mode else 'Thomas'}) Val=0x{val:02X} ({val:08b}) Rate={eff_rate/1e3:.1f} kbps",
                )
            )
            cur_bits.clear()

    return items, eff_rate


def decode_parallel(
    samples: np.ndarray,
    base_ch: int = 0,
    width: int = 8,
    ch_clk: Optional[int] = None,
    clk_rising: bool = True,
    tick_starts: Optional[np.ndarray] = None,
    total_ticks: Optional[int] = None,
) -> list[DecodedItem]:
    """
    Parallel Bus Decoder (4/8/16-bit unencoded digital bus, Raw + Native RLE).
    - If ch_clk is provided: latches bus value on every rising (or falling) edge of ch_clk.
    - If ch_clk is None    : emits every bus state change with exact start..end tick span.
    """
    if samples.size == 0:
        return []
    width = max(1, min(width, 16 - base_ch))
    mask = (1 << width) - 1
    bus = ((samples.astype(np.uint32) >> base_ch) & mask).astype(np.uint16)
    n_ticks = total_ticks if total_ticks is not None else int(samples.size)
    hex_digits = max(1, (width + 3) // 4)

    items: list[DecodedItem] = []
    if ch_clk is not None:
        clk = extract_channel(samples, ch_clk)
        diff = np.diff(clk.astype(np.int8))
        edges = (np.flatnonzero(diff == 1) + 1) if clk_rising else (np.flatnonzero(diff == -1) + 1)
        for k, idx in enumerate(edges):
            idx = int(idx)
            val = int(bus[idx])
            t0 = int(tick_starts[idx]) if tick_starts is not None else idx
            if k + 1 < edges.size:
                nxt = int(edges[k + 1])
                t1 = int(tick_starts[nxt]) if tick_starts is not None else nxt
            else:
                t1 = n_ticks
            ch_txt = f" '{chr(val)}'" if (width == 8 and 32 <= val <= 126) else ""
            items.append(
                DecodedItem(
                    protocol=f"PAR{width}",
                    start_idx=t0,
                    end_idx=max(t0 + 1, t1),
                    label=f"0x{val:0{hex_digits}X}{ch_txt}",
                    detail=f"CH{base_ch + width - 1}..CH{base_ch} = 0x{val:0{hex_digits}X} (0b{val:0{width}b}){ch_txt}",
                )
            )
    else:
        chg = np.flatnonzero(bus[1:] != bus[:-1]) + 1 if bus.size > 1 else np.array([], dtype=np.int64)
        starts = np.concatenate([np.array([0], dtype=np.int64), chg])
        for k in range(starts.size):
            idx = int(starts[k])
            val = int(bus[idx])
            t0 = int(tick_starts[idx]) if tick_starts is not None else idx
            if k + 1 < starts.size:
                nxt = int(starts[k + 1])
                t1 = int(tick_starts[nxt]) if tick_starts is not None else nxt
            else:
                t1 = n_ticks
            ch_txt = f" '{chr(val)}'" if (width == 8 and 32 <= val <= 126) else ""
            items.append(
                DecodedItem(
                    protocol=f"PAR{width}",
                    start_idx=t0,
                    end_idx=max(t0 + 1, t1),
                    label=f"0x{val:0{hex_digits}X}{ch_txt}",
                    detail=f"CH{base_ch + width - 1}..CH{base_ch} = 0x{val:0{hex_digits}X} (0b{val:0{width}b}){ch_txt}",
                )
            )
    return items


def export_vcd(
    filepath: str,
    samples: np.ndarray,
    fs_hz: float,
    channel_names: Optional[list[str]] = None,
    tick_starts: Optional[np.ndarray] = None,
    total_ticks: Optional[int] = None,
) -> None:
    """Export 16-channel Raw or RLE capture to standard IEEE 1364 VCD."""
    names = channel_names or [f"CH{i}" for i in range(16)]
    step_ps = max(1, int(round(1e12 / fs_hz)))
    syms = [chr(33 + i) for i in range(16)]

    with open(filepath, "w", encoding="ascii") as f:
        f.write("$date\n  ET4356 16-Channel Logic Analyzer\n$end\n")
        f.write("$version\n  LA16 Host v1.2 (Raw + RLE)\n$end\n")
        f.write("$timescale 1ps $end\n")
        f.write("$scope module la16 $end\n")
        for i in range(16):
            clean = "".join(c if c.isalnum() or c == "_" else "_" for c in names[i]) or f"CH{i}"
            f.write(f"$var wire 1 {syms[i]} {clean} $end\n")
        f.write("$upscope $end\n")
        f.write("$enddefinitions $end\n")
        f.write("#0\n$dumpvars\n")
        prev = int(samples[0]) if samples.size else 0
        for i in range(16):
            f.write(f"{(prev >> i) & 1}{syms[i]}\n")
        f.write("$end\n")

        if samples.size > 1:
            changed = np.flatnonzero(samples[1:] != samples[:-1]) + 1
            for idx in changed:
                cur = int(samples[idx])
                diff = cur ^ prev
                t_tick = int(tick_starts[idx]) if tick_starts is not None else int(idx)
                f.write(f"#{t_tick * step_ps}\n")
                for i in range(16):
                    if (diff >> i) & 1:
                        f.write(f"{(cur >> i) & 1}{syms[i]}\n")
                prev = cur
        if samples.size >= 1:
            end_tick = total_ticks if total_ticks is not None else int(samples.size)
            f.write(f"#{end_tick * step_ps}\n")


def _fmt_sigrok_rate(fs_hz: float) -> str:
    hz = int(round(fs_hz))
    if hz >= 1_000_000 and hz % 1_000_000 == 0:
        return f"{hz // 1_000_000} MHz"
    if hz >= 1_000 and hz % 1_000 == 0:
        return f"{hz // 1_000} kHz"
    return f"{hz} Hz"


def export_sigrok_sr(
    filepath: str,
    samples: np.ndarray,
    fs_hz: float,
    channel_names: Optional[list[str]] = None,
    counts: Optional[np.ndarray] = None,
    max_expand_samples: int = 4_000_000,
) -> tuple[int, bool]:
    """
    Export 16-channel capture to native Sigrok / PulseView / PXView `.sr` session ZIP.
    Returns (written_sample_count, was_truncated).
    """
    names = channel_names or [f"CH{i}" for i in range(16)]
    truncated = False

    if counts is not None and counts.size == samples.size:
        total = int(np.sum(counts, dtype=np.uint64))
        if total > max_expand_samples:
            truncated = True
            cum = np.cumsum(counts, dtype=np.uint64)
            keep = int(np.searchsorted(cum, max_expand_samples, side="right"))
            if keep < 1:
                raw = np.full(min(int(counts[0]), max_expand_samples), samples[0], dtype=np.uint16)
            else:
                raw = np.repeat(samples[:keep].astype(np.uint16), counts[:keep].astype(np.int64))
                rem = max_expand_samples - raw.size
                if rem > 0 and keep < samples.size:
                    raw = np.concatenate([raw, np.full(rem, samples[keep], dtype=np.uint16)])
        else:
            raw = np.repeat(samples.astype(np.uint16), counts.astype(np.int64))
    else:
        raw = np.asarray(samples, dtype=np.uint16)

    meta_lines = [
        "[global]",
        "sigrok version=0.5.2",
        "",
        "[device 1]",
        "capturefile=logic-1",
        "total probes=16",
        f"samplerate={_fmt_sigrok_rate(fs_hz)}",
        "total analog=0",
        "unitsize=2",
    ]
    for i in range(16):
        nm = (names[i] if i < len(names) else f"CH{i}").strip() or f"CH{i}"
        meta_lines.append(f"probe{i + 1}={nm}")
    meta_text = "\n".join(meta_lines) + "\n"

    # Little-endian 2-byte/sample raw stream in logic-1-1
    payload = raw.astype("<u2", copy=False).tobytes()
    with zipfile.ZipFile(filepath, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("version", "2")
        zf.writestr("metadata", meta_text.encode("utf-8"))
        zf.writestr("logic-1-1", payload)

    return int(raw.size), truncated


def export_csv(
    filepath: str,
    samples: np.ndarray,
    fs_hz: float,
    channel_names: Optional[list[str]] = None,
    tick_starts: Optional[np.ndarray] = None,
    trig_tick: int = 0,
    ext_clk: bool = False,
) -> int:
    """
    Export transition-based CSV (`Time[s], CH0..CH15`) compatible with Saleae / sniffROM / Excel.
    Returns number of rows written.
    """
    names = channel_names or [f"CH{i}" for i in range(16)]
    if samples.size == 0:
        return 0
    if samples.size == 1:
        indices = np.array([0], dtype=np.int64)
    else:
        chg = np.flatnonzero(samples[1:] != samples[:-1]) + 1
        indices = np.concatenate([np.array([0], dtype=np.int64), chg])

    with open(filepath, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Cycle" if ext_clk else "Time[s]"] + [names[i] for i in range(16)])
        for idx in indices:
            t_tick = int(tick_starts[idx]) if tick_starts is not None else int(idx)
            cycle = t_tick - trig_tick
            position = cycle if ext_clk else f"{cycle / fs_hz:.12f}"
            val = int(samples[idx])
            w.writerow([position] + [((val >> i) & 1) for i in range(16)])
    return int(indices.size)


def save_session(
    filepath: str,
    res: CaptureResult,
    channel_names: Optional[list[str]] = None,
    channel_visible: Optional[list[bool]] = None,
    deskew_ns: Optional[list[float]] = None,
) -> None:
    """Save lossless CaptureResult + channel metadata to `.la16.npz`."""
    meta = {
        "version": "1.3",
        "sample_rate_hz": float(res.sample_rate_hz),
        "base_clk_mhz": int(res.base_clk_mhz),
        "sample_div": int(res.sample_div),
        "trig_offset": int(res.trig_offset),
        "crc16": int(res.crc16),
        "transfer_ms": float(res.transfer_ms),
        "is_rle": bool(res.is_rle),
        "ext_clk": bool(res.ext_clk),
        "channel_names": list(channel_names) if channel_names else [f"CH{i}" for i in range(16)],
        "channel_visible": list(channel_visible) if channel_visible else [True] * 16,
        "deskew_ns": list(deskew_ns) if deskew_ns else [0.0] * 16,
    }
    arrays = {
        "samples": np.asarray(res.samples, dtype=np.uint16),
        "meta_json": np.array(json.dumps(meta)),
    }
    if res.is_rle and res.counts is not None:
        arrays["counts"] = np.asarray(res.counts, dtype=np.uint16)
    if res.tick_starts is not None:
        arrays["tick_starts"] = np.asarray(res.tick_starts, dtype=np.uint64)
    np.savez_compressed(filepath, **arrays)


def load_session(filepath: str) -> tuple[CaptureResult, dict]:
    """Load `.la16.npz` session back into (CaptureResult, metadata_dict)."""
    with np.load(filepath, allow_pickle=False) as data:
        meta = json.loads(str(data["meta_json"].item()))
        samples = data["samples"].astype(np.uint16)
        counts = data["counts"].astype(np.uint16) if "counts" in data else None
        tick_starts = data["tick_starts"].astype(np.uint64) if "tick_starts" in data else None
        if meta.get("is_rle") and counts is not None and tick_starts is None:
            tick_starts = np.zeros(counts.size, dtype=np.uint64)
            if counts.size > 1:
                np.cumsum(counts[:-1], dtype=np.uint64, out=tick_starts[1:])
        res = CaptureResult(
            samples=samples,
            sample_rate_hz=float(meta["sample_rate_hz"]),
            base_clk_mhz=int(meta["base_clk_mhz"]),
            sample_div=int(meta["sample_div"]),
            trig_offset=int(meta["trig_offset"]),
            crc16=int(meta["crc16"]),
            transfer_ms=float(meta.get("transfer_ms", 0.0)),
            is_rle=bool(meta.get("is_rle", False)),
            ext_clk=bool(meta.get("ext_clk", False)),
            counts=counts,
            tick_starts=tick_starts,
        )
        return res, meta
