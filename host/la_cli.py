r"""
ET4356 16-Channel Logic Analyzer — Headless CLI & Automated HIL Test Runner (v1.3)
Inspired by PXView (--headless automation) & gusmanb/logicanalyzer (CLCapture).

Examples:
  # 1. Live self-test (Tang Nano 9K jumpers 56->25, 57->26) + export PulseView .sr:
  python d:\Documents\et4356\host\la_cli.py --port COM9 --rate 90 --rle --metrics --expect-freq 0:1.0:1.0 --expect-freq 1:15.0:1.0 --out-sr cal_test.sr

  # 2. Automated ESP32 16-CH HIL test (UART + SPI + I2C + 6-CH Skew):
  python d:\Documents\et4356\host\la_cli.py --port COM9 --preset esp32 --rate 90 --rle --decode uart,spi,i2c --skew --expect-uart "ET4356-LA16" --expect-i2c "0x50:W" --out-sr esp32_hil.sr --out-session esp32_hil.la16.npz

  # 3. Offline replay & decode from saved session (no hardware needed):
  python d:\Documents\et4356\host\la_cli.py --load esp32_hil.la16.npz --metrics --decode uart,spi,i2c --skew
"""
from __future__ import annotations

import argparse
import sys
from typing import Optional

from decoders import (
    decode_i2c,
    decode_spi,
    decode_uart,
    export_csv,
    export_sigrok_sr,
    export_vcd,
    load_session,
    save_session,
)
from metrics import measure_all_channels, measure_skew_table
from protocol import (
    EDGE_ANY,
    EDGE_FALL,
    EDGE_NONE,
    EDGE_RISE,
    CaptureResult,
    LogicAnalyzerClient,
)

ESP32_CHANNEL_NAMES = [
    "UART_TX", "SPI_SCLK", "SPI_MOSI", "SPI_CS",
    "I2C_SCL", "I2C_SDA", "SKEW_0", "SKEW_1",
    "SKEW_2", "SKEW_3", "SKEW_4", "SKEW_5",
    "CNT_0", "CNT_1", "CNT_2", "CNT_3",
]

TRIG_MAP = {
    "force": (True, EDGE_NONE),
    "rise": (False, EDGE_RISE),
    "fall": (False, EDGE_FALL),
    "any": (False, EDGE_ANY),
    "pattern": (False, EDGE_NONE),
}


def main() -> int:
    ap = argparse.ArgumentParser(description="ET4356 LA16 Headless CLI & Auto-HIL Tester")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="Serial port (e.g. COM9)")
    src.add_argument("--load", help="Load offline .la16.npz session instead of capturing")

    ap.add_argument("--baud", type=int, default=921600, help="UART baud rate (default 921600)")
    ap.add_argument("--rate", type=float, default=90.0, help="Target sample rate in MS/s (default 90)")
    ap.add_argument("--rle", action="store_true", help="Enable hardware RLE compression")
    ap.add_argument("--ext-clk", action="store_true", help="Enable External Clock State Mode (CH15 rising)")
    ap.add_argument("--ext-clock-hz", type=int, help="Known uniform CH15 clock rate in Hz for timed analysis and VCD/SR export")
    ap.add_argument("--depth", type=int, default=0, help="Total entries (0 = max: 16384 Raw / 8192 RLE)")
    ap.add_argument("--pre-pct", type=int, default=10, help="Pre-trigger percentage (0..90, default 10)")
    ap.add_argument("--trig", choices=list(TRIG_MAP.keys()), default="rise", help="Trigger mode")
    ap.add_argument("--trig-ch", type=int, default=0, help="Trigger channel (0..15)")
    ap.add_argument("--mask", default="0000", help="16-bit hex trigger pattern mask")
    ap.add_argument("--val", default="0000", help="16-bit hex trigger pattern value")
    ap.add_argument("--timeout", type=float, default=5.0, help="Trigger wait timeout in seconds")

    ap.add_argument("--preset", choices=["default", "esp32"], default="default", help="Channel & decoder preset")
    ap.add_argument("--metrics", action="store_true", help="Print active channel pulse metrics")
    ap.add_argument("--decode", default="", help="Comma-separated decoders to run: uart,spi,i2c")
    ap.add_argument("--uart-ch", type=int, default=0)
    ap.add_argument("--uart-baud", type=int, default=115200)
    ap.add_argument("--spi-sclk", type=int, default=1)
    ap.add_argument("--spi-mosi", type=int, default=2)
    ap.add_argument("--spi-miso", type=int, default=-1)
    ap.add_argument("--spi-cs", type=int, default=3)
    ap.add_argument("--spi-mode", type=int, default=0, choices=[0, 1, 2, 3])
    ap.add_argument("--i2c-scl", type=int, default=4)
    ap.add_argument("--i2c-sda", type=int, default=5)
    ap.add_argument("--skew", action="store_true", help="Compute 16-CH inter-channel skew table")
    ap.add_argument("--skew-ref", type=int, default=-1, help="Skew reference channel (default: 6 for esp32, 0 otherwise)")

    # Automated PASS/FAIL assertions (CI / HIL)
    ap.add_argument("--expect-freq", action="append", default=[], help="Assert CH frequency: ch:mhz:tol_pct (e.g. 0:1.0:1.0)")
    ap.add_argument("--expect-uart", default="", help="Assert decoded UART text contains this substring")
    ap.add_argument("--expect-spi", default="", help="Assert decoded SPI output contains this substring (e.g. A5)")
    ap.add_argument("--expect-i2c", default="", help="Assert decoded I2C frames contain this substring (e.g. 0x50:W)")

    # Exports
    ap.add_argument("--out-sr", default="", help="Export Sigrok / PulseView .sr file")
    ap.add_argument("--out-vcd", default="", help="Export IEEE 1364 .vcd file")
    ap.add_argument("--out-csv", default="", help="Export transition .csv file")
    ap.add_argument("--out-session", default="", help="Save lossless .la16.npz session")

    args = ap.parse_args()

    ch_names = list(ESP32_CHANNEL_NAMES) if args.preset == "esp32" else [f"CH{i}" for i in range(16)]
    deskew_ns = [0.0] * 16
    skew_ref = args.skew_ref if args.skew_ref >= 0 else (6 if args.preset == "esp32" else 0)

    # 1. Acquire or load capture
    if args.load:
        res, meta = load_session(args.load)
        if "channel_names" in meta:
            ch_names = list(meta["channel_names"])
        if "deskew_ns" in meta:
            deskew_ns = [float(x) for x in meta["deskew_ns"]]
        print(
            f"[LOAD] {args.load} | {'RLE' if res.is_rle else 'RAW'} "
            f"entries={res.samples.size} ticks={res.total_ticks}"
        )
    else:
        with LogicAnalyzerClient(args.port, baud=args.baud) as cli:
            info = cli.ping()
            print(
                f"[PING] {info.ident} v{info.fw_major}.{info.fw_minor} "
                f"BaseClk={info.base_clk_mhz} MHz RLE={info.has_rle} ExtClk={info.has_ext_clk}"
            )
            if args.rle and not info.has_rle:
                print("[ERROR] FPGA firmware does not support RLE", file=sys.stderr)
                return 2
            if args.ext_clk and not info.has_ext_clk:
                print("[ERROR] FPGA firmware does not support External Clock", file=sys.stderr)
                return 2

            div = max(0, int(round(info.base_clk_mhz / max(args.rate, 0.001))) - 1)
            depth = args.depth if args.depth > 0 else (8192 if args.rle else 16384)
            pre = min(int(depth * args.pre_pct // 100), int(depth * 0.9))
            force_trig, edge_mode = TRIG_MAP[args.trig]
            mask = int(args.mask, 16)
            val = int(args.val, 16)

            res = cli.capture_once(
                sample_div=div,
                total_entries=depth,
                pre_trig_entries=pre,
                rle_en=args.rle,
                ext_clk_en=args.ext_clk,
                force_trig=force_trig,
                edge_mode=edge_mode,
                trig_ch=args.trig_ch,
                trig_mask=mask,
                trig_val=val,
                wait_timeout_s=args.timeout,
            )
            mode_str = "RLE" if res.is_rle else "RAW"
            if res.ext_clk:
                mode_str += "+ExtClk"
            print(
                f"[CAPTURE] {mode_str} entries={res.samples.size} ticks={res.total_ticks} "
                f"xfer={res.transfer_ms:.0f} ms CRC16=0x{res.crc16:04X}"
            )

    failures = 0
    rate = res.sample_rate_hz
    dec_list = [d.strip().lower() for d in args.decode.split(",") if d.strip()]
    if res.ext_clk:
        rate = args.ext_clock_hz
        if rate is not None and not 1 <= rate <= res.base_clk_mhz * 1_000_000:
            ap.error("--ext-clock-hz must be within the base sampling clock range")
        if rate is None and (args.out_vcd or args.out_sr or args.metrics or args.expect_freq
                             or args.skew or args.expect_uart or "uart" in dec_list):
            ap.error("Time-based output requires a known uniform --ext-clock-hz. Use --out-csv for cycle indices.")
        print(f"[STATE] {res.total_ticks} CH15 cycles")
    else:
        if args.ext_clock_hz is not None:
            ap.error("--ext-clock-hz applies only to external clock captures")
        print(f"[TIMING] {rate / 1e6:.3f} MS/s, span={res.total_ticks * 1e6 / rate:.2f} us")

    # 2. Pulse metrics & frequency assertions
    if args.metrics or args.expect_freq:
        ms = measure_all_channels(res.samples, rate, tick_starts=res.tick_starts)
        print("\n--- Pulse Metrics (Active Channels) ---")
        for m in ms:
            if m.edge_count > 0:
                f_mhz = (m.freq_hz / 1e6) if m.freq_hz else 0.0
                duty = f"{m.duty_pct:.2f}%" if m.duty_pct is not None else "-"
                print(
                    f"  CH{m.ch:02d} ({ch_names[m.ch]:<8s}): edges={m.edge_count:<5d} "
                    f"freq={f_mhz:9.4f} MHz  duty={duty:<7s} "
                    f"Th={m.t_high_ns or 0:.1f} ns  Tl={m.t_low_ns or 0:.1f} ns"
                )
        for spec in args.expect_freq:
            ch_s, mhz_s, tol_s = spec.split(":")
            ch, exp_mhz, tol_pct = int(ch_s), float(mhz_s), float(tol_s)
            got_mhz = (ms[ch].freq_hz / 1e6) if ms[ch].freq_hz else 0.0
            err_pct = abs(got_mhz - exp_mhz) / max(exp_mhz, 1e-9) * 100.0
            if err_pct <= tol_pct:
                print(f"  [PASS] CH{ch} freq={got_mhz:.4f} MHz (exp {exp_mhz:.4f} MHz +/- {tol_pct}%)")
            else:
                print(f"  [FAIL] CH{ch} freq={got_mhz:.4f} MHz (exp {exp_mhz:.4f} MHz +/- {tol_pct}%)")
                failures += 1

    # 3. Protocol Decoders
    if args.expect_uart and "uart" not in dec_list:
        dec_list.append("uart")
    if args.expect_spi and "spi" not in dec_list:
        dec_list.append("spi")
    if args.expect_i2c and "i2c" not in dec_list:
        dec_list.append("i2c")

    if "uart" in dec_list:
        items = decode_uart(
            res.samples, args.uart_ch, rate,
            baud=args.uart_baud, tick_starts=res.tick_starts, total_ticks=res.total_ticks,
        )
        chars = []
        for it in items:
            # Label format: "0x41 'A'" or "0x0D"
            try:
                b = int(it.label.split()[0], 16)
                chars.append(chr(b) if 32 <= b <= 126 else f"\\x{b:02X}")
            except Exception:
                pass
        text = "".join(chars)
        print(f"\n--- UART Decode (CH{args.uart_ch}, {args.uart_baud} bps): {len(items)} bytes ---")
        print(f"  Text: {text!r}")
        if args.expect_uart:
            if args.expect_uart in text:
                print(f"  [PASS] UART contains {args.expect_uart!r}")
            else:
                print(f"  [FAIL] UART missing {args.expect_uart!r}")
                failures += 1

    if "spi" in dec_list:
        miso = args.spi_miso if args.spi_miso >= 0 else None
        cs = args.spi_cs if args.spi_cs >= 0 else None
        items = decode_spi(
            res.samples, args.spi_sclk, args.spi_mosi, miso, cs,
            cpol=(args.spi_mode >> 1) & 1, cpha=args.spi_mode & 1,
            tick_starts=res.tick_starts,
        )
        labels = [it.label for it in items]
        print(f"\n--- SPI Decode (SCLK=CH{args.spi_sclk}, MOSI=CH{args.spi_mosi}, Mode {args.spi_mode}): {len(items)} bytes ---")
        print(f"  Frames: {' '.join(labels[:32])}")
        if args.expect_spi:
            joined = " ".join(labels)
            if args.expect_spi in joined:
                print(f"  [PASS] SPI contains {args.expect_spi!r}")
            else:
                print(f"  [FAIL] SPI missing {args.expect_spi!r}")
                failures += 1

    if "i2c" in dec_list:
        items = decode_i2c(res.samples, args.i2c_scl, args.i2c_sda, tick_starts=res.tick_starts)
        labels = [it.label for it in items]
        print(f"\n--- I2C Decode (SCL=CH{args.i2c_scl}, SDA=CH{args.i2c_sda}): {len(items)} events ---")
        print(f"  Events: {' | '.join(labels[:32])}")
        if args.expect_i2c:
            joined = " | ".join(labels)
            if args.expect_i2c in joined:
                print(f"  [PASS] I2C contains {args.expect_i2c!r}")
            else:
                print(f"  [FAIL] I2C missing {args.expect_i2c!r}")
                failures += 1

    # 4. Inter-channel Skew
    if args.skew:
        rows = measure_skew_table(
            res.samples, rate, ref_ch=skew_ref, edge_type="rising",
            tick_starts=res.tick_starts, deskew_ns=deskew_ns,
        )
        print(f"\n--- 16-CH Skew Table (ref=CH{skew_ref} {ch_names[skew_ref]}) ---")
        for r in rows:
            if r.matched_edges > 0:
                print(
                    f"  CH{r.ch:02d} ({ch_names[r.ch]:<8s}): matched={r.matched_edges:<4d} "
                    f"mean={r.mean_skew_ns:+7.2f} ns  min={r.min_skew_ns:+7.2f}  "
                    f"max={r.max_skew_ns:+7.2f}  std={r.std_skew_ns:6.2f} ns"
                )

    # 5. Exports
    if args.out_sr:
        n_w, trunc = export_sigrok_sr(
            args.out_sr, res.samples, rate,
            channel_names=ch_names, counts=res.counts if res.is_rle else None,
        )
        print(f"[EXPORT] Sigrok .sr -> {args.out_sr} ({n_w:,} samples{', truncated' if trunc else ''})")
    if args.out_vcd:
        export_vcd(
            args.out_vcd, res.samples, rate,
            channel_names=ch_names, tick_starts=res.tick_starts, total_ticks=res.total_ticks,
        )
        print(f"[EXPORT] VCD -> {args.out_vcd}")
    if args.out_csv:
        nrows = export_csv(
            args.out_csv, res.samples, res.sample_rate_hz,
            channel_names=ch_names, tick_starts=res.tick_starts, trig_tick=res.trig_tick, ext_clk=res.ext_clk,
        )
        print(f"[EXPORT] CSV -> {args.out_csv} ({nrows:,} transition rows)")
    if args.out_session:
        save_session(args.out_session, res, channel_names=ch_names, deskew_ns=deskew_ns)
        print(f"[EXPORT] Session -> {args.out_session}")

    if failures > 0:
        print(f"\nHIL CLI RESULT: FAIL ({failures} assertion(s) failed)")
        return 1
    print("\nHIL CLI RESULT: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
