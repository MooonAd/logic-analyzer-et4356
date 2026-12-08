"""Measure the same repetitive edge on all 16 inputs of the assembled analyzer."""
import argparse
import csv
from datetime import datetime
from pathlib import Path
import time

import numpy as np

from decoders import load_session, save_session
from protocol import EDGE_RISE, LogicAnalyzerClient


def rising_edges(capture, channel):
    bits = ((capture.samples >> channel) & 1).astype(np.int8)
    indices = np.flatnonzero(np.diff(bits) == 1) + 1
    if capture.is_rle:
        return capture.tick_starts[indices].astype(np.int64)
    return indices


def measure(capture, window):
    if capture.ext_clk:
        raise ValueError("Use the internal timing clock to measure skew in ns.")
    edges = [rising_edges(capture, ch) for ch in range(16)]
    # Exclude the capture boundaries. Require a unique partner for every interior edge.
    ref = edges[0]
    ref = ref[(ref > window) & (ref < capture.total_ticks - window)]
    if len(ref) < 3 or np.min(np.diff(ref)) <= 2 * window:
        raise ValueError("Need at least three separated CH0 rising edges. Adjust source period or capture length.")
    delays = []
    for ch, ticks in enumerate(edges):
        lo = np.searchsorted(ticks, ref - window)
        hi = np.searchsorted(ticks, ref + window, side="right")
        between = ticks[(ticks >= ref[0] - window) & (ticks <= ref[-1] + window)]
        if np.any(hi - lo != 1) or between.size != ref.size:
            raise ValueError(f"CH{ch}: missing, extra or out-of-window edges. Check common source and wiring.")
        delays.append((ticks[lo] - ref) * (1e9 / capture.sample_rate_hz))
    return delays


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port")
    src.add_argument("--load", nargs="+", type=Path)
    ap.add_argument("--out", type=Path, default=Path(__file__).resolve().parents[1] / "captures")
    ap.add_argument("--window", type=int, default=4, help="Maximum allowed separation in sample ticks")
    ap.add_argument("--captures", type=int, default=8)
    args = ap.parse_args()
    if args.window < 1 or args.captures < 1:
        ap.error("--window and --captures must be positive")
    out = args.out / datetime.now().strftime("skew16_%Y%m%d_%H%M%S_%f")
    runs = []
    if args.port:
        with LogicAnalyzerClient(args.port) as la:
            info = la.ping()
            print(info, flush=True)
            out.mkdir(parents=True)
            rle = False
            for number in range(args.captures):
                def capture():
                    return la.capture_once(sample_div=0, total_entries=2048 if rle else 16384,
                                           pre_trig_entries=128, rle_en=rle, edge_mode=EDGE_RISE,
                                           trig_ch=0, force_trig=False, wait_timeout_s=15)
                result = capture()
                if number == 0 and len(rising_edges(result, 0)) < 5:
                    save_session(str(out / "raw_preview.la16.npz"), result)
                    rle = True
                    result = capture()
                save_session(str(out / f"capture_{number:02}.la16.npz"), result)
                runs.append(measure(result, args.window))
                time.sleep(0.031 + 0.0037 * number)
    else:
        for file in args.load:
            result, _ = load_session(str(file))
            runs.append(measure(result, args.window))
        out.mkdir(parents=True)
    with (out / "skew.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["CH", "Reference", "Captures", "MatchedRisingEdges", "Mean_ns", "Min_ns", "Max_ns", "Std_ns"])
        for ch in range(16):
            offsets = np.concatenate([run[ch] for run in runs])
            writer.writerow([ch, 0, len(runs), len(offsets), offsets.mean(), offsets.min(), offsets.max(), offsets.std()])
    print(out / "skew.csv")


if __name__ == "__main__":
    main()
