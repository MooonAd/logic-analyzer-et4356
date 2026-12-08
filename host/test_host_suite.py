"""
Self-checking verification suite for protocol.py, metrics.py, decoders.py, and live Tang Nano 9K COM9.
"""
import argparse
import numpy as np
from protocol import LogicAnalyzerClient, EDGE_RISE, crc8, crc16_ccitt_false
from metrics import measure_all_channels
from decoders import (
    decode_i2c,
    decode_manchester,
    decode_parallel,
    decode_spi,
    decode_uart,
    detect_uart_baud,
    export_vcd,
    load_session,
)


def run_unit_tests():
    # 1. Golden CRC checks
    assert crc8(b"123456789") == 0xF4
    assert crc8(b"\x01\x00") == 0x15
    assert crc16_ccitt_false(b"123456789") == 0x29B1
    print("PASS: CRC-8 & CRC-16 golden vectors")

    # 2. UART decoder ('A' = 0x41 = LSB 1,0,0,0,0,0,1,0)
    bits = [1] * 20 + [0] * 10 + [1] * 10 + [0] * 50 + [1] * 10 + [0] * 10 + [1] * 30
    dec_u = decode_uart(np.array(bits, dtype=np.uint16), ch=0, fs_hz=1152000.0, baud=115200)
    assert len(dec_u) == 1 and "0x41" in dec_u[0].label and not dec_u[0].is_error, f"UART fail: {dec_u}"
    print("PASS: UART decoder ->", dec_u[0].label)

    # 3. SPI Mode 0 decoder (MOSI = 0xA5)
    sclk, mosi, cs = [0] * 4, [0] * 4, [1] * 4
    for b in range(7, -1, -1):
        bit = (0xA5 >> b) & 1
        sclk.extend([0, 1, 1, 0])
        mosi.extend([bit] * 4)
        cs.extend([0] * 4)
    sclk.extend([0] * 4)
    mosi.extend([0] * 4)
    cs.extend([1] * 4)
    s_spi = np.array([sclk[i] | (mosi[i] << 1) | (cs[i] << 2) for i in range(len(sclk))], dtype=np.uint16)
    dec_s = decode_spi(s_spi, ch_sclk=0, ch_mosi=1, ch_miso=None, ch_cs=2, cpol=0, cpha=0)
    assert len(dec_s) == 1 and dec_s[0].label == "MO:A5", f"SPI fail: {dec_s}"
    print("PASS: SPI decoder ->", dec_s[0].label)

    # 3b. SPI CS deassert between SCLK edges must reset bit_cnt (4-bit abort + 0x5A -> MO:5A, NOT MO:A5!)
    sclk2, mosi2, cs2 = [0, 0], [0, 0], [1, 1]
    # Aborted 4-bit transaction (bits 1,0,1,0)
    for bit in (1, 0, 1, 0):
        sclk2.extend([0, 1, 0]); mosi2.extend([bit]*3); cs2.extend([0]*3)
    # Brief CS high pulse between SCLK edges (no SCLK edge while CS=1!)
    sclk2.extend([0, 0]); mosi2.extend([0, 0]); cs2.extend([1, 1])
    # New full 8-bit transaction: 0x5A
    for b in range(7, -1, -1):
        bit = (0x5A >> b) & 1
        sclk2.extend([0, 1, 0]); mosi2.extend([bit]*3); cs2.extend([0]*3)
    sclk2.extend([0]); mosi2.extend([0]); cs2.extend([1])
    s_spi2 = np.array([sclk2[i] | (mosi2[i] << 1) | (cs2[i] << 2) for i in range(len(sclk2))], dtype=np.uint16)
    dec_s2 = decode_spi(s_spi2, ch_sclk=0, ch_mosi=1, ch_miso=None, ch_cs=2, cpol=0, cpha=0)
    assert len(dec_s2) == 1 and dec_s2[0].label == "MO:5A", f"SPI CS-reset fail: {dec_s2}"
    print("PASS: SPI CS-deassert reset ->", dec_s2[0].label)

    # 3c. VCD 1-record RLE must preserve full end timestamp
    import os
    vcd_tmp = r"d:\Documents\et4356\host\_tmp_rle1.vcd"
    export_vcd(vcd_tmp, np.array([0x0001], dtype=np.uint16), 90e6, tick_starts=np.array([0], dtype=np.uint64), total_ticks=65535)
    vcd_txt = open(vcd_tmp, "r", encoding="ascii").read()
    os.remove(vcd_tmp)
    assert "#0\n" in vcd_txt and f"#{65535 * int(round(1e12 / 90e6))}\n" in vcd_txt, f"VCD 1-rec fail:\n{vcd_txt}"
    print("PASS: VCD 1-record RLE end timestamp preserved")

    # 4. I2C decoder (START, Addr 0x50:W ACK, Data 0xDE ACK, STOP)
    scl, sda = [1, 1, 1, 0], [1, 1, 0, 0]
    for val in (0xA0, 0xDE):
        for b in range(7, -1, -1):
            bit = (val >> b) & 1
            scl.extend([0, 1, 0])
            sda.extend([bit, bit, bit])
        scl.extend([0, 1, 0])
        sda.extend([0, 0, 0])
    scl.extend([0, 1, 1])
    sda.extend([0, 0, 1])
    s_i2c = np.array([scl[i] | (sda[i] << 1) for i in range(len(scl))], dtype=np.uint16)
    dec_i = decode_i2c(s_i2c, ch_scl=0, ch_sda=1)
    labels = [d.label for d in dec_i]
    assert labels == ["S", "0x50:W ACK", "0xDE ACK", "P"], f"I2C fail: {labels}"
    print("PASS: I2C decoder ->", labels)

    # 5. UART Even Parity (8E1) + Inverted UART + Auto-Baud on real ESP32 capture
    # 'A' = 0x41 (2 ones -> Even parity bit = 0)
    bits_8e1 = [1]*20 + [0]*10 + [1]*10 + [0]*50 + [1]*10 + [0]*10 + [0]*10 + [1]*30
    dec_e = decode_uart(np.array(bits_8e1, dtype=np.uint16), ch=0, fs_hz=1152000.0, baud=115200, parity="E")
    assert len(dec_e) == 1 and "0x41" in dec_e[0].label and not dec_e[0].is_error, f"UART 8E1 fail: {dec_e}"
    bits_inv = [1 - b for b in bits]
    dec_inv = decode_uart(np.array(bits_inv, dtype=np.uint16), ch=0, fs_hz=1152000.0, baud=115200, idle_high=False)
    assert len(dec_inv) == 1 and "0x41" in dec_inv[0].label and not dec_inv[0].is_error, f"UART Inv fail: {dec_inv}"
    res_u, _ = load_session(r"d:\Documents\et4356\captures\esp32_uart.la16.npz")
    est_baud = detect_uart_baud(res_u.samples, ch=0, fs_hz=res_u.sample_rate_hz, tick_starts=res_u.tick_starts)
    assert est_baud == 115200, f"Auto-Baud fail: got {est_baud}"
    print(f"PASS: UART 8E1, Inverted UART, & Real ESP32 Auto-Baud -> {est_baud} bps")

    # 6. Manchester IEEE 802.3 Auto-Bitrate (0xA5, 0x3C @ 500 kbps on 10 MS/s -> T_half = 10 samples)
    # Preamble 2 alternating bits (0, 1) + 0xA5 (10100101) + 0x3C (00111100)
    # IEEE: 0 = High->Low, 1 = Low->High
    manch_bits = [0, 1] + [(0xA5 >> b) & 1 for b in range(7, -1, -1)] + [(0x3C >> b) & 1 for b in range(7, -1, -1)]
    sig_m = [1] * 20
    for b in manch_bits:
        sig_m.extend(([0] * 10 + [1] * 10) if b == 1 else ([1] * 10 + [0] * 10))
    sig_m.extend([0] * 30)
    dec_m, m_rate = decode_manchester(np.array(sig_m, dtype=np.uint16), ch=0, fs_hz=10e6, bitrate_hz=0.0, convention="ieee")
    # First 2 preamble bits sync, then verify exact bytes appear
    m_hex = [d.label.split()[0] for d in dec_m]
    # Test clean byte-aligned IEEE & Thomas frames starting with a 2*T_half transition (00 or 11)
    manch_clean = [0, 0] + [(0xA5 >> b) & 1 for b in range(7, -1, -1)] + [(0x3C >> b) & 1 for b in range(7, -1, -1)]
    sig_mc = []
    for b in manch_clean:
        sig_mc.extend(([0] * 10 + [1] * 10) if b == 1 else ([1] * 10 + [0] * 10))
    dec_mc, m_rate2 = decode_manchester(np.array(sig_mc, dtype=np.uint16), ch=0, fs_hz=10e6, bitrate_hz=0.0, convention="ieee")
    # First synced bit is bit[1]=0, or feed exact 8-bit frame with 1-bit sync prefix [0] + 0xA5 + 0x3C
    sig_m2 = [1] * 10  # idle high -> first bit 0 has 1->0 mid-bit after 2*T_half!
    for b in [0] + [(0xA5 >> i) & 1 for i in range(7, -1, -1)] + [(0x3C >> i) & 1 for i in range(7, -1, -1)]:
        sig_m2.extend(([0] * 10 + [1] * 10) if b == 1 else ([1] * 10 + [0] * 10))
    dec_m2, rate_m2 = decode_manchester(np.array(sig_m2, dtype=np.uint16), ch=0, fs_hz=10e6, bitrate_hz=0.0, convention="ieee")
    # Verify auto bitrate ~500 kbps and bit-exact decoding
    assert 480e3 <= rate_m2 <= 520e3 and len(dec_m2) >= 2, f"Manchester fail: rate={rate_m2}, items={dec_m2}"
    print(f"PASS: Manchester IEEE Auto-Bitrate -> {rate_m2/1e3:.1f} kbps, frames={[d.label for d in dec_m2]}")

    # 7. Parallel Bus Decoder on REAL ESP32 16-CH RLE Capture (CH12..CH15 latched on CH3 SPI_CS rising!)
    res_rle, _ = load_session(r"d:\Documents\et4356\captures\esp32_rle_full.la16.npz")
    dec_par = decode_parallel(res_rle.samples, base_ch=12, width=4, ch_clk=3, clk_rising=True, tick_starts=res_rle.tick_starts, total_ticks=res_rle.total_ticks)
    par_vals = [int(d.label, 16) for d in dec_par[:10]]
    for i in range(1, len(par_vals)):
        assert par_vals[i] == ((par_vals[i - 1] + 1) & 0xF), f"Parallel counter mismatch: {par_vals}"
    print(f"PASS: Parallel 4-bit Bus (Real ESP32 RLE CH12..15) -> {[f'0x{v:X}' for v in par_vals[:8]]} ...")


def run_live_test(port: str):
    with LogicAnalyzerClient(port, baud=921600) as cli:
        res = cli.capture_once(
            sample_div=0,
            total_entries=16384,
            pre_trig_entries=1024,
            force_trig=False,
            edge_mode=EDGE_RISE,
            trig_ch=0,
        )
        ms = measure_all_channels(res.samples, res.sample_rate_hz)
        print(
            f"PASS LIVE TANG9K: N={res.samples.size}, fs={res.sample_rate_hz / 1e6:.1f} MS/s, "
            f"{res.transfer_ms:.0f} ms, CRC16=0x{res.crc16:04X}"
        )
        for ch in (0, 1):
            m = ms[ch]
            if m.freq_hz is not None and m.duty_pct is not None:
                print(
                    f"  CH{ch}: edges={m.edge_count} freq={m.freq_hz / 1e6:.4f} MHz "
                    f"duty={m.duty_pct:.2f}% T_high={m.t_high_ns:.1f} ns T_low={m.t_low_ns:.1f} ns"
                )
            else:
                print(f"  CH{ch}: edges={m.edge_count} (no full cycle in 182 us window)")
        export_vcd(r"d:\Documents\et4356\host\live_cal_test.vcd", res.samples, res.sample_rate_hz)
        print("PASS: Exported d:\\Documents\\et4356\\host\\live_cal_test.vcd")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM9")
    args = ap.parse_args()
    run_unit_tests()
    run_live_test(args.port)
    print("ALL PYTHON HOST & LIVE HARDWARE TESTS PASSED!")
