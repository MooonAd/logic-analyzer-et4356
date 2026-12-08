"""
ET4356 16-Channel Logic Analyzer — Serial Protocol Client (Docs/SPEC.md v1.2)
Supports Raw Mode (up to 16,384 samples), RLE Compression Mode (up to 8,192 records,
stored natively as run intervals without 1 GiB flat expansion), and External Clock State Mode.
"""
from __future__ import annotations

from dataclasses import dataclass
import binascii
import struct
import threading
import time
from typing import Optional
import numpy as np
import serial
from serial.tools import list_ports


CMD_PING      = 0x01
CMD_CONFIG    = 0x02
CMD_ARM       = 0x03
CMD_ABORT     = 0x04
CMD_STATUS    = 0x05
CMD_READ_DATA = 0x06

RSP_PING       = 0x81
RSP_CONFIG_ACK = 0x82
RSP_ARM_ACK    = 0x83
RSP_ABORT_ACK  = 0x84
RSP_STATUS     = 0x85
RSP_DATA       = 0x86
RSP_ERROR      = 0xFF

EDGE_NONE = 0
EDGE_RISE = 1
EDGE_FALL = 2
EDGE_ANY  = 3

STATE_NAMES = {
    0: "IDLE",
    1: "PREFILL",
    2: "ARMED",
    3: "POSTFILL",
    4: "DONE",
    5: "RLE_FLUSH",
}


def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if (c & 0x80) else (c << 1) & 0xFF
    return c


def crc16_ccitt_false(data: bytes) -> int:
    return binascii.crc_hqx(data, 0xFFFF)


@dataclass
class DeviceInfo:
    ident: str
    fw_major: int
    fw_minor: int
    base_clk_mhz: int
    feature_flags: int

    @property
    def has_rle(self) -> bool:
        return bool(self.feature_flags & 0x02)

    @property
    def has_ext_clk(self) -> bool:
        return bool(self.feature_flags & 0x08)


@dataclass
class CaptureStatus:
    state: int
    pll_locked: bool
    rle_en: bool
    triggered: bool
    captured_entries: int
    trig_offset: int

    @property
    def state_name(self) -> str:
        return STATE_NAMES.get(self.state, f"UNKNOWN({self.state})")


@dataclass
class CaptureResult:
    samples: np.ndarray                 # shape (N,), dtype uint16
    sample_rate_hz: float
    base_clk_mhz: int
    sample_div: int
    trig_offset: int                    # sample index (Raw) or record index (RLE)
    crc16: int
    transfer_ms: float
    is_rle: bool = False
    ext_clk: bool = False
    counts: Optional[np.ndarray] = None       # shape (N,), dtype uint16 when is_rle=True
    tick_starts: Optional[np.ndarray] = None  # shape (N,), dtype uint64 cumulative start tick

    @property
    def total_ticks(self) -> int:
        if self.is_rle and self.counts is not None:
            return int(np.sum(self.counts, dtype=np.uint64))
        return int(self.samples.size)

    @property
    def trig_tick(self) -> int:
        if self.is_rle and self.tick_starts is not None and self.trig_offset < self.tick_starts.size:
            return int(self.tick_starts[self.trig_offset])
        return int(self.trig_offset)

    def to_time_edges_us(
        self,
        ch: int,
        deskew_ns: float = 0.0,
        _base_times: Optional[tuple[np.ndarray, float]] = None,
    ) -> tuple[np.ndarray, np.ndarray]:
        """
        Return (x_axis, bit_vals) at every transition directly from Raw or RLE intervals.
        - Timing Mode (ext_clk=False): x_axis is time in microseconds relative to trigger.
        - State Mode  (ext_clk=True) : x_axis is external clock cycle index relative to trigger.
        """
        bits = ((self.samples >> ch) & 1).astype(np.uint8)
        n = bits.size
        if n == 0:
            return np.array([]), np.array([])
        scale = 1.0 if self.ext_clk else (1e6 / self.sample_rate_hz)
        shift = 0.0 if self.ext_clk else (deskew_ns * 1e-3)

        if _base_times is not None:
            base_start, base_end = _base_times
            t_start = base_start + shift if shift != 0.0 else base_start
            t_end = base_end + shift
        elif self.is_rle and self.tick_starts is not None and self.counts is not None:
            t_start = (self.tick_starts.astype(np.float64) - float(self.trig_tick)) * scale + shift
            t_end = (float(self.total_ticks) - float(self.trig_tick)) * scale + shift
        else:
            t_start = (np.arange(n, dtype=np.float64) - float(self.trig_offset)) * scale + shift
            t_end = (float(n) - float(self.trig_offset)) * scale + shift

        if n == 1:
            return np.array([t_start[0], t_end]), np.array([bits[0], bits[0]])

        changes = np.flatnonzero(bits[1:] != bits[:-1]) + 1
        xs = np.empty(2 + changes.size * 2, dtype=np.float64)
        ys = np.empty(2 + changes.size * 2, dtype=np.float64)
        xs[0] = t_start[0]
        ys[0] = bits[0]
        if changes.size:
            xs[1:-1:2] = t_start[changes]
            ys[1:-1:2] = bits[changes - 1]
            xs[2:-1:2] = t_start[changes]
            ys[2:-1:2] = bits[changes]
        xs[-1] = t_end
        ys[-1] = bits[-1]
        return xs, ys

    def sample_at_tick(self, ch: int, tick: int) -> int:
        if self.is_rle and self.tick_starts is not None:
            idx = int(np.searchsorted(self.tick_starts, tick, side="right")) - 1
            idx = max(0, min(idx, self.samples.size - 1))
            return int((self.samples[idx] >> ch) & 1)
        idx = max(0, min(int(tick), self.samples.size - 1))
        return int((self.samples[idx] >> ch) & 1)


def list_serial_ports() -> list[tuple[str, str]]:
    ports = []
    for p in list_ports.comports():
        ports.append((p.device, p.description or p.device))
    ports.sort(key=lambda x: (0 if "USB Serial" in x[1] or "FTDI" in x[1] else 1, x[0]))
    return ports


class LogicAnalyzerClient:
    def __init__(self, port: str, baud: int = 921600, timeout: float = 2.0):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self._ser: Optional[serial.Serial] = None
        self.info: Optional[DeviceInfo] = None

    def open(self) -> DeviceInfo:
        self.close()
        self._ser = serial.Serial(self.port, self.baud, timeout=self.timeout)
        self._ser.reset_input_buffer()
        self.info = self.ping()
        return self.info

    def close(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def __enter__(self) -> "LogicAnalyzerClient":
        self.open()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def _read_exact(self, n: int) -> bytes:
        assert self._ser is not None
        buf = bytearray()
        deadline = time.perf_counter() + max(self.timeout, 2.0)
        while len(buf) < n:
            chunk = self._ser.read(n - len(buf))
            if chunk:
                buf.extend(chunk)
            elif time.perf_counter() > deadline:
                raise TimeoutError(f"Serial read timeout ({len(buf)}/{n} bytes)")
        return bytes(buf)

    def _sync_header(self) -> None:
        assert self._ser is not None
        prev = 0
        deadline = time.perf_counter() + max(self.timeout, 2.0)
        while True:
            b = self._ser.read(1)
            if not b:
                if time.perf_counter() > deadline:
                    raise TimeoutError("Timeout waiting for 0xAA 0x55 sync header")
                continue
            val = b[0]
            if prev == 0xAA and val == 0x55:
                return
            prev = val

    def _send_short(self, cmd: int, payload: bytes = b"") -> tuple[int, bytes]:
        assert self._ser is not None
        body = bytes([cmd, len(payload)]) + payload
        frame = b"\xAA\x55" + body + bytes([crc8(body)])
        self._ser.reset_input_buffer()
        self._ser.write(frame)
        self._sync_header()
        hdr = self._read_exact(2)
        rsp, length = hdr[0], hdr[1]
        pay = self._read_exact(length) if length > 0 else b""
        rx_crc = self._read_exact(1)[0]
        calc = crc8(bytes([rsp, length]) + pay)
        if rx_crc != calc:
            raise ValueError(f"CRC-8 mismatch: got 0x{rx_crc:02X}, expected 0x{calc:02X}")
        if rsp == RSP_ERROR:
            orig_cmd = pay[0] if len(pay) >= 1 else 0
            err_code = pay[1] if len(pay) >= 2 else 0
            raise RuntimeError(f"FPGA RSP_ERROR on cmd 0x{orig_cmd:02X}: code 0x{err_code:02X}")
        return rsp, pay

    def ping(self) -> DeviceInfo:
        rsp, pay = self._send_short(CMD_PING)
        if rsp != RSP_PING or len(pay) != 8:
            raise RuntimeError(f"Unexpected PING reply: rsp=0x{rsp:02X} len={len(pay)}")
        ident = pay[:4].decode("ascii", errors="replace")
        fw_maj, fw_min, base_clk, feat = struct.unpack("<BBBB", pay[4:8])
        self.info = DeviceInfo(ident, fw_maj, fw_min, base_clk, feat)
        return self.info

    def abort(self) -> None:
        rsp, pay = self._send_short(CMD_ABORT)
        if rsp != RSP_ABORT_ACK or pay[0] != 0:
            raise RuntimeError(f"CMD_ABORT failed: rsp=0x{rsp:02X} code={pay}")

    def status(self) -> CaptureStatus:
        rsp, pay = self._send_short(CMD_STATUS)
        if rsp != RSP_STATUS or len(pay) != 6:
            raise RuntimeError(f"Unexpected STATUS reply: rsp=0x{rsp:02X}")
        st, flags, n_ent, t_off = struct.unpack("<BBHH", pay)
        return CaptureStatus(
            state=st,
            pll_locked=bool(flags & 0x01),
            rle_en=bool(flags & 0x02),
            triggered=bool(flags & 0x04),
            captured_entries=n_ent,
            trig_offset=t_off,
        )

    def configure(
        self,
        sample_div: int = 0,
        total_entries: int = 16384,
        pre_trig_entries: int = 1024,
        rle_en: bool = False,
        ext_clk_en: bool = False,
        force_trig: bool = True,
        edge_mode: int = EDGE_NONE,
        trig_ch: int = 0,
        trig_mask: int = 0,
        trig_val: int = 0,
    ) -> None:
        flags = (
            (1 if rle_en else 0)
            | ((1 if force_trig else 0) << 1)
            | ((edge_mode & 0x03) << 2)
            | ((1 if ext_clk_en else 0) << 7)
        )
        payload = struct.pack(
            "<HBBHHHHHB",
            sample_div & 0xFFFF,
            flags,
            trig_ch & 0x0F,
            trig_mask & 0xFFFF,
            trig_val & 0xFFFF,
            0,  # pw_thresh
            total_entries & 0xFFFF,
            pre_trig_entries & 0xFFFF,
            0,  # reserved
        )
        rsp, pay = self._send_short(CMD_CONFIG, payload)
        if rsp != RSP_CONFIG_ACK or pay[0] != 0:
            raise RuntimeError(f"CMD_CONFIG rejected: code=0x{pay[0]:02X}")

    def arm(self) -> None:
        rsp, pay = self._send_short(CMD_ARM)
        if rsp != RSP_ARM_ACK or pay[0] != 0:
            raise RuntimeError(f"CMD_ARM rejected: code=0x{pay[0]:02X}")

    def read_data(self) -> CaptureResult:
        assert self._ser is not None
        body = bytes([CMD_READ_DATA, 0x00])
        frame = b"\xAA\x55" + body + bytes([crc8(body)])
        self._ser.reset_input_buffer()
        t0 = time.perf_counter()
        self._ser.write(frame)
        self._sync_header()
        rsp = self._read_exact(1)[0]
        if rsp == RSP_ERROR:
            length = self._read_exact(1)[0]
            pay = self._read_exact(length)
            _ = self._read_exact(1)
            raise RuntimeError(f"CMD_READ_DATA error: code=0x{pay[1]:02X}")
        if rsp != RSP_DATA:
            raise RuntimeError(f"Expected RSP_DATA (0x86), got 0x{rsp:02X}")

        meta = self._read_exact(8)
        mode, meta_flags, n_ent, trig_off, s_div = struct.unpack("<BBHHH", meta)
        is_rle = (mode == 1)
        ext_clk = bool(meta_flags & 0x01)
        data_bytes = self._read_exact(n_ent * (4 if is_rle else 2))
        crc_bytes = self._read_exact(2)
        elapsed_ms = (time.perf_counter() - t0) * 1000.0

        rx_crc16 = struct.unpack("<H", crc_bytes)[0]
        calc_crc16 = crc16_ccitt_false(bytes([RSP_DATA]) + meta + data_bytes)
        if rx_crc16 != calc_crc16:
            raise ValueError(f"CRC-16 mismatch: got 0x{rx_crc16:04X}, expected 0x{calc_crc16:04X}")

        base_mhz = self.info.base_clk_mhz if self.info else 90
        fs_hz = (base_mhz * 1e6) / (s_div + 1)

        if is_rle:
            pairs = np.frombuffer(data_bytes, dtype="<u2").reshape(-1, 2)
            samples = pairs[:, 0].copy()
            counts = pairs[:, 1].copy()
            tick_starts = np.empty(n_ent, dtype=np.uint64)
            if n_ent > 0:
                tick_starts[0] = 0
                if n_ent > 1:
                    tick_starts[1:] = np.cumsum(counts[:-1], dtype=np.uint64)
            return CaptureResult(
                samples=samples,
                sample_rate_hz=fs_hz,
                base_clk_mhz=base_mhz,
                sample_div=s_div,
                trig_offset=trig_off,
                crc16=calc_crc16,
                transfer_ms=elapsed_ms,
                is_rle=True,
                ext_clk=ext_clk,
                counts=counts,
                tick_starts=tick_starts,
            )

        samples = np.frombuffer(data_bytes, dtype="<u2").copy()
        return CaptureResult(
            samples=samples,
            sample_rate_hz=fs_hz,
            base_clk_mhz=base_mhz,
            sample_div=s_div,
            trig_offset=trig_off,
            crc16=calc_crc16,
            transfer_ms=elapsed_ms,
            is_rle=False,
            ext_clk=ext_clk,
        )

    def capture_once(
        self,
        sample_div: int = 0,
        total_entries: int = 16384,
        pre_trig_entries: int = 1024,
        rle_en: bool = False,
        ext_clk_en: bool = False,
        force_trig: bool = True,
        edge_mode: int = EDGE_NONE,
        trig_ch: int = 0,
        trig_mask: int = 0,
        trig_val: int = 0,
        wait_timeout_s: float = 5.0,
        cancel_event: Optional[threading.Event] = None,
    ) -> CaptureResult:
        self.abort()
        self.configure(
            sample_div=sample_div,
            total_entries=total_entries,
            pre_trig_entries=pre_trig_entries,
            rle_en=rle_en,
            ext_clk_en=ext_clk_en,
            force_trig=force_trig,
            edge_mode=edge_mode,
            trig_ch=trig_ch,
            trig_mask=trig_mask,
            trig_val=trig_val,
        )
        self.arm()
        deadline = time.perf_counter() + wait_timeout_s
        while True:
            if cancel_event is not None and cancel_event.is_set():
                self.abort()
                raise RuntimeError("Capture aborted by user")
            st = self.status()
            if st.state == 4:  # DONE
                break
            if time.perf_counter() > deadline:
                self.abort()
                raise TimeoutError(f"Trigger wait timeout (last state: {st.state_name})")
            time.sleep(0.01)
        return self.read_data()
