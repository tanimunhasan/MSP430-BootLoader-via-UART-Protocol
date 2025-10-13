#!/usr/bin/env python3
# MSP430 FR5xx/FR6xx UART-BSL flasher (TI-TXT; UART-only)
# - Auto-picks entry from TI-TXT @FFFE; else --run-addr; else first FRAM code segment
# - Ensures reset vector @FFFE is programmed (so power-cycle boots)
# - Verifies 0xFE00–0xFFFF via CRC_CHECK (device-side)
# - Burst packet writes by default (single write per PI frame)
# - Optional immediate run via LOAD_PC (no ACK expected)
# - Optional --reset to pulse DTR->RST after programming (default: no pin toggles)
#
# Example (auto entry from TI-TXT or fallback):
#   python flasher_script.py --port COM7 --baud 9600 --firmware firmware.txt \
#     --password-file password.txt --erase --progress --run \
#     --chunk 240 --byte-gap-us 0 --first-wait-ms 150
#
# If you know the entry (e.g., map shows 0x6532) and TI-TXT lacks @FFFE:
#   ... --run --run-addr 0x6532
#
# If you want a true hardware reset like BSL-Scripter (only if DTR->RST wired):
#   ... --reset

import argparse, re, time
from pathlib import Path
import serial

# ---- FRxx ROM BSL commands ----
CMD_RX_DATA_BLOCK  = 0x10
CMD_RX_PASSWORD    = 0x11
CMD_ERASE_SEGMENT  = 0x12
CMD_MASS_ERASE     = 0x15
CMD_CRC_CHECK      = 0x16
CMD_LOAD_PC        = 0x17
CMD_TX_DATA_BLOCK  = 0x18
CMD_TX_BSL_VERSION = 0x19

ACK_OK = 0x00

def crc16_ccitt(data: bytes, init=0xFFFF) -> int:
    crc = init
    for b in data:
        crc ^= (b << 8) & 0xFFFF
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc

# --------- TI-TXT helpers ----------
def parse_ti_txt(path: Path):
    segs, addr, buf = [], None, bytearray()
    for s in path.read_text(encoding="utf-8", errors="ignore").splitlines():
        s = s.strip()
        if not s: continue
        if s[0] == '@':
            if addr is not None and buf:
                segs.append((addr, bytes(buf))); buf = bytearray()
            addr = int(s[1:], 16)
        elif s[0] in 'qQ':
            break
        else:
            for tok in s.split():
                buf.append(int(tok, 16))
    if addr is not None and buf:
        segs.append((addr, bytes(buf)))
    segs.sort(key=lambda x: x[0])
    return segs

def get_reset_vector_from_segments(segs):
    """Return 16-bit entry from @FFFE if present (None if erased/absent)."""
    for base, data in segs:
        if base <= 0xFFFE <= base + len(data) - 2:
            off = 0xFFFE - base
            lo, hi = data[off], data[off + 1]
            if (lo, hi) == (0xFF, 0xFF):
                return None
            return lo | (hi << 8)
    return None

def first_code_entry(segs):
    """Fallback entry = first segment >= 0x4400 (FRAM code)."""
    cands = [b for (b, _) in segs if b >= 0x4400]
    return min(cands) if cands else None

def ensure_vector_segment(segs, entry):
    """Append @FFFE if nothing else writes it, using little-endian entry bytes."""
    covers = any(b <= 0xFFFE <= b + len(d) - 1 for (b, d) in segs)
    if covers:
        return segs
    vec = (0xFFFE, bytes((entry & 0xFF, (entry >> 8) & 0xFF)))
    out = list(segs) + [vec]
    out.sort(key=lambda x: x[0])
    print(f"Adding reset vector @FFFE = {entry & 0xFF:02X} {(entry >> 8) & 0xFF:02X}")
    return out

# --------- UART PI transport ----------
class FRxxBSL:
    def __init__(self, port, baud=9600, timeout=2.5, pre_ms=8, post_ms=12,
                 byte_gap_us=0, first_wait_ms=150):
        # post_ms >= ~1.2ms idle after response helps some ROMs
        self.pre  = pre_ms/1000.0
        self.post = max(post_ms, 2)/1000.0
        self.gap  = max(0, byte_gap_us)/1_000_000.0  # 0 => burst write
        self.first_wait = max(0, first_wait_ms)/1000.0
        self.ser = serial.Serial(
            port=port, baudrate=baud, bytesize=8,
            parity=serial.PARITY_EVEN, stopbits=1,
            timeout=timeout, write_timeout=timeout
        )

    # Optional: hardware reset pulse if user passes --reset
    def pulse_reset(self, active_ms=60, settle_ms=120, test_low=False):
        try:
            if hasattr(self.ser, "rts"):
                # Keep TEST deasserted unless explicitly asked
                self.ser.rts = bool(test_low)
            if hasattr(self.ser, "dtr"):
                # Most boards: DTR->RST (active-low). If inverted on your adapter, flip booleans.
                self.ser.dtr = True
                time.sleep(active_ms/1000.0)
                self.ser.dtr = False
            time.sleep(settle_ms/1000.0)
            if hasattr(self.ser, "rts"):
                self.ser.rts = False
            if hasattr(self.ser, "dtr"):
                self.ser.dtr = False
        except Exception:
            pass

    def _write_streamed(self, data: bytes):
        if self.gap == 0:
            self.ser.write(data); self.ser.flush(); return
        for x in data:
            self.ser.write(bytes([x])); self.ser.flush()
            time.sleep(self.gap)

    def _send_core(self, core: bytes, first=False):
        if first and self.first_wait:
            time.sleep(self.first_wait)
        if self.pre:
            time.sleep(self.pre)
        n = len(core)
        hdr = bytes([0x80, n & 0xFF, (n >> 8) & 0xFF])
        csum = crc16_ccitt(core)
        tail = bytes([csum & 0xFF, (csum >> 8) & 0xFF])
        self.ser.reset_input_buffer()
        self._write_streamed(hdr + core + tail)

    def _expect(self, timeout=None):
        old = self.ser.timeout
        if timeout is not None:
            self.ser.timeout = timeout
        try:
            b = self.ser.read(1)
            if not b:
                raise TimeoutError("No response from target")
            v = b[0]
            if v == ACK_OK:
                if self.post: time.sleep(self.post)
                return None
            if v == 0x80:
                nl = self.ser.read(1); nh = self.ser.read(1)
                if len(nl)!=1 or len(nh)!=1: raise TimeoutError("Short len")
                n = nl[0] | (nh[0] << 8)
                core = self.ser.read(n)
                if len(core)!=n: raise TimeoutError("Short core")
                ckl = self.ser.read(1); ckh = self.ser.read(1)
                if len(ckl)!=1 or len(ckh)!=1: raise TimeoutError("Short CRC")
                if (ckl[0] | (ckh[0] << 8)) != crc16_ccitt(core):
                    raise RuntimeError("Response CRC mismatch")
                if self.post: time.sleep(self.post)
                return core
            raise RuntimeError(f"Unexpected leading byte 0x{v:02X}")
        finally:
            if timeout is not None:
                self.ser.timeout = old

    # ---- BSL commands ----
    def send_password(self, pw32: bytes):
        if pw32 is None: return
        if len(pw32) != 32:
            raise ValueError("Password must be exactly 32 bytes")
        self._send_core(bytes([CMD_RX_PASSWORD]) + pw32, first=True)
        self._expect()

    def rx_data(self, addr: int, block: bytes):
        if not block: return
        if (addr & 1) or (len(block) & 1):
            raise ValueError("addr/len must be even")
        al, am, ah = addr & 0xFF, (addr >> 8) & 0xFF, (addr >> 16) & 0xFF
        ln, lh = len(block) & 0xFF, (len(block) >> 8) & 0xFF
        self._send_core(bytes([CMD_RX_DATA_BLOCK, al, am, ah, ln, lh]) + block)
        self._expect()

    def tx_data(self, addr: int, length: int) -> bytes | None:
        al, am, ah = addr & 0xFF, (addr >> 8) & 0xFF, (addr >> 16) & 0xFF
        ln, lh = length & 0xFF, (length >> 8) & 0xFF
        self._send_core(bytes([CMD_TX_DATA_BLOCK, al, am, ah, ln, lh]))
        try:
            return self._expect() or b""
        except RuntimeError:
            return None  # ROM may not support TX_DATA_BLOCK

    def crc_check(self, start: int, length: int) -> int | None:
        al, am, ah = start & 0xFF, (start >> 8) & 0xFF, (start >> 16) & 0xFF
        ln, lh = length & 0xFF, (length >> 8) & 0xFF
        self._send_core(bytes([CMD_CRC_CHECK, al, am, ah, ln, lh]))
        try:
            resp = self._expect()
        except RuntimeError:
            return None
        if resp is None or len(resp) != 2:
            return None
        return resp[0] | (resp[1] << 8)

    def mass_erase(self):
        self._send_core(bytes([CMD_MASS_ERASE]))
        self._expect(timeout=8.0)

    def load_pc(self, addr: int):
        # Many ROMs jump immediately and never ACK; do not wait for a response.
        al, am, ah = addr & 0xFF, (addr >> 8) & 0xFF, (addr >> 16) & 0xFF
        self.ser.reset_input_buffer()
        self._send_core(bytes([CMD_LOAD_PC, al, am, ah]))
        # no expect()

    def close(self):
        try:
            time.sleep(0.05)
            self.ser.close()
        except Exception:
            pass

# --------- main flow ----------
def read_password_file(p: Path) -> bytes:
    toks = [int(t, 16) for t in re.findall(r"[0-9A-Fa-f]{2}", p.read_text())]
    if len(toks) != 32:
        raise SystemExit("Password file must contain exactly 32 hex bytes.")
    return bytes(toks)

def main():
    ap = argparse.ArgumentParser(description="MSP430 FR5xx/FR6xx UART-BSL flasher (TI-TXT; UART-only)")
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=9600)
    ap.add_argument("--firmware", required=True, help="TI-TXT file")
    ap.add_argument("--password-file", help="32-byte hex file; if omitted uses FF×32 unless --no-password")
    ap.add_argument("--no-password", action="store_true", help="Do not send password (only if already unlocked)")
    ap.add_argument("--erase", action="store_true", help="Mass erase before write")
    ap.add_argument("--chunk", type=int, default=240, help="TX block size (even enforced via 0xFF padding)")
    ap.add_argument("--progress", action="store_true")
    ap.add_argument("--verify", action="store_true", help="Try TX_DATA_BLOCK readback (if supported)")
    ap.add_argument("--run", action="store_true", help="LOAD_PC after send to auto-run")
    ap.add_argument("--run-addr", type=lambda x: int(x,16), help="Override entry (hex), e.g., 0x6532")
    ap.add_argument("--pre-ms", type=int, default=8)
    ap.add_argument("--post-ms", type=int, default=12, help="≥~1.2ms post-ACK idle")
    ap.add_argument("--byte-gap-us", type=int, default=0, help="0=burst packet writes; >0 pace per byte")
    ap.add_argument("--first-wait-ms", type=int, default=150, help="Quiet time before first packet (software-invoked BSL)")
    ap.add_argument("--reset", action="store_true", help="Pulse DTR->RST after programming (TEST deasserted)")
    args = ap.parse_args()

    segs = parse_ti_txt(Path(args.firmware))

    if not segs:
        raise SystemExit("No segments parsed from TI-TXT.")

    # Determine entry (so we can auto-run and also guarantee vector exists)
    file_entry = get_reset_vector_from_segments(segs)
    # Priority: CLI override -> vector in file -> first FRAM code segment
    entry = args.run_addr or file_entry or first_code_entry(segs)

    if args.run and entry is None:
        raise SystemExit("Cannot infer entry — pass --run-addr 0xHHHH or include @FFFE in TI-TXT.")

    # Ensure we will program a reset vector so cold boot works
    if entry is not None:
        segs = ensure_vector_segment(segs, entry)

    total = sum(len(d) for _, d in segs)
    print(f"TOTAL payload = {total} bytes")
    print(f"Total payload depends initially = {total} 240 block per bytes")

    bsl = FRxxBSL(args.port, args.baud,
                  pre_ms=args.pre_ms, post_ms=args.post_ms,
                  byte_gap_us=args.byte_gap_us, first_wait_ms=args.first_wait_ms)
    try:
        # Password (recommended unless already unlocked)
        if not args.no_password:
            if args.password_file:
                pw = read_password_file(Path(args.password_file))
                print("Sending password (from file)…")
            else:
                pw = bytes([0xFF]*32)
                print("Sending password (FF×32)…")
            bsl.send_password(pw)

        if args.erase:
            print("Mass erase…")
            bsl.mass_erase()
            time.sleep(0.05)

        # Send all segments
        sent = 0
        t0 = time.perf_counter()
        for base, data in segs:
            off, L = 0, len(data)
            while off < L:
                n = min(args.chunk, L - off)
                if n & 1:
                    blk = bytearray(data[off:off+n]); blk.append(0xFF)
                    adv = n; blk = bytes(blk)
                else:
                    blk = data[off:off+n]
                    adv = n
                addr = base + off
                if args.progress:
                    head = " ".join(f"{b:02X}" for b in blk[:8])
                    print(f"W 0x{addr:06X} +{len(blk):<3} [{head}{' …' if len(blk)>8 else ''}]")
                bsl.rx_data(addr, blk)
                sent += adv
                off  += adv

        dt = max(time.perf_counter() - t0, 1e-6)
        print(f"Sent {sent} bytes in {dt:.2f}s ({(sent/1024.0)/dt:.2f} KB/s)")

        # Optional verify via TX_DATA_BLOCK (ROM may not support)
        if args.verify:
            code_segs = [(b, d) for (b, d) in segs if b >= 0x4400]
            if code_segs:
                b0, d0 = code_segs[0]
                want = bytes(d0[:16])
                got  = bsl.tx_data(b0, 16)
                if not got:
                    print("Verify: TX_DATA_BLOCK not supported by this ROM — skipping.")
                else:
                    ok = (got[:len(want)] == want)
                    print(f"Verify @0x{b0:04X}:",
                          "OK" if ok else f"Mismatch\n  want: {want.hex().upper()}\n  got:  {got.hex().upper()}")

        # Strong verify: CRC of top 512B (contains @FFFE)

        top_base, top_size = 0xFE00, 0x200
        top_image = bytearray([0xFF] * top_size)
        for base, data in segs:
            s = max(base, top_base)
            e = min(base + len(data), top_base + top_size)
            if e > s:
                top_image[s - top_base : e - top_base] = data[s - base : s - base + (e - s)]
        host_crc = crc16_ccitt(bytes(top_image))
        dev_crc  = bsl.crc_check(top_base, top_size)
        if dev_crc is None:
            print("Top-segment CRC: not supported by ROM — skipping.")
        else:
            print(f"Top-segment CRC host=0x{host_crc:04X} device=0x{dev_crc:04X} -> "
                  f"{'OK' if host_crc == dev_crc else 'MISMATCH'}")

        # Optional run
        if args.run and entry is not None:
            print(f"LOAD_PC to 0x{entry:04X}")
            bsl.load_pc(entry)
            if args.reset:
                # If you want Scripter-like behavior, allow an actual hardware reset
                bsl.pulse_reset(active_ms=60, settle_ms=120, test_low=False)

        print("Done.")
    finally:
        bsl.close()

if __name__ == "__main__":
    main()

#python flasher_script.py --port COM7 --baud 9600 --firmware firmware.txt --password-file password.txt --erase --progress --run --chunk 240 --byte-gap-us 0 --first-wait-ms 150
