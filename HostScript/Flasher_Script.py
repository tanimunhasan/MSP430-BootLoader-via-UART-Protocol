#!/usr/bin/env python3
# MSP430 FR5xx/FR6xx UART-BSL flasher (pure pyserial)
# Flow: PROBE (TX_BSL_VERSION) -> RX_PASSWORD -> (optional) TX_BSL_VERSION -> PRIME -> RX_DATA_BLOCK [...]
# UART PI frame: 0x80 NL NH <CORE> CKL CKH ; CRC-CCITT(0x1021)/0xFFFF over CORE ; 8-E-1

import argparse, re, time
from pathlib import Path
import serial
import serial.tools.list_ports

# ---- FRxx ROM BSL core commands ----
CMD_RX_DATA_BLOCK   = 0x10  # CORE: [10][AL][AM][AH][LENL][LENH] + data
CMD_RX_PASSWORD     = 0x11  # CORE: [11] + 32 password bytes (FFE0..FFFF)
CMD_MASS_ERASE      = 0x15
CMD_TX_BSL_VERSION  = 0x19

# ---- UART PI bytes ----
ACK_OK = 0x00
PI_ERRORS = {
    0x51: "PI header/format error",
    0x52: "PI checksum (CRC) error",
    0x53: "PI packet size zero",
    0x54: "PI packet too large",
    0x55: "PI unknown command/error",
    0x56: "PI out-of-sequence/baud error",
}

def crc16_ccitt(data: bytes, init=0xFFFF) -> int:
    crc = init
    for b in data:
        crc ^= (b << 8) & 0xFFFF
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc

# ---------------- Low-level UART PI wrapper ----------------
class FRxxBSL:
    def __init__(self, port="COM20", baud=9600, timeout=2.0,
                 pre_delay_ms=8, post_ack_ms=10, flush_on_send=False):
        self.pre_delay  = max(0, pre_delay_ms)  / 1000.0  # idle before every send (>=1.2 ms)
        self.post_ack   = max(0, post_ack_ms)   / 1000.0  # idle after every target reply (>=1.2 ms)
        self.flush_on_send = flush_on_send
        self.ser = serial.Serial(
            port=port, baudrate=baud,
            bytesize=8, parity=serial.PARITY_EVEN, stopbits=1,
            timeout=timeout, write_timeout=timeout,
            xonxoff=False, rtscts=False, dsrdtr=False
        )
        try: self.ser.break_condition = False
        except: pass

    def _send_core(self, core: bytes):
        # Some FTDI stacks prefer NOT flushing; make it optional.
        if self.flush_on_send:
            self.ser.reset_input_buffer()
        if self.pre_delay:
            time.sleep(self.pre_delay)
        nl, nh = len(core) & 0xFF, (len(core) >> 8) & 0xFF
        c = crc16_ccitt(core)
        pkt = bytes([0x80, nl, nh]) + core + bytes([c & 0xFF, (c >> 8) & 0xFF])
        self.ser.write(pkt)
        self.ser.flush()

    def _expect_ack_or_packet(self, timeout=None):
        old_to = self.ser.timeout
        if timeout is not None:
            self.ser.timeout = timeout
        try:
            t0 = time.time()
            while True:
                b = self.ser.read(1)
                if not b:
                    raise TimeoutError("No ACK/packet from target")
                v = b[0]
                if v == ACK_OK:
                    if self.post_ack: time.sleep(self.post_ack)
                    return None
                if v == 0x80:
                    NL = self.ser.read(1); NH = self.ser.read(1)
                    if len(NL)!=1 or len(NH)!=1: raise TimeoutError("Short length in response")
                    n = NL[0] | (NH[0] << 8)
                    core = self.ser.read(n)
                    if len(core)!=n: raise TimeoutError("Short core in response")
                    ckl = self.ser.read(1); ckh = self.ser.read(1)
                    if len(ckl)!=1 or len(ckh)!=1: raise TimeoutError("Short CRC in response")
                    if (ckl[0] | (ckh[0]<<8)) != crc16_ccitt(core):
                        raise RuntimeError("Response CRC mismatch")
                    if self.post_ack: time.sleep(self.post_ack)
                    return core
                if v in PI_ERRORS:
                    raise RuntimeError(f"PI error from target: 0x{v:02X} ({PI_ERRORS[v]})")
                if time.time() - t0 > (self.ser.timeout or 2.0):
                    raise TimeoutError(f"Timed out waiting ACK/packet (last byte 0x{v:02X})")
        finally:
            if timeout is not None:
                self.ser.timeout = old_to

    # ---------------- Core commands ----------------
    def rx_password(self, pw32: bytes):
        if len(pw32) != 32:
            raise ValueError("Password must be exactly 32 bytes (FFE0..FFFF).")
        self._send_core(bytes([CMD_RX_PASSWORD]) + pw32)
        self._expect_ack_or_packet()

    def tx_bsl_version(self) -> bytes:
        self._send_core(bytes([CMD_TX_BSL_VERSION]))
        core = self._expect_ack_or_packet()
        return core if core is not None else b""

    def mass_erase(self):
        self._send_core(bytes([CMD_MASS_ERASE]))
        self._expect_ack_or_packet(timeout=8.0)

    def rx_data_block(self, addr: int, data: bytes):
        """
        FR5xx/FR6xx ROM BSL RX_DATA_BLOCK core format:
            [0x10][AL][AM][AH][LENL][LENH] + data
        Address = 24-bit little-endian. LEN is little-endian length of 'data'.
        For flash writes, address and length must be even (word-aligned).
        """
        if not data:
            return
        if (addr & 1) or (len(data) & 1):
            raise ValueError("Address and data length must be even for flash writes")
        al =  addr        & 0xFF
        am = (addr >> 8)  & 0xFF
        ah = (addr >> 16) & 0xFF
        ln =  len(data)   & 0xFF
        lh = (len(data) >> 8) & 0xFF
        core = bytes([CMD_RX_DATA_BLOCK, al, am, ah, ln, lh]) + data
        self._send_core(core)
        self._expect_ack_or_packet()

    def prime(self):
        # harmless 1-byte write to RAM to "warm up" the link
        try:
            self.rx_data_block(0x1C00, b"\x00\x00")  # even length for word alignment
        except Exception:
            pass

    def close(self):
        try: self.ser.close()
        except: pass

# ---------------- TI-TXT helpers ----------------
def parse_ti_txt(path: Path):
    segs, addr, buf = [], None, bytearray()
    for line in path.read_text(encoding="utf-8", errors="ignore").splitlines():
        s = line.strip()
        if not s: continue
        sl = s.lower()
        if sl.startswith("@"):
            if addr is not None and buf:
                segs.append((addr, bytes(buf))); buf = bytearray()
            addr = int(s[1:], 16)
        elif sl.startswith("q"):
            break
        else:
            for tok in s.split():
                buf.append(int(tok, 16))
    if addr is not None and buf:
        segs.append((addr, bytes(buf)))
    return segs

def read_password_file(p: Path) -> bytes:
    toks = [int(t,16) for t in re.findall(r"[0-9A-Fa-f]{2}", p.read_text())]
    if len(toks) != 32:
        raise SystemExit("Password file must contain exactly 32 hex bytes.")
    return bytes(toks)

def ensure_port_exists(name: str) -> str:
    ports = [p.device for p in serial.tools.list_ports.comports()]
    if name not in ports:
        raise SystemExit(f"Port {name} not found. Available: {ports or '[]'}")
    return name

# ---------------- High-level flow ----------------
def program(
    port, baud, firmware: Path, pw: bytes,
    show_version=True,
    chunk=48,            # conservative default (keep even)
    inter_delay_ms=10,   # gap between blocks
    pre_delay_ms=8,      # idle before every send
    post_ack_ms=10,      # idle after every target reply
    first_delay_ms=30,   # extra settle before first flash write
    erase=False,
    retry_times=3,
    flush_on_send=False
):
    port = ensure_port_exists(port)
    bsl = FRxxBSL(port=port, baud=baud,
                  pre_delay_ms=pre_delay_ms, post_ack_ms=post_ack_ms,
                  flush_on_send=flush_on_send)
    try:
        # 0) PROBE (device may answer "locked"; we ignore result)
        try:
            _ = bsl.tx_bsl_version()
        except Exception:
            pass
        time.sleep(0.015)  # quiet time after probe

        # 1) Unlock
        bsl.rx_password(pw)
        print("Unlocked.")
        time.sleep(0.020)  # short air gap after unlock

        # 2) Optional version after unlock (tolerate silence)
        if show_version:
            try:
                core = bsl.tx_bsl_version()
                if core:
                    print("TX_BSL_VERSION:", core.hex().upper())
            except TimeoutError:
                print("Note: no reply to post-unlock version query, continuing...")

        # 3) Optional erase
        if erase:
            bsl.mass_erase()
            time.sleep(0.05)

        # 4) Prime + settle before first write
        bsl.prime()
        time.sleep(max(0, first_delay_ms)/1000.0)

        # 5) Program
        for base, data in parse_ti_txt(firmware):
            off = 0
            # enforce even alignment for flash
            if base & 1:
                raise SystemExit(f"TI-TXT segment base 0x{base:06X} is not word-aligned")
            while off < len(data):
                n = min(chunk, len(data) - off)
                # keep data length even
                if n & 1:
                    n -= 1
                if n == 0:
                    n = 2 if (off + 2) <= len(data) else len(data) - off
                addr = base + off
                block = data[off:off+n]

                tries = 0
                while True:
                    try:
                        bsl.rx_data_block(addr, block)
                        break
                    except RuntimeError as e:
                        msg = str(e)
                        if "0x51" in msg and tries < retry_times:
                            tries += 1
                            time.sleep(0.020 + 0.010*tries)  # backoff
                            if tries == 1 and n > 32:
                                n = 32
                                block = data[off:off+n]
                            print(f"Retry {tries} at 0x{addr:06X} len {n}: {msg}")
                            continue
                        print(f"FAILED at 0x{addr:06X} len {n}: {msg}")
                        raise
                off += n
                if inter_delay_ms:
                    time.sleep(inter_delay_ms/1000.0)

    finally:
        bsl.close()

# ---------------- CLI ----------------
def main():
    ap = argparse.ArgumentParser(description="Pure pyserial UART-BSL flasher for MSP430 FR5xx/FR6xx (e.g., FR5043)")
    ap.add_argument("--port", required=True, help="COM port, e.g. COM20")
    ap.add_argument("--baud", type=int, default=9600, help="Baud (keep 9600 if unsure)")
    ap.add_argument("--firmware", required=True, help="TI-TXT to program")
    ap.add_argument("--password-file", dest="password_file", default="password.txt",
                    help="File with 32-byte password (default: password.txt)")
    ap.add_argument("--no-version", action="store_true", help="Do not query TX_BSL_VERSION after unlock")
    ap.add_argument("--erase", action="store_true", help="MASS_ERASE before programming (optional)")
    ap.add_argument("--chunk", type=int, default=48, help="Max bytes per data packet (even)")
    ap.add_argument("--delay-ms", type=int, default=10, help="Inter-block delay (ms)")
    ap.add_argument("--pre-delay-ms", type=int, default=8, help="Delay before EVERY packet (ms)")
    ap.add_argument("--post-ack-ms", type=int, default=10, help="Delay AFTER each ACK/packet (ms)")
    ap.add_argument("--first-delay-ms", type=int, default=30, help="Extra pause before first flash write (ms)")
    ap.add_argument("--retries", type=int, default=3, help="Retries per block on PI=0x51")
    ap.add_argument("--flush", action="store_true", help="Enable input-buffer flush before each send")
    args = ap.parse_args()

    fw = Path(args.firmware)
    if not fw.exists():
        raise SystemExit(f"Firmware not found: {fw}")
    pw = read_password_file(Path(args.password_file))

    try:
        program(
            port=args.port, baud=args.baud,
            firmware=fw, pw=pw,
            show_version=not args.no_version,
            chunk=args.chunk, inter_delay_ms=args.delay_ms,
            pre_delay_ms=args.pre_delay_ms, post_ack_ms=args.post_ack_ms,
            first_delay_ms=args.first_delay_ms,
            erase=args.erase, retry_times=args.retries,
            flush_on_send=args.flush
        )
        print("Done.")
    except (RuntimeError, TimeoutError) as e:
        print("ERROR:", e)
        raise

if __name__ == "__main__":
    main()


# python flasher_script.py --port COM20 --firmware firmware.txt --password-file password.txt --no-version --chunk 32 --pre-delay-ms 10 --post-ack-ms 12 --delay-ms 10 --first-delay-ms 40 --flush


