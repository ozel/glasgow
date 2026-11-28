# Ref: Lattice GAL16V8 High Performance E2CMOS PLD
# Ref: https://github.com/ole00/afterburner (Afterburner GAL programmer)
# Accession: G00XXX
#
# This applet programs Lattice GAL16V8 (and compatible) devices using
# the proprietary Edit Mode serial protocol. An EXTERNAL power supply
# is required for the EDIT/VPP pin:
#   - 12 V for read operations (PES read, fuse read)
#   - 14.0–16.5 V for write/erase (chip-specific, determined by PES)
#
# The applet will prompt the operator to adjust VPP at each stage.

import math
import enum
import logging
import argparse

from amaranth import *
from amaranth.lib import io, cdc, wiring, stream
from amaranth.lib.wiring import In, Out

from glasgow.abstract import AbstractAssembly, GlasgowPin
from glasgow.applet import GlasgowAppletError, GlasgowAppletV2


# ---------------------------------------------------------------------------
# JEDEC (.jed) file parser
# ---------------------------------------------------------------------------

class JEDECFile:
    """Minimal JEDEC standard fuse-map parser."""

    def __init__(self):
        self.fuse_count = 0
        self.fuses = bytearray()       # one byte per fuse: 0 or 1
        self.fuse_default = 0
        self.checksum = None
        self.note = ""
        self.security = False

    @classmethod
    def parse(cls, text):
        jed = cls()
        if isinstance(text, bytes):
            text = text.decode("ascii", errors="replace")

        # Strip STX (0x02) … ETX (0x03) framing if present
        stx = text.find("\x02")
        etx = text.find("\x03")
        if stx >= 0 and etx > stx:
            text = text[stx + 1:etx]

        # Tokenise by '*' field terminator
        fields = text.replace("\r", "").replace("\n", " ").split("*")

        for field in fields:
            field = field.strip()
            if not field:
                continue

            tag = field[0].upper() if field else ""

            if tag == "N":
                jed.note += field[1:].strip() + " "

            elif tag == "Q" and len(field) > 1 and field[1].upper() == "F":
                jed.fuse_count = int(field[2:].strip())

            elif tag == "F":
                jed.fuse_default = int(field[1:].strip())

            elif tag == "G":
                jed.security = int(field[1:].strip()) == 1

            elif tag == "V":
                pass  # test vectors — skip (treated as comment per GALer)

            elif tag == "C":
                jed.checksum = int(field[1:].strip(), 16)

            elif tag == "L":
                # Fuse list: L<start_addr> <0|1>...
                parts = field[1:].split(None, 1)
                if len(parts) == 2:
                    start = int(parts[0])
                    bits = parts[1].replace(" ", "")
                    needed = start + len(bits)
                    if needed > len(jed.fuses):
                        jed.fuses.extend(
                            [jed.fuse_default] * (needed - len(jed.fuses))
                        )
                    for i, ch in enumerate(bits):
                        if ch in ("0", "1"):
                            jed.fuses[start + i] = int(ch)

        if jed.fuse_count > 0:
            if len(jed.fuses) < jed.fuse_count:
                jed.fuses.extend(
                    [jed.fuse_default] * (jed.fuse_count - len(jed.fuses))
                )
            jed.fuses = jed.fuses[:jed.fuse_count]
        elif len(jed.fuses) > 0:
            jed.fuse_count = len(jed.fuses)

        return jed

    def compute_checksum(self):
        """Compute the 16-bit JEDEC fuse-map checksum."""
        csum = 0
        for byte_idx in range(0, self.fuse_count, 8):
            byte_val = 0
            for bit in range(8):
                idx = byte_idx + bit
                if idx < self.fuse_count and self.fuses[idx]:
                    byte_val |= 1 << bit
            csum = (csum + byte_val) & 0xFFFF
        return csum


# ---------------------------------------------------------------------------
# GAL16V8 device parameters (from Afterburner galInfoList)
# ---------------------------------------------------------------------------

# Architecture Control Word (ACW) bit-reordering tables.
# These map the *shift-register bit position* → *fuse offset* relative to
# cfgbase (2048 for GAL16V8).  82 entries total.
#
# JEDEC fuse layout around cfgbase:
#   offsets 0–7:    XOR bits (fuses 2048–2055)
#   offsets 8–71:   UES (fuses 2056–2119) — NOT part of ACW
#   offsets 72–79:  AC1 bits (fuses 2120–2127)
#   offsets 80–143: PTD bits (fuses 2128–2191)
#   offset 144:     SYN (fuse 2192)
#   offset 145:     AC0 (fuse 2193)
#
# The shift register order differs between device types:
# Type 0x00 (original): XOR/AC1 split into two groups of 4, interleaved with PTD
# Type 0x1A (A/B/C/D): XOR/AC1 grouped at beginning and end, PTD packed in middle

# Original GAL16V8 (PES type byte == 0x00)
CFG_V8 = [
    80,81,82,83,84,85,86,87,88,89,90,91,92,93,94,95,
    96,97,98,99,100,101,102,103,104,105,106,107,108,109,110,111,
    0,1,2,3,
    145,
    72,73,74,75,76,77,78,79,
    144,
    4,5,6,7,
    112,113,114,115,116,117,118,119,120,121,122,123,124,125,126,127,
    128,129,130,131,132,133,134,135,136,137,138,139,140,141,142,143,
]

# GAL16V8A/B/C/D (PES type byte == 0x1A)
CFG_V8AB = [
    0,1,2,3,
    145,
    72,73,74,75,
    80,81,82,83,84,85,86,87,88,89,90,91,92,93,94,95,
    96,97,98,99,100,101,102,103,104,105,106,107,108,109,110,111,
    112,113,114,115,116,117,118,119,120,121,122,123,124,125,126,127,
    128,129,130,131,132,133,134,135,136,137,138,139,140,141,142,143,
    76,77,78,79,
    144,
    4,5,6,7,
]

# PES manufacturer bytes (pes[3])
LATTICE     = 0xA1
NATIONAL    = 0x8F
SGSTHOMSON  = 0x20

# GAL16V8 constants
# The AND array has 64 product terms × 32 input columns.
# The programmer addresses 32 "rows" (RA 0–31), each shifting 64 bits.
GAL16V8_FUSES    = 2194
GAL16V8_ROWS     = 32   # programming row addresses (= AND array input columns)
GAL16V8_COLS     = 64   # shift register bits per row (= product terms)
GAL16V8_UES_ROW  = 32
GAL16V8_UES_FUSE = 2056 # first UES fuse address (fuses 2056–2119)
GAL16V8_UES_BITS = 64
GAL16V8_PES_ROW  = 58
GAL16V8_PES_BYTES = 8
GAL16V8_CFG_ROW  = 60
GAL16V8_CFG_BITS = 82
GAL16V8_CFG_BASE = 2048
GAL16V8_ERASE_ROW     = 63  # erase fusemap + ACW + UES + security cell (NOT PES)
GAL16V8_ERASE_ALL_ROW = 62  # erase everything including PES
GAL16V8_SECURITY_ROW  = 61


def decode_pes(pes_bytes):
    """Decode Programmer Electronic Signature → (vpp_mv, prog_ms, erase_ms, info_str)."""

    if len(pes_bytes) < 8:
        return (15750, 80, 100, "unknown (short PES)")

    algo = pes_bytes[1] & 0x0F
    mfr  = pes_bytes[3]
    typ  = pes_bytes[2]  # 0x00 = original, 0x1A = A/B/C/D

    mfr_name = {
        LATTICE: "Lattice", NATIONAL: "National", SGSTHOMSON: "ST Micro",
    }.get(mfr, f"unknown(0x{mfr:02X})")

    is_3v3   = bool(pes_bytes[1] & 0x10)
    variant  = "GAL16V8" if typ == 0x00 else "GAL16V8A/B/D"

    erase_ms = 100

    if algo == 5:
        # Extended algorithm: VPP, prog, erase encoded in PES bits
        erase_raw = (pes_bytes[4] >> 2) & 7
        erase_ms  = (25 << erase_raw) // 2

        prog_raw  = (((pes_bytes[5] << 8) | pes_bytes[4]) >> 5) & 0x0F
        duration_table = [1, 2, 5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 200, 0, 0]
        prog_ms = duration_table[prog_raw] if prog_raw < 14 else 80

        vpp_raw = (pes_bytes[5] >> 1) & 0x1F
        vpp_mv  = (vpp_raw * 500) + 10000  # 0 → 10.0 V, 31 → 25.5 V

    else:
        # Standard algorithm codes 0–4 for GAL16V8/20V8
        # Note: code 0 timing is 100 ms per armory.com/Afterburner;
        # proggal.html (GALer) says 80 ms — we follow Afterburner.
        # Code 3: National Semi uses 15.00V instead of Lattice's 14.50V.
        algo_table = {
            0: (15750, 100),
            1: (15750,  80),
            2: (16500,  10),
            3: (15000 if mfr == NATIONAL else 14500, 40),
            4: (14000, 100),
        }
        vpp_mv, prog_ms = algo_table.get(algo, (15750, 80))
        erase_ms = 100

    info = (f"{mfr_name} {variant} algo={algo} "
            f"VPP={vpp_mv/1000:.2f}V prog={prog_ms}ms erase={erase_ms}ms"
            f"{' 3.3V' if is_3v3 else ' 5V'}")

    return (vpp_mv, prog_ms, erase_ms, info)


# ---------------------------------------------------------------------------
# Gateware
# ---------------------------------------------------------------------------

class _Command(enum.IntEnum):
    SET_ROW      = 0x01   # + 1 byte row (0–63)
    SET_PV       = 0x02   # + 1 byte (0 or 1)
    SHIFT_OUT    = 0x03   # + 1 byte count + ceil(count/8) data bytes (LSb first)
    SHIFT_IN     = 0x04   # + 1 byte count → returns ceil(count/8) bytes
    STROBE_US    = 0x05   # + 2 bytes LE (microseconds)
    STROBE_MS    = 0x06   # + 2 bytes LE (milliseconds)
    SEND_BIT     = 0x07   # + 1 byte bit value → clock one bit to SDIN
    NOP          = 0xFF


class MemoryGALComponent(wiring.Component):
    """FPGA-side command processor for GAL Edit Mode.

    Reads commands from :py:`i_stream` (host → FPGA) and writes responses
    to :py:`o_stream` (FPGA → host). Drives the GAL Edit Mode bus directly,
    handling SCLK and /STB timing.
    """

    i_stream: In(stream.Signature(8))
    o_stream: Out(stream.Signature(8))

    def __init__(self, ports, *, sclk_half_cyc, us_cyc):
        self._ports         = ports
        self._sclk_half_cyc = sclk_half_cyc
        self._us_cyc        = us_cyc

        super().__init__()

    def elaborate(self, platform):
        m = Module()
        p = self._ports

        # Bus signals driven by the FSM
        ra    = Signal(6)
        sdin  = Signal()
        sdout = Signal()
        sclk  = Signal()
        stb   = Signal(init=1)  # /STB active low, idle high
        pv    = Signal()

        # Row address outputs RA0–RA5
        m.submodules.ra0_buf = ra0_buf = io.Buffer("o", p.ra0)
        m.submodules.ra1_buf = ra1_buf = io.Buffer("o", p.ra1)
        m.submodules.ra2_buf = ra2_buf = io.Buffer("o", p.ra2)
        m.submodules.ra3_buf = ra3_buf = io.Buffer("o", p.ra3)
        m.submodules.ra4_buf = ra4_buf = io.Buffer("o", p.ra4)
        m.submodules.ra5_buf = ra5_buf = io.Buffer("o", p.ra5)
        m.d.comb += [
            ra0_buf.o.eq(ra[0]),
            ra1_buf.o.eq(ra[1]),
            ra2_buf.o.eq(ra[2]),
            ra3_buf.o.eq(ra[3]),
            ra4_buf.o.eq(ra[4]),
            ra5_buf.o.eq(ra[5]),
        ]

        # Serial clock output
        m.submodules.sclk_buf = sclk_buf = io.Buffer("o", p.sclk)
        m.d.comb += sclk_buf.o.eq(sclk)

        # Serial data output (host → GAL)
        m.submodules.sdin_buf = sdin_buf = io.Buffer("o", p.sdin)
        m.d.comb += sdin_buf.o.eq(sdin)

        # Serial data input (GAL → host) — synchronise to avoid metastability
        m.submodules.sdout_buf = sdout_buf = io.Buffer("i", p.sdout)
        m.submodules += cdc.FFSynchronizer(sdout_buf.i, sdout)

        # Strobe output (active low at the pin)
        m.submodules.stb_buf = stb_buf = io.Buffer("o", p.stb)
        m.d.comb += stb_buf.o.eq(stb)

        # Program / Verify select
        m.submodules.pv_buf = pv_buf = io.Buffer("o", p.pv)
        m.d.comb += pv_buf.o.eq(pv)

        sclk_half = self._sclk_half_cyc
        us_cyc    = self._us_cyc

        # Timer needs to hold max(sclk_half, us*65535, us*1000).
        max_timer = max(sclk_half + 1, us_cyc * 65536 + 1)
        timer  = Signal(range(max_timer))
        count  = Signal(8)

        # Shift-out / shift-in data buffer (up to 82 bits → 11 bytes)
        shift_reg = Signal(88)  # 11 × 8
        bit_idx   = Signal(range(89))
        byte_idx  = Signal(range(12))

        # Duration for strobe commands
        duration  = Signal(16)

        with m.FSM():
            # ----- main command dispatch -----
            with m.State("COMMAND"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    with m.Switch(self.i_stream.payload):
                        with m.Case(_Command.SET_ROW):
                            m.next = "SET-ROW-RECV"
                        with m.Case(_Command.SET_PV):
                            m.next = "SET-PV-RECV"
                        with m.Case(_Command.SEND_BIT):
                            m.next = "SEND-BIT-RECV"
                        with m.Case(_Command.SHIFT_OUT):
                            m.d.sync += byte_idx.eq(0)
                            m.next = "SHIFT-OUT-COUNT"
                        with m.Case(_Command.SHIFT_IN):
                            m.next = "SHIFT-IN-COUNT"
                        with m.Case(_Command.STROBE_US):
                            m.d.sync += byte_idx.eq(0)
                            m.d.sync += duration.eq(0)
                            m.next = "STROBE-DUR-RECV"
                        with m.Case(_Command.STROBE_MS):
                            m.d.sync += byte_idx.eq(0)
                            m.d.sync += duration.eq(0)
                            m.next = "STROBE-MS-DUR-RECV"
                        with m.Default():
                            pass  # ignore unknown / NOP

            # ----- SET_ROW -----
            with m.State("SET-ROW-RECV"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += ra.eq(self.i_stream.payload[:6])
                    m.next = "COMMAND"

            # ----- SET_PV -----
            with m.State("SET-PV-RECV"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += pv.eq(self.i_stream.payload[0])
                    m.next = "COMMAND"

            # ----- SEND_BIT -----
            with m.State("SEND-BIT-RECV"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += sdin.eq(self.i_stream.payload[0])
                    m.d.sync += timer.eq(sclk_half)
                    m.next = "SEND-BIT-SCLK-HIGH"

            with m.State("SEND-BIT-SCLK-HIGH"):
                m.d.sync += sclk.eq(1)
                with m.If(timer == 0):
                    m.d.sync += timer.eq(sclk_half)
                    m.next = "SEND-BIT-SCLK-LOW"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("SEND-BIT-SCLK-LOW"):
                m.d.sync += sclk.eq(0)
                with m.If(timer == 0):
                    m.next = "COMMAND"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            # ----- SHIFT_OUT -----
            with m.State("SHIFT-OUT-COUNT"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += count.eq(self.i_stream.payload)
                    m.d.sync += bit_idx.eq(0)
                    m.d.sync += byte_idx.eq(0)
                    m.d.sync += shift_reg.eq(0)
                    m.next = "SHIFT-OUT-DATA"

            with m.State("SHIFT-OUT-DATA"):
                nbytes = (count + 7) >> 3
                with m.If(byte_idx >= nbytes):
                    m.d.sync += bit_idx.eq(0)
                    m.next = "SHIFT-OUT-BIT"
                with m.Else():
                    m.d.comb += self.i_stream.ready.eq(1)
                    with m.If(self.i_stream.valid):
                        m.d.sync += shift_reg.word_select(byte_idx, 8).eq(self.i_stream.payload)
                        m.d.sync += byte_idx.eq(byte_idx + 1)

            with m.State("SHIFT-OUT-BIT"):
                with m.If(bit_idx >= count):
                    m.next = "COMMAND"
                with m.Else():
                    m.d.sync += sdin.eq(shift_reg.bit_select(bit_idx, 1))
                    m.d.sync += timer.eq(sclk_half)
                    m.next = "SHIFT-OUT-SCLK-HIGH"

            with m.State("SHIFT-OUT-SCLK-HIGH"):
                m.d.sync += sclk.eq(1)
                with m.If(timer == 0):
                    m.d.sync += timer.eq(sclk_half)
                    m.next = "SHIFT-OUT-SCLK-LOW"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("SHIFT-OUT-SCLK-LOW"):
                m.d.sync += sclk.eq(0)
                with m.If(timer == 0):
                    m.d.sync += bit_idx.eq(bit_idx + 1)
                    m.next = "SHIFT-OUT-BIT"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            # ----- SHIFT_IN -----
            with m.State("SHIFT-IN-COUNT"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += count.eq(self.i_stream.payload)
                    m.d.sync += bit_idx.eq(0)
                    m.d.sync += shift_reg.eq(0)
                    m.next = "SHIFT-IN-SAMPLE"

            # Sample SDOUT *before* the clock edge (like Afterburner's receiveBit)
            with m.State("SHIFT-IN-SAMPLE"):
                with m.If(bit_idx >= count):
                    m.d.sync += byte_idx.eq(0)
                    m.next = "SHIFT-IN-SEND"
                with m.Else():
                    m.d.sync += shift_reg.bit_select(bit_idx, 1).eq(sdout)
                    m.d.sync += timer.eq(sclk_half)
                    m.next = "SHIFT-IN-SCLK-HIGH"

            with m.State("SHIFT-IN-SCLK-HIGH"):
                m.d.sync += sclk.eq(1)
                with m.If(timer == 0):
                    m.d.sync += timer.eq(sclk_half)
                    m.next = "SHIFT-IN-SCLK-LOW"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("SHIFT-IN-SCLK-LOW"):
                m.d.sync += sclk.eq(0)
                with m.If(timer == 0):
                    m.d.sync += bit_idx.eq(bit_idx + 1)
                    m.next = "SHIFT-IN-SAMPLE"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("SHIFT-IN-SEND"):
                nbytes = (count + 7) >> 3
                with m.If(byte_idx >= nbytes):
                    m.next = "COMMAND"
                with m.Else():
                    m.d.comb += self.o_stream.valid.eq(1)
                    m.d.comb += self.o_stream.payload.eq(
                        shift_reg.word_select(byte_idx, 8))
                    with m.If(self.o_stream.ready):
                        m.d.sync += byte_idx.eq(byte_idx + 1)

            # ----- STROBE_US -----
            with m.State("STROBE-DUR-RECV"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += duration.word_select(byte_idx[:1], 8).eq(self.i_stream.payload)
                    m.d.sync += byte_idx.eq(byte_idx + 1)
                    with m.If(byte_idx == 1):
                        m.next = "STROBE-US-START"

            with m.State("STROBE-US-START"):
                m.d.sync += timer.eq(duration * us_cyc)
                m.d.sync += stb.eq(0)  # assert /STB low
                m.next = "STROBE-WAIT"

            # ----- STROBE_MS -----
            with m.State("STROBE-MS-DUR-RECV"):
                m.d.comb += self.i_stream.ready.eq(1)
                with m.If(self.i_stream.valid):
                    m.d.sync += duration.word_select(byte_idx[:1], 8).eq(self.i_stream.payload)
                    m.d.sync += byte_idx.eq(byte_idx + 1)
                    with m.If(byte_idx == 1):
                        m.next = "STROBE-MS-START"

            with m.State("STROBE-MS-START"):
                m.d.sync += stb.eq(0)
                m.d.sync += timer.eq(us_cyc * 1000)
                m.next = "STROBE-MS-LOOP"

            with m.State("STROBE-MS-LOOP"):
                with m.If(duration == 0):
                    m.d.sync += stb.eq(1)
                    m.next = "COMMAND"
                with m.Elif(timer == 0):
                    m.d.sync += duration.eq(duration - 1)
                    m.d.sync += timer.eq(us_cyc * 1000)
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            # ----- STROBE_US wait -----
            with m.State("STROBE-WAIT"):
                with m.If(timer == 0):
                    m.d.sync += stb.eq(1)
                    m.next = "COMMAND"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

        return m


# ---------------------------------------------------------------------------
# Host-side interface
# ---------------------------------------------------------------------------

class MemoryGALInterface:
    def __init__(self, logger: logging.Logger, assembly: AbstractAssembly, *,
                 ra0: GlasgowPin, ra1: GlasgowPin, ra2: GlasgowPin,
                 ra3: GlasgowPin, ra4: GlasgowPin, ra5: GlasgowPin,
                 sclk: GlasgowPin, sdin: GlasgowPin, sdout: GlasgowPin,
                 stb: GlasgowPin, pv: GlasgowPin,
                 sclk_freq: float):
        self._logger = logger
        self._level  = logging.DEBUG if self._logger.name == __name__ else logging.TRACE

        assembly.use_pulls({
            ra0: "low", ra1: "low", ra2: "low",
            ra3: "low", ra4: "low", ra5: "low",
            sclk: "low", sdin: "low",
            sdout: "low",
            pv:   "low",
            stb:  "high",  # /STB idles HIGH (matches gateware init=1)
        })
        ports = assembly.add_port_group(
            ra0=ra0, ra1=ra1, ra2=ra2, ra3=ra3, ra4=ra4, ra5=ra5,
            sclk=sclk, sdin=sdin, sdout=sdout, stb=stb, pv=pv)

        sys_clk_freq  = 1 / assembly.sys_clk_period
        sclk_half_cyc = math.ceil(sys_clk_freq / (2 * sclk_freq))
        us_cyc        = math.ceil(sys_clk_freq / 1e6)

        component = assembly.add_submodule(MemoryGALComponent(
            ports, sclk_half_cyc=sclk_half_cyc, us_cyc=us_cyc))
        self._pipe = assembly.add_inout_pipe(component.o_stream, component.i_stream)

    def _log(self, message, *args):
        self._logger.log(self._level, "GAL: " + message, *args)

    # -- Low-level primitives --

    async def set_row(self, row):
        self._log("set_row %d", row)
        await self._pipe.send(bytes([_Command.SET_ROW, row & 0x3F]))

    async def set_pv(self, value):
        self._log("set_pv %d", value)
        await self._pipe.send(bytes([_Command.SET_PV, 1 if value else 0]))

    async def send_bit(self, value):
        await self._pipe.send(bytes([_Command.SEND_BIT, 1 if value else 0]))

    async def shift_out(self, bits, count):
        """Shift *count* bits out to SDIN (LSb of bits[0] first)."""
        self._log("shift_out %d bits", count)
        nbytes = (count + 7) // 8
        data = [_Command.SHIFT_OUT, count]
        for i in range(nbytes):
            data.append((bits >> (i * 8)) & 0xFF)
        await self._pipe.send(bytes(data))

    async def shift_in(self, count):
        """Shift *count* bits in from SDOUT.  Returns an integer (LSb first)."""
        self._log("shift_in %d bits", count)
        nbytes = (count + 7) // 8
        await self._pipe.send(bytes([_Command.SHIFT_IN, count]))
        await self._pipe.flush()
        raw = await self._pipe.recv(nbytes)
        value = 0
        for i, b in enumerate(raw):
            value |= b << (i * 8)
        return value

    async def strobe_us(self, us):
        """Pulse /STB low for *us* microseconds."""
        self._log("strobe %d µs", us)
        await self._pipe.send(bytes([
            _Command.STROBE_US,
            us & 0xFF, (us >> 8) & 0xFF,
        ]))

    async def strobe_ms(self, ms):
        """Pulse /STB low for *ms* milliseconds."""
        self._log("strobe %d ms", ms)
        await self._pipe.send(bytes([
            _Command.STROBE_MS,
            ms & 0xFF, (ms >> 8) & 0xFF,
        ]))

    # -- GAL16V8 protocol operations --

    async def strobe_row(self, row):
        """Set row address and strobe (for read operations on GAL16V8)."""
        await self.set_row(row)
        await self.strobe_ms(2)

    async def read_pes(self):
        """Read the 8-byte Programmer Electronic Signature at row 58."""
        self._log("read PES")
        await self.strobe_row(GAL16V8_PES_ROW)
        raw = await self.shift_in(GAL16V8_PES_BYTES * 8)
        pes = []
        for i in range(GAL16V8_PES_BYTES):
            pes.append((raw >> (i * 8)) & 0xFF)
        return bytes(pes)

    async def read_fuse_rows(self):
        """Read the full fuse map and UES."""
        fuses = [0] * GAL16V8_FUSES

        for row in range(GAL16V8_ROWS):
            await self.strobe_row(row)
            row_bits = await self.shift_in(GAL16V8_COLS)
            for bit in range(GAL16V8_COLS):
                addr = GAL16V8_ROWS * bit + row
                fuses[addr] = (row_bits >> bit) & 1

        await self.strobe_row(GAL16V8_UES_ROW)
        ues_bits = await self.shift_in(GAL16V8_UES_BITS)
        for bit in range(GAL16V8_UES_BITS):
            fuses[GAL16V8_UES_FUSE + bit] = (ues_bits >> bit) & 1

        return fuses

    async def read_acw(self, pes_type):
        """Read the 82-bit Architecture Control Word at row 60."""
        await self.strobe_row(GAL16V8_CFG_ROW)
        raw = await self.shift_in(GAL16V8_CFG_BITS)

        cfg_map = CFG_V8AB if pes_type in (0x1A, 0x3A) else CFG_V8
        acw_fuses = [0] * 146
        for shift_pos in range(GAL16V8_CFG_BITS):
            offset = cfg_map[shift_pos]
            acw_fuses[offset] = (raw >> shift_pos) & 1
        return acw_fuses

    async def read_all(self, pes_type):
        """Read the entire device: fuse rows + UES + ACW."""
        fuses = await self.read_fuse_rows()

        # Only copy back the ACW offsets cfg_map populates — offsets 8..71 are
        # the UES area, already filled by read_fuse_rows, and must not be
        # clobbered by the zero-initialised acw_fuses gap.
        cfg_map = CFG_V8AB if pes_type in (0x1A, 0x3A) else CFG_V8
        acw_fuses = await self.read_acw(pes_type)
        for offset in cfg_map:
            addr = GAL16V8_CFG_BASE + offset
            if addr < GAL16V8_FUSES:
                fuses[addr] = acw_fuses[offset]

        return fuses

    async def erase(self, erase_ms):
        """Bulk-erase the fuse map, ACW, UES, and security cell (NOT PES)."""
        self._log("erase (fuse map + ACW + UES + security)")
        await self.set_pv(1)
        await self.set_row(GAL16V8_ERASE_ROW)
        await self.send_bit(1)
        await self.strobe_ms(erase_ms)
        await self.set_pv(0)

    async def erase_all(self, erase_ms):
        """Bulk-erase everything including PES."""
        self._log("erase all")
        await self.set_pv(1)
        await self.set_row(GAL16V8_ERASE_ALL_ROW)
        await self.send_bit(1)
        await self.strobe_ms(erase_ms)
        await self.set_pv(0)

    async def write_fuse_rows(self, fuses, prog_ms):
        """Write AND-array fuse rows (rows 0–31) from fuse list."""
        self._log("write fuse rows")
        await self.set_pv(1)

        for row in range(GAL16V8_ROWS):
            await self.set_row(row)
            row_bits = 0
            for bit in range(GAL16V8_COLS):
                addr = GAL16V8_ROWS * bit + row
                if addr < len(fuses) and fuses[addr]:
                    row_bits |= 1 << bit
            await self.shift_out(row_bits, GAL16V8_COLS)
            await self.strobe_ms(prog_ms)

        await self.set_pv(0)

    async def write_ues(self, fuses, prog_ms):
        """Write the 64-bit User Electronic Signature at row 32."""
        self._log("write UES")
        await self.set_pv(1)
        await self.set_row(GAL16V8_UES_ROW)

        ues_bits = 0
        for bit in range(GAL16V8_UES_BITS):
            addr = GAL16V8_UES_FUSE + bit
            if addr < len(fuses) and fuses[addr]:
                ues_bits |= 1 << bit
        await self.shift_out(ues_bits, GAL16V8_UES_BITS)
        await self.strobe_ms(prog_ms)
        await self.set_pv(0)

    async def write_acw(self, fuses, pes_type, prog_ms):
        """Write the 82-bit Architecture Control Word at row 60."""
        self._log("write ACW (config)")
        cfg_map = CFG_V8AB if pes_type in (0x1A, 0x3A) else CFG_V8

        await self.set_pv(1)
        await self.set_row(GAL16V8_CFG_ROW)

        acw_bits = 0
        for shift_pos in range(GAL16V8_CFG_BITS):
            offset = cfg_map[shift_pos]
            addr = GAL16V8_CFG_BASE + offset
            if addr < len(fuses) and fuses[addr]:
                acw_bits |= 1 << shift_pos
        await self.shift_out(acw_bits, GAL16V8_CFG_BITS)
        await self.strobe_ms(prog_ms)
        await self.set_pv(0)

    async def write_all(self, fuses, pes_type, prog_ms):
        """Write the entire fuse map: rows + UES + ACW."""
        await self.write_fuse_rows(fuses, prog_ms)
        await self.write_ues(fuses, prog_ms)
        await self.write_acw(fuses, pes_type, prog_ms)

    async def set_security(self, prog_ms):
        """Program the security bit (row 61) — prevents fuse readback."""
        self._log("set security bit")
        await self.set_pv(1)
        await self.set_row(GAL16V8_SECURITY_ROW)
        await self.send_bit(1)
        await self.strobe_ms(prog_ms)
        await self.set_pv(0)


# ---------------------------------------------------------------------------
# Glasgow applet
# ---------------------------------------------------------------------------

class MemoryGAL16V8Applet(GlasgowAppletV2):
    logger = logging.getLogger(__name__)
    help = "program Lattice GAL16V8 PLDs via Edit Mode"
    description = """
    Read, write, erase, and verify Lattice GAL16V8 (and compatible A/B/C/D
    variants) programmable logic devices using the proprietary Edit Mode
    serial programming protocol.

    Hardware required:
      - Glasgow revC (or compatible) with adapter board
      - 24-pin ZIF socket adapter (see glasgow_gal_adapter_wiring.md)
      - External variable power supply for VPP/EDIT (12–16.5 V)
      - Toggle switch for VCC power control on the adapter board

    Voltage sequencing (the applet prompts at each step):
      1. Insert GAL into ZIF socket (VCC switch OFF, VPP supply OFF)
      2. Flip VCC toggle switch ON
      3. Set VPP to 12.0 V for read operations
      4. Set VPP to 14.0–16.5 V for write/erase (chip-specific)
      5. Set VPP to 0 V when done
      6. Flip VCC toggle switch OFF
      7. Remove GAL from ZIF socket

    Adapter board pin mapping (active function in ZIF pin order)::

      Glasgow   ZIF   GAL16V8 DIP   Edit-Mode function
      -------   ---   -----------   ------------------
      A0         3       3          RA1 (row address bit 1)
      A1         4       4          RA2 (row address bit 2)
      A2         5       5          RA3 (row address bit 3)
      A3         6       6          RA4 (row address bit 4)
      A4         7       7          RA5 (row address bit 5)
      A5         8       8          SCLK (serial clock)
      A6         9       9          SDIN (serial data in)
      B2        16      12          SDOUT (serial data out)
      B4        22      18          RA0 (row address bit 0)
      B5        23      19          P/V (program/verify select)
      B7        15      11          /STB (strobe, active low)

    Non-signal connections on adapter board:
      ZIF 1,17-20: hardwired to GND (VIL)
      ZIF 2:       external VPP supply
      ZIF 10:      jumper to GND (16V8) or B6 GPIO (20V8/22V10)
      ZIF 12:      hardwired to GND
      ZIF 15:      optional 10k pull-up to VCC + 100k pull-down to GND
      ZIF 24:      +5V via toggle switch + decoupling caps

    Run with `-V 5.0` to power the I/O ports at 5 V (required for the GAL).
    """

    @classmethod
    def add_build_arguments(cls, parser, access):
        access.add_voltage_argument(parser)

        # Defaults match the adapter board wiring (see glasgow_gal_adapter_wiring.md).
        access.add_pins_argument(parser, "ra0",   default="B4", required=True)
        access.add_pins_argument(parser, "ra1",   default="A0", required=True)
        access.add_pins_argument(parser, "ra2",   default="A1", required=True)
        access.add_pins_argument(parser, "ra3",   default="A2", required=True)
        access.add_pins_argument(parser, "ra4",   default="A3", required=True)
        access.add_pins_argument(parser, "ra5",   default="A4", required=True)
        access.add_pins_argument(parser, "sclk",  default="A5", required=True)
        access.add_pins_argument(parser, "sdin",  default="A6", required=True)
        access.add_pins_argument(parser, "sdout", default="B2", required=True)
        access.add_pins_argument(parser, "stb",   default="B7", required=True)
        access.add_pins_argument(parser, "pv",    default="B5", required=True)

        parser.add_argument(
            "--sclk-freq", metavar="FREQ", type=float, default=0.25,
            help="set SCLK frequency to FREQ MHz (default: %(default)s)")

    def build(self, args):
        with self.assembly.add_applet(self):
            self.assembly.use_voltage(args.voltage)
            self.gal_iface = MemoryGALInterface(
                self.logger, self.assembly,
                ra0=args.ra0, ra1=args.ra1, ra2=args.ra2,
                ra3=args.ra3, ra4=args.ra4, ra5=args.ra5,
                sclk=args.sclk, sdin=args.sdin, sdout=args.sdout,
                stb=args.stb, pv=args.pv,
                sclk_freq=args.sclk_freq * 1e6)

    @classmethod
    def add_run_arguments(cls, parser):
        p_operation = parser.add_subparsers(
            dest="operation", metavar="OPERATION", required=True)

        p_operation.add_parser(
            "identify", help="read PES and display device info")

        p_read = p_operation.add_parser(
            "read", help="read full fuse map")
        p_read.add_argument(
            "-f", "--file", metavar="FILENAME", type=argparse.FileType("wt"),
            help="write JEDEC fuse map to FILENAME")

        p_write = p_operation.add_parser(
            "write", help="erase and program from JEDEC file")
        p_write.add_argument(
            "-f", "--file", metavar="FILENAME", type=argparse.FileType("rt"),
            required=True,
            help="read JEDEC fuse map from FILENAME")
        p_write.add_argument(
            "--no-verify", action="store_true", default=False,
            help="skip verification after programming")
        p_write.add_argument(
            "--no-erase", action="store_true", default=False,
            help="skip erase before programming (advanced)")
        p_write.add_argument(
            "--skip-identify", action="store_true", default=False,
            help="skip initial 12 V PES read; assume Lattice GAL16V8A/B/D "
                 "(VPP=14.50 V, prog=40 ms, erase=100 ms, type=0x1A) — "
                 "use for batch programming when device family is known")

        p_operation.add_parser(
            "erase", help="bulk-erase fuse map and UES")

        p_verify = p_operation.add_parser(
            "verify", help="verify device against JEDEC file")
        p_verify.add_argument(
            "-f", "--file", metavar="FILENAME", type=argparse.FileType("rt"),
            required=True,
            help="compare device with contents of FILENAME")

    async def _prompt_vpp(self, voltage_str, reason):
        """Prompt the operator to set the external VPP supply."""
        self.logger.info("=" * 60)
        self.logger.info("Set external VPP/EDIT supply to %s", voltage_str)
        self.logger.info("  Reason: %s", reason)
        self.logger.info("  Press ENTER when voltage is stable...")
        self.logger.info("=" * 60)
        input()

    async def _prompt_vcc_on(self):
        """Prompt the operator to switch VCC on via the adapter toggle."""
        self.logger.info("=" * 60)
        self.logger.info("Flip the VCC toggle switch ON (adapter board)")
        self.logger.info("  Ensure the GAL is seated correctly in the ZIF socket.")
        self.logger.info("  Ensure VPP/EDIT supply is OFF (0 V).")
        self.logger.info("  Press ENTER when ready...")
        self.logger.info("=" * 60)
        input()

    async def _prompt_vcc_off(self):
        """Prompt the operator to switch VCC off and remove VPP."""
        self.logger.info("=" * 60)
        self.logger.info("Set VPP/EDIT supply to 0 V, then flip VCC switch OFF")
        self.logger.info("  Safe to remove GAL from ZIF socket after switch is off.")
        self.logger.info("=" * 60)

    async def run(self, args):
        gal_iface = self.gal_iface

        if args.operation == "identify":
            await self._prompt_vcc_on()
            await self._prompt_vpp("12.0 V", "read Programmer Electronic Signature")

            pes = await gal_iface.read_pes()
            vpp_mv, prog_ms, erase_ms, info = decode_pes(pes)
            self.logger.info("PES raw: %s",
                             " ".join(f"{b:02X}" for b in pes))
            self.logger.info("Device:  %s", info)
            self.logger.info("Required VPP for programming: %.2f V",
                             vpp_mv / 1000)

            await self._prompt_vcc_off()

        elif args.operation == "read":
            await self._prompt_vcc_on()
            await self._prompt_vpp("12.0 V", "read fuse map")

            pes = await gal_iface.read_pes()
            vpp_mv, prog_ms, erase_ms, info = decode_pes(pes)
            pes_type = pes[2]
            self.logger.info("Device: %s", info)

            self.logger.info("reading fuse map...")
            fuses = await gal_iface.read_all(pes_type)

            if args.file:
                self._write_jedec(args.file, fuses, pes_type)
                self.logger.info("fuse map written to %s", args.file.name)
            else:
                self._print_fuses(fuses)

            await self._prompt_vcc_off()

        elif args.operation == "erase":
            await self._prompt_vcc_on()
            await self._prompt_vpp("12.0 V", "read PES to determine erase parameters")

            pes = await gal_iface.read_pes()
            vpp_mv, prog_ms, erase_ms, info = decode_pes(pes)
            self.logger.info("Device: %s", info)

            await self._prompt_vpp(
                f"{vpp_mv / 1000:.2f} V",
                "erase device")

            self.logger.info("erasing...")
            await gal_iface.erase(erase_ms)
            self.logger.info("erase complete")

            await self._prompt_vcc_off()

        elif args.operation == "verify":
            jed = JEDECFile.parse(args.file.read())
            self.logger.info("JEDEC: %d fuses loaded", jed.fuse_count)

            await self._prompt_vcc_on()
            await self._prompt_vpp("12.0 V", "read fuse map for verification")

            pes = await gal_iface.read_pes()
            vpp_mv, prog_ms, erase_ms, info = decode_pes(pes)
            pes_type = pes[2]
            self.logger.info("Device: %s", info)

            self.logger.info("reading fuse map for verification...")
            device_fuses = await gal_iface.read_all(pes_type)

            errors = 0
            for i in range(min(len(jed.fuses), len(device_fuses))):
                if jed.fuses[i] != device_fuses[i]:
                    errors += 1
                    if errors <= 20:
                        self.logger.warning(
                            "fuse %d: expected %d, got %d", i,
                            jed.fuses[i], device_fuses[i])

            if errors == 0:
                self.logger.info("verify PASS")
            else:
                raise GlasgowAppletError(
                    f"verify FAIL ({errors} fuses differ)")

            await self._prompt_vcc_off()

        elif args.operation == "write":
            jed = JEDECFile.parse(args.file.read())
            self.logger.info("JEDEC: %d fuses loaded", jed.fuse_count)

            if jed.checksum is not None:
                computed = jed.compute_checksum()
                if computed != jed.checksum:
                    raise GlasgowAppletError(
                        f"JEDEC checksum mismatch: file says "
                        f"0x{jed.checksum:04X}, computed 0x{computed:04X}")
                self.logger.info("JEDEC checksum OK (0x%04X)", computed)

            await self._prompt_vcc_on()

            if args.skip_identify:
                # Assume Lattice GAL16V8A/B/D (algo=3) — no 12 V step needed.
                vpp_mv, prog_ms, erase_ms = 14500, 40, 100
                pes_type = 0x1A
                self.logger.info(
                    "Device (assumed, --skip-identify): "
                    "Lattice GAL16V8A/B/D VPP=14.50V prog=40ms erase=100ms")
            else:
                await self._prompt_vpp("12.0 V",
                    "read PES to identify device and programming parameters")
                pes = await gal_iface.read_pes()
                vpp_mv, prog_ms, erase_ms, info = decode_pes(pes)
                pes_type = pes[2]
                self.logger.info("Device: %s", info)

            vpp_str = f"{vpp_mv / 1000:.2f} V"

            if not args.no_erase:
                await self._prompt_vpp(vpp_str,
                    "erase device before programming")
                self.logger.info("erasing...")
                await gal_iface.erase(erase_ms)
                self.logger.info("erase complete")
            else:
                await self._prompt_vpp(vpp_str, "program device")

            self.logger.info("programming fuse rows...")
            await gal_iface.write_all(
                list(jed.fuses), pes_type, prog_ms)
            self.logger.info("programming complete")

            if jed.security:
                self.logger.info("programming security bit...")
                await gal_iface.set_security(prog_ms)
                self.logger.info("security bit set")

            if not args.no_verify:
                await self._prompt_vpp("12.0 V",
                    "verify programmed fuse map")

                self.logger.info("verifying...")
                device_fuses = await gal_iface.read_all(pes_type)

                errors = 0
                for i in range(min(len(jed.fuses), len(device_fuses))):
                    if jed.fuses[i] != device_fuses[i]:
                        errors += 1

                if errors == 0:
                    self.logger.info("verify PASS")
                else:
                    raise GlasgowAppletError(
                        f"post-program verify FAIL ({errors} fuses differ)")
            else:
                self.logger.info("verification skipped")

            await self._prompt_vcc_off()

    def _print_fuses(self, fuses):
        """Print fuse map to stdout in a readable format."""
        print(f"Total fuses: {len(fuses)}")
        print()
        print("AND-array (rows 0–31, 64 columns each):")
        for row in range(GAL16V8_ROWS):
            bits = ""
            for col in range(GAL16V8_COLS):
                addr = GAL16V8_ROWS * col + row
                bits += str(fuses[addr]) if addr < len(fuses) else "?"
            print(f"  row {row:2d}: {bits}")

        print()
        print("UES (64 bits):")
        ues = ""
        for i in range(GAL16V8_UES_BITS):
            addr = GAL16V8_UES_FUSE + i
            ues += str(fuses[addr]) if addr < len(fuses) else "?"
        print(f"  {ues}")

        print()
        print("ACW/Config (fuses 2048–2193):")
        cfg = ""
        for i in range(GAL16V8_CFG_BASE, min(GAL16V8_FUSES, len(fuses))):
            cfg += str(fuses[i])
        print(f"  {cfg}")

    def _write_jedec(self, file, fuses, pes_type):
        """Write fuse map as a JEDEC file."""
        file.write("\x02\n")  # STX
        file.write(f"QF{len(fuses)}*\n")
        file.write("F0*\n")
        file.write(f"N Device: GAL16V8 (type 0x{pes_type:02X})*\n")

        for start in range(0, len(fuses), 64):
            end = min(start + 64, len(fuses))
            bits = "".join(str(fuses[i]) for i in range(start, end))
            file.write(f"L{start:04d} {bits}*\n")

        csum = 0
        for byte_idx in range(0, len(fuses), 8):
            byte_val = 0
            for bit in range(8):
                idx = byte_idx + bit
                if idx < len(fuses) and fuses[idx]:
                    byte_val |= 1 << bit
            csum = (csum + byte_val) & 0xFFFF
        file.write(f"C{csum:04X}*\n")

        file.write("\x03")  # ETX
