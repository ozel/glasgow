#!/usr/bin/env python3
"""
gal16v8_decode.py — GAL16V8 JEDEC fuse-map → RTL decoder

Reads a JEDEC (.jed) file produced by a GAL16V8 programmer (e.g. the
Glasgow GAL applet or Afterburner), reconstructs the Boolean logic
equations, and produces:

  1. Human-readable sum-of-products equations
  2. A synthesisable Migen HDL module
  3. Per-output schemdraw logic schematics (PNG/SVG)

Usage:
    python gal16v8_decode.py  INPUT.jed  [--migen OUT.py] [--schem-dir DIR] [--svg]

Ref: Lattice GAL16V8 datasheet, Afterburner (ole00/afterburner)
"""

import os
import sys
import argparse
import textwrap

# ───────────────────────────────────────────────────────────────────────
# JEDEC parser (standalone, no dependency on the Glasgow applet)
# ───────────────────────────────────────────────────────────────────────

class JEDECFile:
    def __init__(self):
        self.fuse_count = 0
        self.fuses = bytearray()
        self.fuse_default = 0
        self.security = False
        self.note = ""
        self.xmit_checksum = None  # transmission checksum (after ETX)

    @classmethod
    def parse(cls, text):
        j = cls()
        if isinstance(text, bytes):
            text = text.decode("ascii", errors="replace")

        # Locate STX (0x02) … ETX (0x03) framing
        stx = text.find("\x02")
        etx = text.find("\x03")
        if stx >= 0 and etx > stx:
            # Transmission checksum: 4 hex chars after ETX (sum of all bytes STX..ETX)
            after_etx = text[etx+1:].strip()
            if len(after_etx) >= 4:
                try:
                    j.xmit_checksum = int(after_etx[:4], 16)
                except ValueError:
                    pass
            text = text[stx+1:etx]

        for field in text.replace("\r","").replace("\n"," ").split("*"):
            field = field.strip()
            if not field:
                continue
            tag = field[0].upper()
            if tag == "Q" and len(field)>1 and field[1].upper()=="F":
                j.fuse_count = int(field[2:].strip())
            elif tag == "F":
                j.fuse_default = int(field[1:].strip())
            elif tag == "G":
                j.security = int(field[1:].strip()) == 1
            elif tag == "N":
                j.note += field[1:].strip() + " "
            elif tag == "V":
                pass  # test vectors — skip (treated as comment per GALer)
            elif tag == "L":
                parts = field[1:].split(None, 1)
                if len(parts)==2:
                    start = int(parts[0])
                    bits = parts[1].replace(" ","")
                    needed = start + len(bits)
                    if needed > len(j.fuses):
                        j.fuses.extend([j.fuse_default]*(needed-len(j.fuses)))
                    for i,ch in enumerate(bits):
                        if ch in "01":
                            j.fuses[start+i] = int(ch)
        if j.fuse_count > 0:
            if len(j.fuses) < j.fuse_count:
                j.fuses.extend([j.fuse_default]*(j.fuse_count-len(j.fuses)))
            j.fuses = j.fuses[:j.fuse_count]
        else:
            j.fuse_count = len(j.fuses)
        return j


# ───────────────────────────────────────────────────────────────────────
# GAL16V8 architecture constants
# ───────────────────────────────────────────────────────────────────────

# The AND array has 64 product terms × 32 input columns (16 pins × true/complement).
# The programmer addresses 32 "rows" (RA 0–31), each transferring 64 bits.
# JEDEC fuse address = 32 × product_term_index + input_column
NUM_PTS        = 64     # product terms (8 OLMCs × 8 PTs each)
PT_WIDTH       = 32     # input columns per product term (16 signals × 2 polarities)
AND_FUSES      = 2048   # 64 × 32
TOTAL_FUSES    = 2194
NUM_OLMCS      = 8
PTS_PER_OLMC   = 8      # product terms per OLMC

# Output pin numbers for each OLMC index (0 = top of array = pin 19)
OLMC_PINS = [19, 18, 17, 16, 15, 14, 13, 12]

# JEDEC fuse map layout:
#   Fuses 0–2047:    AND array (64 PTs × 32 columns)
#   Fuses 2048–2055: XOR bits (8, one per OLMC)
#   Fuses 2056–2119: UES — User Electronic Signature (64 bits, NOT part of ACW)
#   Fuses 2120–2127: AC1 bits (8, one per OLMC)
#   Fuses 2128–2191: PTD — Product Term Disable bits (64, one per PT)
#   Fuse  2192:      AC0 (architecture control bit 0)
#   Fuse  2193:      SYN (synchronous/asynchronous mode select)

CFG_BASE       = 2048

# ACW fuse offsets (relative to CFG_BASE = 2048)
XOR_OFFSETS = list(range(0, 8))      # offsets 0–7 → fuses 2048–2055
# NOTE: offsets 8–71 are UES (fuses 2056–2119), NOT part of the ACW
AC1_OFFSETS = list(range(72, 80))    # offsets 72–79 → fuses 2120–2127
PTD_OFFSETS = list(range(80, 144))   # offsets 80–143 → fuses 2128–2191
SYN_OFFSET  = 144                    # fuse 2192
AC0_OFFSET  = 145                    # fuse 2193

# ── Column-to-pin mapping per mode ─────────────────────────────────
# Each entry: (pin_number, signal_name)
# Column pair (2*i, 2*i+1) → signal i, even col = TRUE, odd col = COMPLEMENT

# Mode 3 — Registered (SYN=0, AC0=1): pin 1=CLK, pin 11=/OE, not in array
COL_MAP_REGISTERED = [
    (2, "pin2"), (3, "pin3"), (4, "pin4"), (5, "pin5"),
    (6, "pin6"), (7, "pin7"), (8, "pin8"), (9, "pin9"),
    (12,"pin12_fb"), (13,"pin13_fb"), (14,"pin14_fb"), (15,"pin15_fb"),
    (16,"pin16_fb"), (17,"pin17_fb"), (18,"pin18_fb"), (19,"pin19_fb"),
]

# Mode 2 — Complex (SYN=1, AC0=1): pin 1 & 11 are inputs
# Pins 12 and 19 have no feedback path into the AND array in this mode.
COL_MAP_COMPLEX = [
    (1, "pin1"), (2, "pin2"), (3, "pin3"), (4, "pin4"),
    (5, "pin5"), (6, "pin6"), (7, "pin7"), (8, "pin8"),
    (9, "pin9"), (11,"pin11"),
    (13,"pin13_fb"), (14,"pin14_fb"), (15,"pin15_fb"),
    (16,"pin16_fb"), (17,"pin17_fb"), (18,"pin18_fb"),
]

# Mode 1 — Simple (SYN=1, AC0=0): same column mapping as complex
COL_MAP_SIMPLE = COL_MAP_COMPLEX


# ───────────────────────────────────────────────────────────────────────
# Fuse-map decoder
# ───────────────────────────────────────────────────────────────────────

class OLMCConfig:
    """Decoded configuration of one Output Logic Macro Cell."""
    def __init__(self, olmc_idx):
        self.idx      = olmc_idx
        self.pin      = OLMC_PINS[olmc_idx]
        self.xor      = 0     # 0=active-low, 1=active-high
        self.ac1      = 0     # meaning depends on mode
        self.mode_str = ""    # "registered", "combinational", "input", "tristate"
        self.products = []    # list of product-term expressions
        self.oe_expr  = None  # output-enable expression (complex mode)
        self.equation  = ""   # final human-readable equation


class GAL16V8Decoder:
    """Decode a GAL16V8 JEDEC fuse map into logic equations."""

    def __init__(self, fuses):
        assert len(fuses) >= TOTAL_FUSES, \
            f"Expected >= {TOTAL_FUSES} fuses, got {len(fuses)}"
        self.fuses = list(fuses)
        self._decode_acw()
        self._determine_mode()
        self._decode_olmcs()

    # ── ACW decode ──────────────────────────────────────────────────
    def _decode_acw(self):
        f = self.fuses
        self.syn  = f[CFG_BASE + SYN_OFFSET]
        self.ac0  = f[CFG_BASE + AC0_OFFSET]
        self.xor  = [f[CFG_BASE + o] for o in XOR_OFFSETS]   # per OLMC
        self.ac1  = [f[CFG_BASE + o] for o in AC1_OFFSETS]   # per OLMC
        self.ptd  = [f[CFG_BASE + o] for o in PTD_OFFSETS]   # 64 bits

    def _determine_mode(self):
        # Mode 3 — Registered: SYN=0, AC0=1
        if self.syn == 0 and self.ac0 == 1:
            self.mode = "registered"
            self.col_map = COL_MAP_REGISTERED
        # Mode 2 — Complex: SYN=1, AC0=1
        elif self.syn == 1 and self.ac0 == 1:
            self.mode = "complex"
            self.col_map = COL_MAP_COMPLEX
        # Mode 1 — Simple: SYN=1, AC0=0
        elif self.syn == 1 and self.ac0 == 0:
            self.mode = "simple"
            self.col_map = COL_MAP_SIMPLE
        else:
            # SYN=0, AC0=0 is not a valid defined mode
            self.mode = "unknown"
            self.col_map = COL_MAP_COMPLEX

    # ── Product-term decode ─────────────────────────────────────────
    def _get_fuse(self, pt, col):
        """Get AND-array fuse.  JEDEC addr = pt * PT_WIDTH + col."""
        return self.fuses[pt * PT_WIDTH + col]

    def _decode_product_term(self, pt_index):
        """
        Decode one product term into a list of literals.

        A fuse value of 0 means the literal IS connected (active).
        A fuse value of 1 means the literal is disconnected (blown).

        Returns:
          - None if the product term is disabled (all fuses blown → always true
            in AND logic, but PTD can override) or all fuses intact (always false,
            since true AND complement = 0).
          - A list of (signal_name, polarity) tuples where polarity is True for
            the true form and False for the complement.
          - The string "ONE" if the term is unconditionally true (all blown).
        """
        literals = []
        for sig_idx, (pin, name) in enumerate(self.col_map):
            col_true = sig_idx * 2
            col_comp = sig_idx * 2 + 1
            f_true = self._get_fuse(pt_index, col_true)
            f_comp = self._get_fuse(pt_index, col_comp)

            if f_true == 0 and f_comp == 0:
                # Both true and complement connected → always 0
                return None  # product term is always false
            elif f_true == 0 and f_comp == 1:
                literals.append((name, True))   # signal true form
            elif f_true == 1 and f_comp == 0:
                literals.append((name, False))  # signal complement
            # else: both blown → don't-care (signal not used in this term)

        if not literals:
            return "ONE"  # all blown → product term is always 1
        return literals

    # ── OLMC decode ─────────────────────────────────────────────────
    def _decode_olmcs(self):
        self.olmcs = []
        for oi in range(NUM_OLMCS):
            olmc = OLMCConfig(oi)
            olmc.xor = self.xor[oi]
            olmc.ac1 = self.ac1[oi]

            pt_base = oi * PTS_PER_OLMC
            pt_range = range(pt_base, pt_base + PTS_PER_OLMC)

            if self.mode == "registered":
                if olmc.ac1 == 1:
                    olmc.mode_str = "combinational"
                else:
                    olmc.mode_str = "registered"
                # All 8 PTs feed the OR gate
                for pt in pt_range:
                    if self.ptd[pt] == 1:  # PTD=1 (blown) means PT enabled
                        term = self._decode_product_term(pt)
                        if term is not None:
                            olmc.products.append(term)

            elif self.mode == "complex":
                olmc.mode_str = "tristate"
                # PT0 of each OLMC is the output-enable term
                oe_pt = pt_base
                oe_term = self._decode_product_term(oe_pt)
                olmc.oe_expr = oe_term
                # PTs 1–7 feed the OR gate
                for pt in range(pt_base + 1, pt_base + PTS_PER_OLMC):
                    if self.ptd[pt] == 1:
                        term = self._decode_product_term(pt)
                        if term is not None:
                            olmc.products.append(term)

            elif self.mode == "simple":
                # Pins 12 and 19 (olmc 7 and 0) behaviour depends on AC1
                if oi in (0, 7):
                    if olmc.ac1 == 1:
                        olmc.mode_str = "input"
                    else:
                        olmc.mode_str = "combinational"
                else:
                    olmc.mode_str = "combinational"
                # All 8 PTs feed the OR gate
                for pt in pt_range:
                    if self.ptd[pt] == 1:
                        term = self._decode_product_term(pt)
                        if term is not None:
                            olmc.products.append(term)

            self.olmcs.append(olmc)

        # ── Rename feedback signals to reflect their true source ───
        # Build a map: internal "_fb" name → meaningful display name
        self._fb_rename = {}
        olmc_by_pin = {o.pin: o for o in self.olmcs}
        for o in self.olmcs:
            fb_name = f"pin{o.pin}_fb"
            if self.mode == "registered":
                if o.mode_str == "registered":
                    # AND array sees the Q output of this OLMC's D-FF
                    self._fb_rename[fb_name] = f"pin{o.pin}.Q"
                else:
                    # Combinational OLMC in registered mode: feedback
                    # is the combinational output itself
                    self._fb_rename[fb_name] = f"pin{o.pin}"
            else:
                # Complex / simple: feedback from the I/O pin
                self._fb_rename[fb_name] = f"pin{o.pin}"

        # Apply renames to all decoded product terms and OE expressions
        for o in self.olmcs:
            o.products = [self._rename_term(t) for t in o.products]
            if o.oe_expr is not None:
                o.oe_expr = self._rename_term(o.oe_expr)
            o.equation = self._format_equation(o)

    def _rename_term(self, term):
        """Replace internal '_fb' signal names with readable names."""
        if term is None or term == "ONE":
            return term
        return [(self._fb_rename.get(name, name), pol) for name, pol in term]

    # ── Equation formatting ─────────────────────────────────────────
    @staticmethod
    def _format_literal(name, polarity):
        return name if polarity else f"!{name}"

    @classmethod
    def _format_term(cls, term):
        if term == "ONE":
            return "1"
        return " & ".join(cls._format_literal(n, p) for n, p in term)

    def _format_equation(self, olmc):
        pin = olmc.pin
        if olmc.mode_str == "input":
            return f"pin{pin} = INPUT"

        active_terms = [t for t in olmc.products if t is not None]
        if not active_terms:
            # No product terms → output is constant
            val = "0" if olmc.xor == 0 else "1"
            return f"pin{pin} = {val}  (no active terms)"

        or_expr = " | ".join(f"({self._format_term(t)})" for t in active_terms)

        if olmc.xor == 0:
            # Active-low: output = NOT(OR(terms))
            expr = f"!({or_expr})"
        else:
            # Active-high: output = OR(terms)
            expr = or_expr

        prefix = f"pin{pin}"
        if olmc.mode_str == "registered":
            prefix += ".D"  # D-input of the register
        suffix = ""
        if olmc.mode_str == "tristate" and olmc.oe_expr is not None:
            if olmc.oe_expr == "ONE":
                suffix = "  ; OE = always"
            elif olmc.oe_expr is not None:
                oe_str = self._format_term(olmc.oe_expr)
                suffix = f"  ; OE = {oe_str}"

        return f"{prefix} = {expr}{suffix}"

    # ── Public interface ────────────────────────────────────────────
    def summary(self):
        lines = []
        lines.append(f"GAL16V8 Mode: {self.mode.upper()} (SYN={self.syn}, AC0={self.ac0})")
        lines.append("")
        for olmc in self.olmcs:
            lines.append(f"  Pin {olmc.pin:2d}  [{olmc.mode_str:14s}]  "
                         f"XOR={olmc.xor}  AC1={olmc.ac1}")
            lines.append(f"           {olmc.equation}")
            lines.append("")
        return "\n".join(lines)

    def input_pins(self):
        """Return list of pin numbers that are pure inputs in current mode."""
        pins = []
        if self.mode == "registered":
            pins = [1, 2, 3, 4, 5, 6, 7, 8, 9, 11]
        elif self.mode in ("complex", "simple"):
            pins = [1, 2, 3, 4, 5, 6, 7, 8, 9, 11]
        # Add OLMCs configured as inputs
        for olmc in self.olmcs:
            if olmc.mode_str == "input":
                pins.append(olmc.pin)
        return sorted(set(pins))

    def output_olmcs(self):
        """Return list of OLMCConfig objects that produce outputs."""
        return [o for o in self.olmcs if o.mode_str != "input"]


# ───────────────────────────────────────────────────────────────────────
# Migen HDL code generator
# ───────────────────────────────────────────────────────────────────────

def generate_migen(dec, module_name="GAL16V8_Decoded"):
    """Generate a synthesisable Migen module from decoded equations."""
    lines = []
    w = lines.append

    w("# Auto-generated Migen module from GAL16V8 JEDEC fuse map")
    w(f"# Mode: {dec.mode.upper()} (SYN={dec.syn}, AC0={dec.ac0})")
    w("#")
    w("from migen import *")
    w("")
    w("")
    w(f"class {module_name}(Module):")
    w(f'    """GAL16V8 decoded logic — {dec.mode} mode."""')
    w("")
    w("    def __init__(self):")

    # Declare input signals
    in_pins = dec.input_pins()
    for p in in_pins:
        w(f"        self.pin{p} = Signal(name='pin{p}')  # input")

    # Declare clock if registered
    if dec.mode == "registered":
        w("        self.clk = Signal(name='clk')    # pin 1 — register clock")
        w("        self.oe_n = Signal(name='oe_n')   # pin 11 — output enable (active low)")

    w("")

    # Declare outputs and internal signals
    out_olmcs = dec.output_olmcs()
    for olmc in out_olmcs:
        p = olmc.pin
        if olmc.mode_str == "registered":
            w(f"        self.pin{p} = Signal(name='pin{p}')  # registered output")
            w(f"        self._pin{p}_d = Signal(name='pin{p}_d')  # D-input")
        elif olmc.mode_str == "tristate":
            w(f"        self.pin{p} = Signal(name='pin{p}')  # tristate output")
            w(f"        self._pin{p}_oe = Signal(name='pin{p}_oe')  # output enable")
        else:
            w(f"        self.pin{p} = Signal(name='pin{p}')  # combinational output")

    w("")
    w("        # === Combinational logic ===")

    # Build a mapping from signal names used in equations to Migen expressions.
    # "pinN.Q" (registered feedback) and "pinN" (combinational feedback)
    # both map to self.pinN — in Migen the Q output IS self.pinN.
    fb_map = {}
    for olmc in out_olmcs:
        fb_map[f"pin{olmc.pin}.Q"] = f"pin{olmc.pin}"
        fb_map[f"pin{olmc.pin}"]   = f"pin{olmc.pin}"

    def _sig_expr(name, pol):
        """Return the Migen expression for a literal."""
        mapped = fb_map.get(name, name)
        sig = f"self.{mapped}"
        if not pol:
            sig = f"~self.{mapped}"
        return sig

    w("")

    for olmc in out_olmcs:
        p = olmc.pin
        target = f"self._pin{p}_d" if olmc.mode_str == "registered" else f"self.pin{p}"

        active_terms = [t for t in olmc.products if t is not None]
        if not active_terms:
            val = "0" if olmc.xor == 0 else "1"
            w(f"        # Pin {p}: no active product terms")
            w(f"        self.comb += {target}.eq({val})")
            w("")
            continue

        w(f"        # Pin {p} ({olmc.mode_str}): {len(active_terms)} product term(s)")

        # Build product-term signals
        pt_names = []
        for ti, term in enumerate(active_terms):
            pt_name = f"_pt{p}_{ti}"
            if term == "ONE":
                w(f"        {pt_name} = Signal(reset=1)")
            else:
                lits = []
                for name, pol in term:
                    lits.append(_sig_expr(name, pol))
                expr = " & ".join(lits)
                w(f"        {pt_name} = Signal()")
                w(f"        self.comb += {pt_name}.eq({expr})")
            pt_names.append(pt_name)

        # OR the product terms
        or_expr = " | ".join(pt_names)
        if len(pt_names) == 1:
            or_expr = pt_names[0]

        # Apply XOR polarity
        if olmc.xor == 0:
            final_expr = f"~({or_expr})"
        else:
            final_expr = or_expr

        w(f"        self.comb += {target}.eq({final_expr})")

        # Output enable for complex mode
        if olmc.mode_str == "tristate" and olmc.oe_expr is not None:
            oe_name = f"_oe{p}"
            if olmc.oe_expr == "ONE":
                w(f"        self.comb += self._pin{p}_oe.eq(1)")
            elif olmc.oe_expr is None:
                w(f"        self.comb += self._pin{p}_oe.eq(0)")
            else:
                lits = []
                for name, pol in olmc.oe_expr:
                    lits.append(_sig_expr(name, pol))
                w(f"        self.comb += self._pin{p}_oe.eq({' & '.join(lits)})")

        w("")

    # Registered outputs
    reg_olmcs = [o for o in out_olmcs if o.mode_str == "registered"]
    if reg_olmcs:
        w("        # === Registered outputs (active on rising edge of CLK) ===")
        w("        self.sync += [")
        for olmc in reg_olmcs:
            p = olmc.pin
            w(f"            self.pin{p}.eq(self._pin{p}_d),")
        w("        ]")
        w("")

    return "\n".join(lines)


# ───────────────────────────────────────────────────────────────────────
# Schematic generator (schemdraw)
# ───────────────────────────────────────────────────────────────────────

def _format_input_label(name, pol):
    """Format a literal for schematic labelling.  '/' = inverted."""
    return name if pol else f"/{name}"


def _source_dff_d_label(dec, pin_num):
    """
    Return a compact label for the D-input of a source OLMC's flip-flop.

    If the source equation is a single literal, return that literal name.
    Otherwise return 'pinN.D' as a compact reference.
    """
    olmc_by_pin = {o.pin: o for o in dec.olmcs}
    src = olmc_by_pin.get(pin_num)
    if src is None:
        return f"pin{pin_num}.D"

    # Collect active terms (skip None)
    active = [t for t in src.products if t is not None]
    if len(active) == 1 and active[0] != "ONE" and len(active[0]) == 1:
        # Single literal — show the actual signal name
        name, pol = active[0][0]
        # Strip .Q suffix if present for readability
        if name.endswith(".Q"):
            name = name[:-2]
        return _format_input_label(name, pol)
    elif len(active) == 0:
        return "0" if src.xor == 0 else "1"
    else:
        return f"pin{pin_num}.D"


def _has_q_signals(terms):
    """Check whether any literal in any term is a .Q registered feedback."""
    for term in terms:
        if term is None or term == "ONE":
            continue
        for name, _pol in term:
            if name.endswith(".Q"):
                return True
    return False


def _build_olmc_drawing(dec, olmc, jedec_filename=None):
    """Build a schemdraw Drawing for a single output OLMC.

    Returns the populated :py:`schemdraw.Drawing` (un-rendered) ready for
    saving to disk or extracting via ``get_imagedata()``. Returns ``None``
    if the OLMC has no active product terms.
    """
    import schemdraw
    import schemdraw.elements as elm
    import schemdraw.logic.logic as lg

    p = olmc.pin
    active_terms = [t for t in olmc.products if t is not None]
    num_terms = len(active_terms)
    if num_terms == 0:
        return None

    # ── Layout parameters ──────────────────────────────────────
    max_inputs = 1
    for term in active_terms:
        if term != "ONE":
            max_inputs = max(max_inputs, len(term))

    has_q = _has_q_signals(active_terms)

    # Extra left margin when source D-FFs need to be drawn
    dff_block_w    = 5.5 if has_q else 0.0    # D-FF + D-label + gap
    input_wire_len = 2.5
    and_x          = input_wire_len + dff_block_w + 0.5
    and_gate_w     = 1.85
    bus_x          = and_x + and_gate_w + 1.0
    or_x           = bus_x + 1.5
    or_gate_w      = 1.90

    gate_h_per_input = 0.33
    row_spacing = max(2.0, max_inputs * gate_h_per_input + 1.2)
    if has_q:
        row_spacing = max(row_spacing, 3.5)  # extra room for source DFF + CLK

    total_h = (num_terms - 1) * row_spacing
    top_y   = total_h / 2.0

    d = schemdraw.Drawing(show=False)
    d.config(fontsize=9, unit=3)

    pt_route_pts  = []   # .out of each PT element (for OR routing)
    pt_chain_ends = []   # .end of each PT element (for chaining)

    for ti, term in enumerate(active_terms):
        y_centre = top_y - ti * row_spacing

        if term == "ONE":
            wire = d.add(elm.lines.Line()
                        .at((0, y_centre)).right()
                        .length(and_x + and_gate_w)
                        .label("VCC (=1)", loc="start",
                               halign="right", fontsize=8))
            pt_route_pts.append(wire.absanchors["end"])
            pt_chain_ends.append(wire.absanchors["end"])
            continue

        n_literals = len(term)

        if n_literals == 1:
            sig_name, sig_pol = term[0]
            is_q = sig_name.endswith(".Q") and dff_block_w > 0

            if is_q:
                anchor_pt = (and_x + and_gate_w, y_centre)
                q_out = _draw_input_q(
                    d, elm, lg, dec, anchor_pt,
                    sig_name, input_wire_len, dff_block_w)
                if not sig_pol:
                    inv_q = d.add(lg.Not().at(q_out).right())
                    pt_route_pts.append(inv_q.absanchors["out"])
                    pt_chain_ends.append(inv_q.absanchors["end"])
                else:
                    pt_route_pts.append(q_out)
                    pt_chain_ends.append(q_out)
            else:
                if sig_pol:
                    wire_end_x = and_x + and_gate_w
                    total_len = input_wire_len + dff_block_w + and_gate_w
                    wire = d.add(elm.lines.Line()
                                 .at((wire_end_x, y_centre))
                                 .left().length(total_len)
                                 .label(sig_name, loc="end",
                                        halign="right", fontsize=8))
                    end_pt = (wire_end_x, y_centre)
                    pt_route_pts.append(end_pt)
                    pt_chain_ends.append(end_pt)
                else:
                    elem = d.add(lg.Not()
                                 .at((and_x, y_centre)).right())
                    _draw_plain_wire(d, elm, lg, dec,
                                     elem.absanchors["in1"],
                                     sig_name,
                                     input_wire_len, dff_block_w)
                    pt_route_pts.append(elem.absanchors["out"])
                    pt_chain_ends.append(elem.absanchors["end"])

        else:
            inputnots = [li + 1 for li, (_, pol) in enumerate(term)
                         if not pol]
            gate = d.add(lg.And(inputs=n_literals,
                                inputnots=inputnots)
                         .at((and_x, y_centre)).right())
            for li, (sig_name, sig_pol) in enumerate(term):
                anchor_pt = gate.absanchors[f"in{li + 1}"]
                is_q = sig_name.endswith(".Q") and dff_block_w > 0
                if is_q:
                    _draw_input_dff(d, elm, lg, dec,
                                    anchor_pt, sig_name,
                                    input_wire_len, dff_block_w)
                else:
                    _draw_plain_wire(d, elm, lg, dec,
                                     anchor_pt, sig_name,
                                     input_wire_len, dff_block_w)
            pt_route_pts.append(gate.absanchors["out"])
            pt_chain_ends.append(gate.absanchors["end"])

    # ── OR gate ────────────────────────────────────────────
    if num_terms == 1:
        chain_end = pt_chain_ends[0]
    else:
        or_n = max(2, num_terms)
        or_gate = d.add(lg.Or(inputs=or_n)
                        .at((or_x, 0)).right())
        for ti in range(num_terms):
            pt_out  = pt_route_pts[ti]
            or_in   = or_gate.absanchors[f"in{ti + 1}"]
            po_y = pt_out[1] if isinstance(pt_out, tuple) else pt_out.y
            d.add(elm.lines.Line().at(pt_out).to((bus_x, po_y)))
            d.add(elm.lines.Line().at((bus_x, po_y)).to((bus_x, or_in.y)))
            d.add(elm.lines.Line().at((bus_x, or_in.y)).to(or_in))
        chain_end = or_gate.absanchors["end"]

    # ── Output polarity (NOT if active-low) ────────────────
    if olmc.xor == 0:
        inv = d.add(lg.Not().at(chain_end).right())
        chain_end = inv.absanchors["end"]

    # ── Output D flip-flop (registered mode) ───────────────
    if olmc.mode_str == "registered":
        spacer = d.add(elm.lines.Line()
                       .at(chain_end).right().length(1.0))
        chain_end = spacer.absanchors["end"]
        dff = d.add(elm.Ic(
            pins=[elm.IcPin(name="D", side="left"),
                  elm.IcPin(name="Q", side="right"),
                  elm.IcPin(name=">", side="bottom")],
            size=(1.8, 1.4),
            pinspacing=1.0,
            ).anchor("inL1").at(chain_end))
        chain_end = dff.absanchors["inR1"]
        d.add(elm.lines.Line()
              .at(dff.absanchors["inB1"]).down().length(0.8)
              .label("CLK (pin1)", loc="end", fontsize=7))

    # ── Output pin label ───────────────────────────────────
    d.add(elm.lines.Line()
          .at(chain_end).right().length(1.5)
          .label(f"Pin {p}", loc="end", fontsize=11))
    ce_x = chain_end[0] if isinstance(chain_end, tuple) else chain_end.x
    out_x = ce_x + 1.5

    # ── Title ──────────────────────────────────────────────
    title = f"Pin {p} — {olmc.mode_str}"
    if olmc.xor == 0:
        title += " (active-low)"
    title_y = top_y + row_spacing * 0.6
    d.add(elm.lines.Line()
          .at((0, title_y)).right().length(0.001)
          .label(title, loc="right", fontsize=11))

    # ── OE annotation ──────────────────────────────────────
    if olmc.mode_str == "tristate" and olmc.oe_expr is not None:
        if olmc.oe_expr == "ONE":
            oe_text = "OE: always enabled"
        else:
            oe_text = "OE: " + GAL16V8Decoder._format_term(olmc.oe_expr)
        bot_y = -top_y - row_spacing * 0.4
        d.add(elm.lines.Line()
              .at((0, bot_y)).right().length(0.001)
              .label(oe_text, loc="right", fontsize=8))

    # ── Filename + timestamp ───────────────────────────────
    from datetime import datetime
    stamp_parts = []
    if jedec_filename:
        stamp_parts.append(os.path.basename(jedec_filename))
    stamp_parts.append(datetime.now().strftime("%Y-%m-%d %H:%M"))
    stamp_text = "  |  ".join(stamp_parts)

    stamp_y = -top_y - row_spacing * 0.8
    if olmc.mode_str == "registered" or has_q:
        stamp_y -= 1.5
    stamp_x = max(out_x, or_x + or_gate_w + 3) if num_terms > 1 \
               else max(out_x, and_x + and_gate_w + 4)
    d.add(elm.lines.Line()
          .at((stamp_x, stamp_y)).right().length(0.001)
          .label(stamp_text, loc="left", halign="right",
                 fontsize=6, color="gray"))

    return d


def generate_schematics(dec, output_dir="schematics", fmt="png",
                        jedec_filename=None):
    """
    Generate one schematic image per active output OLMC.

    Each schematic shows:
      labelled input wires → AND gates → OR gate → [NOT] → [D-FF] → output pin

    Registered feedback signals (``pinN.Q``) are drawn as explicit D-FF
    symbols with clock annotation, so the reader can see the pipeline
    stage without cross-referencing another sheet.
    """
    import matplotlib
    matplotlib.use("Agg")

    os.makedirs(output_dir, exist_ok=True)
    generated = []

    for olmc in dec.output_olmcs():
        d = _build_olmc_drawing(dec, olmc, jedec_filename=jedec_filename)
        if d is None:
            continue
        fname = os.path.join(output_dir, f"pin{olmc.pin}.{fmt}")
        d.save(fname, dpi=150)
        generated.append(fname)
        print(f"  schematic: {fname}")

    return generated


def generate_combined_pdf(dec, output_pdf, jedec_filename=None,
                          page_size="a4-portrait", dpi=200):
    """
    Render every active output OLMC and combine them into a single one-page PDF.

    Outputs are stacked in a single column, top-to-bottom in pin order
    (pin 19 at the top, pin 12 at the bottom), mirroring the physical
    pin layout on the GAL16V8 package.

    Per-cell schematics are rendered as :py:`dpi`-DPI PNG via schemdraw
    and embedded into a ``matplotlib`` figure that is saved as PDF.
    """
    import io
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import matplotlib.image as mpimg

    # ``output_olmcs()`` already yields OLMCs in top-down pin order
    # (pin 19 first → pin 12 last) since OLMC_PINS is [19,18,…,12].
    drawings = []
    for olmc in dec.output_olmcs():
        d = _build_olmc_drawing(dec, olmc, jedec_filename=jedec_filename)
        if d is None:
            continue
        png_bytes = d.get_imagedata("png")
        drawings.append((olmc, png_bytes))

    if not drawings:
        print("  combined PDF: no active outputs to render")
        return

    n = len(drawings)
    # Single column so the vertical stack mirrors the chip pinout.
    cols = 1
    rows = n

    if page_size == "a4-landscape":
        fig_w, fig_h = 11.69, 8.27
    elif page_size == "a4-portrait":
        fig_w, fig_h = 8.27, 11.69
    elif page_size == "letter-portrait":
        fig_w, fig_h = 8.5, 11.0
    else:
        fig_w, fig_h = 11.0, 8.5

    fig, axes = plt.subplots(rows, cols,
                             figsize=(fig_w, fig_h),
                             constrained_layout=True)

    axes_flat = [axes] if rows == 1 else list(axes)

    for i, (_olmc, png_bytes) in enumerate(drawings):
        ax = axes_flat[i]
        img = mpimg.imread(io.BytesIO(png_bytes), format="png")
        ax.imshow(img)
        ax.axis("off")

    title_parts = [f"GAL16V8 — {dec.mode.upper()} mode"]
    if jedec_filename:
        title_parts.append(os.path.basename(jedec_filename))
    fig.suptitle("  |  ".join(title_parts), fontsize=11)

    fig.savefig(output_pdf, format="pdf")
    plt.close(fig)
    print(f"  combined PDF: {output_pdf}")


def _draw_plain_wire(d, elm, lg, dec, gate_anchor, label,
                     wire_len, dff_block_w):
    """Draw a labelled wire from a gate input anchor going left."""
    total_len = wire_len + dff_block_w
    d.add(elm.lines.Line()
          .at(gate_anchor).left().length(total_len)
          .label(label, loc="end", halign="right", fontsize=8))


def _draw_input_dff(d, elm, lg, dec, gate_anchor, sig_name,
                    wire_len, dff_block_w):
    """
    Draw a source D-FF inline on a gate input wire.

    Inversion (if any) is handled by the gate's ``inputnots``,
    so this just draws: label → [D FF Q] → wire → gate_anchor.
    """
    import re
    m = re.match(r"^pin(\d+)\.Q$", sig_name)
    src_pin = int(m.group(1))
    d_label = _source_dff_d_label(dec, src_pin)

    # Wire from gate input going left to D-FF Q
    d.add(elm.lines.Line().at(gate_anchor).left().length(1.5))

    # D-FF box anchored at Q (inR1)
    src_dff = d.add(elm.Ic(
        pins=[elm.IcPin(name="D", side="left"),
              elm.IcPin(name="Q", side="right"),
              elm.IcPin(name=">", side="bottom")],
        size=(1.8, 1.4),
        pinspacing=1.0,
    ).anchor("inR1"))

    # Pin label above D-FF
    cx = src_dff.absanchors["center"].x
    cy = src_dff.absanchors["center"].y
    d.add(elm.lines.Line()
          .at((cx, cy + 1.0)).right().length(0.001)
          .label(f"pin{src_pin}", loc="right",
                 fontsize=8, color="#555555"))

    # CLK wire below D-FF
    d.add(elm.lines.Line()
          .at(src_dff.absanchors["inB1"]).down().length(0.9)
          .label("CLK (pin1)", loc="end", fontsize=7))

    # Wire from D input to signal label
    d_pt = src_dff.absanchors["inL1"]
    d.add(elm.lines.Line()
          .at(d_pt).left().length(wire_len)
          .label(d_label, loc="end", halign="right", fontsize=8))


def _draw_input_q(d, elm, lg, dec, end_point, sig_name,
                   wire_len, dff_block_w):
    """
    Draw a standalone source D-FF for a single-literal .Q product term.

    Returns the point where the Q output wire ends.  Inversion (if any)
    is handled by the caller adding a Not element after this.
    """
    import re
    m = re.match(r"^pin(\d+)\.Q$", sig_name)
    src_pin = int(m.group(1))
    d_label = _source_dff_d_label(dec, src_pin)

    ex, ey = end_point if isinstance(end_point, tuple) else \
             (end_point.x, end_point.y)

    # D-FF box
    src_dff = d.add(elm.Ic(
        pins=[elm.IcPin(name="D", side="left"),
              elm.IcPin(name="Q", side="right"),
              elm.IcPin(name=">", side="bottom")],
        size=(1.8, 1.4),
        pinspacing=1.0,
    ).at((ex - 0.9, ey)))

    # Pin label above D-FF
    cx = src_dff.absanchors["center"].x
    cy = src_dff.absanchors["center"].y
    d.add(elm.lines.Line()
          .at((cx, cy + 1.0)).right().length(0.001)
          .label(f"pin{src_pin}", loc="right",
                 fontsize=8, color="#555555"))

    # CLK wire below D-FF
    d.add(elm.lines.Line()
          .at(src_dff.absanchors["inB1"]).down().length(0.9)
          .label("CLK (pin1)", loc="end", fontsize=7))

    # Wire from D input to signal label
    d_pt = src_dff.absanchors["inL1"]
    d.add(elm.lines.Line()
          .at(d_pt).left().length(wire_len + 1.5)
          .label(d_label, loc="end", halign="right", fontsize=8))

    # Wire from Q to the end_point
    q_pt = src_dff.absanchors["inR1"]
    wire_end = d.add(elm.lines.Line().at(q_pt).right().to((ex, ey)))
    return wire_end.absanchors["end"]


# ───────────────────────────────────────────────────────────────────────
# Alternative: text-art schematic (always works, no library needed)
# ───────────────────────────────────────────────────────────────────────

def text_schematic(dec):
    """Generate an ASCII-art block diagram of the decoded logic."""
    lines = []
    w = lines.append

    w("=" * 72)
    w(f"  GAL16V8 decoded logic — {dec.mode.upper()} mode")
    w(f"  SYN={dec.syn}  AC0={dec.ac0}")
    w("=" * 72)

    in_pins = dec.input_pins()
    w("")
    w(f"  Inputs: {', '.join(f'pin{p}' for p in in_pins)}")
    if dec.mode == "registered":
        w("  CLK: pin 1    /OE: pin 11")
    w("")

    for olmc in dec.olmcs:
        p = olmc.pin
        w("-" * 72)
        w(f"  Pin {p}  [{olmc.mode_str}]  XOR={olmc.xor} AC1={olmc.ac1}")
        w("")

        if olmc.mode_str == "input":
            w("    (configured as INPUT)")
            w("")
            continue

        active_terms = [t for t in olmc.products if t is not None]
        if not active_terms:
            val = "0" if olmc.xor == 0 else "1"
            w(f"    output = {val}  (no active product terms)")
            w("")
            continue

        max_w = 50
        for ti, term in enumerate(active_terms):
            if term == "ONE":
                t_str = "VCC (always 1)"
            else:
                t_str = " & ".join(
                    GAL16V8Decoder._format_literal(n, pol) for n, pol in term)
            prefix = f"    PT{ti}: "
            w(f"{prefix}{t_str}")

        w("")
        n = len(active_terms)
        or_sym = f"──OR({n})──"
        xor_sym = "──NOT──" if olmc.xor == 0 else "──BUF──"
        reg_sym = "──D-FF──" if olmc.mode_str == "registered" else ""
        w(f"    {or_sym}{xor_sym}{reg_sym}──> Pin {p}")

        if olmc.mode_str == "tristate" and olmc.oe_expr is not None:
            if olmc.oe_expr == "ONE":
                w("    OE: always enabled")
            else:
                oe_str = GAL16V8Decoder._format_term(olmc.oe_expr)
                w(f"    OE: {oe_str}")
        w("")

    w("=" * 72)
    return "\n".join(lines)


# ───────────────────────────────────────────────────────────────────────
# Main entry point
# ───────────────────────────────────────────────────────────────────────

def main():
    ap = argparse.ArgumentParser(
        description="Decode GAL16V8 JEDEC fuse map into RTL (Migen) and schematics")
    ap.add_argument("jedec", help="Input JEDEC (.jed) file")
    ap.add_argument("--migen", metavar="FILE",
                    help="Write Migen HDL module to FILE")
    ap.add_argument("--schem-dir", metavar="DIR", default=None,
                    help="Generate per-output schematics in DIR")
    ap.add_argument("--svg", action="store_true",
                    help="Use SVG format for schematics (default: PNG)")
    ap.add_argument("--pdf", metavar="FILE", default=None,
                    help="Combine all schematics into a single one-page PDF")
    ap.add_argument("--text-schem", action="store_true", default=True,
                    help="Print ASCII-art schematic to stdout (default)")
    ap.add_argument("--module-name", default="GAL16V8_Decoded",
                    help="Migen module class name (default: GAL16V8_Decoded)")
    args = ap.parse_args()

    # Parse JEDEC
    with open(args.jedec, "r") as f:
        jed = JEDECFile.parse(f.read())
    print(f"Loaded {jed.fuse_count} fuses from {args.jedec}")
    if jed.note:
        print(f"Note: {jed.note.strip()}")
    print()

    # Decode
    dec = GAL16V8Decoder(jed.fuses)

    # Print equations
    print(dec.summary())

    # Text schematic
    if args.text_schem:
        print(text_schematic(dec))

    # Migen output
    if args.migen:
        migen_code = generate_migen(dec, module_name=args.module_name)
        with open(args.migen, "w") as f:
            f.write(migen_code)
        print(f"Migen module written to {args.migen}")

    # Graphical schematics
    if args.schem_dir:
        fmt = "svg" if args.svg else "png"
        print(f"Generating {fmt.upper()} schematics in {args.schem_dir}/")
        generate_schematics(dec, output_dir=args.schem_dir, fmt=fmt,
                            jedec_filename=args.jedec)

    # Combined one-page PDF
    if args.pdf:
        print(f"Generating combined PDF {args.pdf}")
        generate_combined_pdf(dec, args.pdf, jedec_filename=args.jedec)

    return dec


if __name__ == "__main__":
    main()
