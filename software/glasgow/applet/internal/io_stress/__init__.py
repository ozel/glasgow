import asyncio
import logging

from amaranth import *
from amaranth.lib import io
from amaranth.lib.cdc import FFSynchronizer

from glasgow.abstract import AbstractAssembly
from glasgow.applet import GlasgowAppletV2, GlasgowAppletError
from glasgow.gateware import pll


__all__ = ["IOStressComponent", "IOStressInterface", "IOStressApplet"]


# Alignment window, in clock cycles.
D = 16
# Independent PRBS15 seeds for each pin pair; they are far apart on the same sequence.
SEEDS = [0x0001, 0x1357, 0x2468, 0x3A5C, 0x4C3B, 0x5E21, 0x6F0F, 0x7ACE]
# On revC, the only placeable PLL uses the pads of A4 and A6 for its outputs, which makes their
# input path unavailable while the PLL is in use.
PLL_NO_RX_A = {4, 6}


class IOStressComponent(Elaboratable):
    """Drives PRBS15 (or static) patterns from one port and checks them on the other.

    The receiver samples on both clock edges and compares every (delay, edge) alignment within
    a window of ``D`` cycles against the history of the transmitted line value. Sticky error masks
    record which alignments ever saw a mismatch; per-pin counters count mismatches at a selected
    alignment.
    """

    def __init__(self, port_a, port_b, *, pll_freq, sys_period):
        self._a, self._b = port_a, port_b
        self._pll_freq, self._sys_period = pll_freq, sys_period

        self.mode     = Signal(2)   # 0 idle, 1 static, 2 prbs
        self.dir      = Signal()    # 0: A drives B, 1: B drives A
        self.div      = Signal(4)   # bit period in clock cycles minus 1
        self.static_o = Signal(8)
        self.txmask   = Signal(8, init=0xff)
        self.sel      = Signal(5)   # alignment (edge * D + delay) for error counters
        self.in_a     = Signal(8)
        self.in_b     = Signal(8)
        self.errs     = [Signal(2 * D, name=f"err{i}") for i in range(8)]
        self.cnts     = [Signal(16, name=f"cnt{i}") for i in range(8)]

    def elaborate(self, platform):
        m = Module()

        if self._pll_freq is None:
            m.domains.lt = ClockDomain()
            m.d.comb += [
                ClockSignal("lt").eq(ClockSignal("sync")),
                ResetSignal("lt").eq(ResetSignal("sync")),
            ]
        else:
            plan = pll.ClockPlan(self._sys_period)
            m.domains.lt = plan.add_domain(pll.Channel(period=1 / self._pll_freq, tolerance=0.01))
            m.submodules.pll = plan.create(platform)

        mode, dir_, div, so = Signal(2), Signal(), Signal(4), Signal(8)
        sel, txmask = Signal(5), Signal(8)
        m.submodules.s_mode = FFSynchronizer(self.mode, mode, o_domain="lt")
        m.submodules.s_dir  = FFSynchronizer(self.dir, dir_, o_domain="lt")
        m.submodules.s_div  = FFSynchronizer(self.div, div, o_domain="lt")
        m.submodules.s_so   = FFSynchronizer(self.static_o, so, o_domain="lt")
        m.submodules.s_sel  = FFSynchronizer(self.sel, sel, o_domain="lt")
        m.submodules.s_txm  = FFSynchronizer(self.txmask, txmask, o_domain="lt")

        running, prev_running = Signal(), Signal()
        m.d.comb += running.eq(mode == 2)
        m.d.lt += prev_running.eq(running)
        warm = Signal(8)
        with m.If(running & ~prev_running):
            m.d.lt += warm.eq(0)
        with m.Elif(running & (warm != 255)):
            m.d.lt += warm.eq(warm + 1)
        clearing = running & ~prev_running
        checking = Signal()
        m.d.lt += checking.eq(running & prev_running & (warm == 255))

        # Bit strobe: advance the PRBS every `div + 1` cycles.
        bit_cnt, stb = Signal(4), Signal()
        m.d.comb += stb.eq(bit_cnt == 0)
        m.d.lt += bit_cnt.eq(Mux(stb, div, bit_cnt - 1))

        in_a, in_b = Signal(8), Signal(8)
        for i in range(8):
            a_rx = not (self._pll_freq is not None and i in PLL_NO_RX_A)
            if a_rx:
                ba = io.DDRBuffer("io", self._a[i], i_domain="lt", o_domain="lt")
            else:
                ba = io.DDRBuffer("o", self._a[i], o_domain="lt")
            bb = io.DDRBuffer("io", self._b[i], i_domain="lt", o_domain="lt")
            m.submodules[f"buf_a{i}"], m.submodules[f"buf_b{i}"] = ba, bb
            ba_i = ba.i if a_rx else C(0, 2)

            lfsr = Signal(15, init=SEEDS[i], name=f"lfsr{i}")
            with m.If(stb):
                m.d.lt += lfsr.eq(Cat(lfsr[14] ^ lfsr[13], lfsr[:14]))
            tx = Signal(name=f"tx{i}")
            m.d.lt += tx.eq(Mux(mode == 1, so[i], lfsr[0] & txmask[i]))

            m.d.comb += [
                ba.o.eq(tx.replicate(2)),
                bb.o.eq(tx.replicate(2)),
                ba.oe.eq((mode != 0) & ~dir_),
                bb.oe.eq((mode != 0) & dir_),
                in_a[i].eq(ba_i[0]),
                in_b[i].eq(bb.i[0]),
            ]

            hist = Signal(D, name=f"hist{i}")
            m.d.lt += hist.eq(Cat(tx, hist[:-1]))
            rx = Signal(2, name=f"rx{i}")
            m.d.lt += rx.eq(Mux(dir_, ba_i, bb.i))

            mism = Signal(2 * D, name=f"mism{i}")
            m.d.lt += mism.eq(Cat((rx[ph] != hist[k]) for ph in range(2) for k in range(D)))
            mism_sel = Signal(name=f"mism_sel{i}")
            m.d.lt += mism_sel.eq(mism.bit_select(sel, 1))

            err = Signal(2 * D, name=f"err_lt{i}")
            cnt = Signal(16, name=f"cnt_lt{i}")
            with m.If(clearing):
                m.d.lt += [err.eq(0), cnt.eq(0)]
            with m.Elif(checking):
                m.d.lt += err.eq(err | mism)
                with m.If(mism_sel & ~cnt.all()):
                    m.d.lt += cnt.eq(cnt + 1)
            m.submodules[f"s_err{i}"] = FFSynchronizer(err, self.errs[i], o_domain="sync")
            m.submodules[f"s_cnt{i}"] = FFSynchronizer(cnt, self.cnts[i], o_domain="sync")

        m.submodules.s_in_a = FFSynchronizer(in_a, self.in_a, o_domain="sync")
        m.submodules.s_in_b = FFSynchronizer(in_b, self.in_b, o_domain="sync")
        return m


def _pins(mask, port):
    return " ".join(f"{port}{i}" for i in range(8) if mask & (1 << i))


class IOStressInterface:
    def __init__(self, logger: logging.Logger, assembly: AbstractAssembly, *,
                 pll_freq: float | None):
        self._logger   = logger
        self._pll_freq = pll_freq
        self.clk_freq  = 1 / assembly.sys_clk_period if pll_freq is None else pll_freq

        component = assembly.add_submodule(IOStressComponent(
            assembly.add_port("A0:7", "a"), assembly.add_port("B0:7", "b"),
            pll_freq=pll_freq, sys_period=assembly.sys_clk_period))
        self._mode     = assembly.add_rw_register(component.mode)
        self._dir      = assembly.add_rw_register(component.dir)
        self._div      = assembly.add_rw_register(component.div)
        self._static_o = assembly.add_rw_register(component.static_o)
        self._txmask   = assembly.add_rw_register(component.txmask)
        self._sel      = assembly.add_rw_register(component.sel)
        self._in_a     = assembly.add_ro_register(component.in_a)
        self._in_b     = assembly.add_ro_register(component.in_b)
        self._errs     = [assembly.add_ro_register(e) for e in component.errs]
        self._cnts     = [assembly.add_ro_register(c) for c in component.cnts]

    def rx_available(self, dir_, pin):
        return not (self._pll_freq is not None and dir_ == 1 and pin in PLL_NO_RX_A)

    async def idle(self):
        await self._mode.set(0)

    async def static_tests(self, device, vio):
        """Drive and pull patterns through the jumpers; return a list of fault descriptions."""
        faults = []
        patterns = [0x00, 0xff] + [1 << i for i in range(8)] + [0xff ^ (1 << i) for i in range(8)]

        for dir_, src, dst in ((0, "A", "B"), (1, "B", "A")):
            await self._mode.set(0)
            await self._dir.set(dir_)
            for p in patterns:
                await self._static_o.set(p)
                await self._mode.set(1)
                await asyncio.sleep(0.002)
                readings = (
                    ("fpga A",     await self._in_a.get()),
                    ("fpga B",     await self._in_b.get()),
                    ("expander A", await device.get_state("A")),
                    ("expander B", await device.get_state("B")),
                )
                for name, got in readings:
                    if got != p:
                        faults.append(f"Vio={vio} drive {src}->{dst} pattern {p:08b}: {name} "
                                      f"read {got:08b} (bad: {_pins(got ^ p, name[-1])})")
            await self._mode.set(0)

        for side in ("A", "B"):
            off = 0 if side == "A" else 8
            for p in patterns:
                high = {i + off for i in range(8) if p & (1 << i)}
                low  = {i + off for i in range(8) if not p & (1 << i)}
                await device.set_pulls("AB", low, high)
                await asyncio.sleep(0.005)
                for name, got in (("A", await self._in_a.get()), ("B", await self._in_b.get())):
                    if got != p:
                        faults.append(f"Vio={vio} pull on {side} pattern {p:08b}: port {name} "
                                      f"read {got:08b} (bad: {_pins(got ^ p, name)})")
        await device.set_pulls("AB", set(), set())
        return faults

    async def _run(self, dir_, secs, *, sel=0, txmask=0xff):
        await self._mode.set(0)
        await self._dir.set(dir_)
        await self._sel.set(sel)
        await self._txmask.set(txmask)
        await asyncio.sleep(0.001)
        await self._mode.set(2)
        await asyncio.sleep(secs)
        await self._mode.set(0)
        await asyncio.sleep(0.001)

    async def prbs(self, dir_, div, secs):
        """Return, per pin, the list of error-free alignments (or None if not receivable)."""
        await self._div.set(div)
        await self._run(dir_, secs)
        result = []
        for i in range(8):
            if not self.rx_available(dir_, i):
                result.append(None)
                continue
            err = await self._errs[i].get()
            result.append([a for a in range(2 * D) if not err & (1 << a)])
        return result

    async def sweep(self, dir_, div, secs):
        """Return, per pin, the error count at each of the 2*D alignments."""
        await self._div.set(div)
        table = [[] for _ in range(8)]
        for a in range(2 * D):
            await self._run(dir_, secs, sel=a)
            for i in range(8):
                table[i].append(await self._cnts[i].get())
        return table

    async def count(self, dir_, div, secs, *, sel, txmask):
        await self._div.set(div)
        await self._run(dir_, secs, sel=sel, txmask=txmask)
        return [await c.get() for c in self._cnts]


class IOStressApplet(GlasgowAppletV2):
    logger = logging.getLogger(__name__)
    help = "stress-test I/O buffers across voltages and data rates"
    required_revision = "C0"
    description = f"""
    Stress-test the I/O path (FPGA, level shifters, connectors) of ports A and B.

    Requires jumpers A0<->B0 ... A7<->B7. Adding ground wires next to the signal jumpers improves
    signal integrity at high data rates.

    For every Vio level, the applet performs:
        * static tests: walking-1/walking-0 patterns driven from either side, read back through
          the FPGA and through the I/O expander, and pull-up/pull-down tests through the jumpers;
        * PRBS tests: an independent PRBS15 on each pin pair, in both directions. A pin passes if
          at least one receive alignment is error-free for the whole run. If a pin fails, the
          error count is measured at every alignment to estimate the bit error rate.

    The data rate equals the clock frequency divided by the bit period. With the default 48 MHz
    system clock, the rates are 6, 12, 24 and 48 Mbit/s. With `--clock` set to a different value,
    a PLL is used and the rate equals the clock (max toggle frequency is half of that). On revC,
    using the PLL makes the input path of A4 and A6 unavailable; those pins are then tested as
    transmitters only. Clocks above ~100 MHz may not meet timing.

    With `--diag`, errors are compared between all pins toggling at once and each pin toggling
    alone, which distinguishes crosstalk/simultaneous switching noise from per-buffer faults.
    """

    @classmethod
    def add_build_arguments(cls, parser, access):
        # The applet controls port voltages directly.
        parser.add_argument(
            "--clock", metavar="MHZ", type=float, default=48.0,
            help="test clock frequency; values other than 48 use the PLL (default: %(default)s)")

    def build(self, args):
        pll_freq = None if args.clock == 48.0 else args.clock * 1e6
        with self.assembly.add_applet(self):
            self.io_stress_iface = IOStressInterface(self.logger, self.assembly, pll_freq=pll_freq)

    @classmethod
    def add_run_arguments(cls, parser):
        parser.add_argument(
            "--vio", metavar="VOLTS", type=float, nargs="+", default=[1.8, 2.7, 3.3, 5.0],
            help="I/O voltages to test at (default: %(default)s)")
        parser.add_argument(
            "--duration", metavar="SECS", type=float, default=2.0,
            help="PRBS run time per Vio, data rate, and direction (default: %(default)s)")
        parser.add_argument(
            "--no-static", dest="static", default=True, action="store_false",
            help="skip static drive and pull tests")
        parser.add_argument(
            "--diag", default=False, action="store_true",
            help="compare errors with all pins vs. a single pin toggling")

    async def run(self, args):
        iface  = self.io_stress_iface
        device = self.device
        clk    = iface.clk_freq
        divs   = (7, 3, 1, 0) if clk == 48e6 else (0,)

        faults = []
        try:
            for vio in args.vio:
                await iface.idle()
                await device.set_voltage("AB", vio)
                await asyncio.sleep(0.1)

                if args.static:
                    static_faults = await iface.static_tests(device, vio)
                    self.logger.info("Vio=%.1f V static drive + pulls: %s", vio,
                                     "FAIL" if static_faults else "PASS")
                    faults += static_faults

                for div in divs:
                    rate = clk / (div + 1) / 1e6
                    if args.diag:
                        await self._diag(iface, vio, div, rate, args.duration)
                    else:
                        faults += await self._prbs(iface, vio, div, rate, args.duration)
        finally:
            await iface.idle()
            await device.set_voltage("AB", 0)

        if faults:
            for fault in faults:
                self.logger.error("%s", fault)
            raise GlasgowAppletError(f"io-stress: FAIL ({len(faults)} faults)")
        self.logger.info("io-stress: PASS")

    async def _prbs(self, iface, vio, div, rate, secs):
        faults = []
        for dir_, src, dst in ((0, "A", "B"), (1, "B", "A")):
            goods = await iface.prbs(dir_, div, secs)
            failing = [i for i, g in enumerate(goods) if g is not None and not g]
            self.logger.info("Vio=%.1f V %5g Mbit/s %s good alignments: %s  %s",
                vio, rate, f"{src}->{dst}",
                " ".join(" -" if g is None else f"{len(g):2d}" for g in goods),
                "FAIL" if failing else "PASS")
            self.logger.debug("  alignments: %s", goods)
            if not failing:
                continue

            sweep_secs = secs / 4
            table = await iface.sweep(dir_, div, sweep_secs)
            bits = rate * 1e6 * sweep_secs
            for i in failing:
                counts = table[i]
                best = min(range(2 * D), key=lambda a: counts[a])
                faults.append(f"Vio={vio} {rate:g} Mbit/s {src}{i}->{dst}{i}: best alignment "
                              f"has {counts[best]} errors in {bits:.2g} bits "
                              f"(BER {counts[best] / bits:.1e})")
                self.logger.info("  %s%d->%s%d: best alignment %d errors %d / %.2g bits "
                                 "(BER %.1e)", src, i, dst, i, best, counts[best], bits,
                                 counts[best] / bits)
                self.logger.debug("    edge 0: %s", counts[:D])
                self.logger.debug("    edge 1: %s", counts[D:])
        return faults

    async def _diag(self, iface, vio, div, rate, secs):
        for dir_, src, dst in ((0, "A", "B"), (1, "B", "A")):
            # Find each pin's best alignment with all pins toggling.
            goods = await iface.prbs(dir_, div, secs)
            table = await iface.sweep(dir_, div, secs / 8)
            best = [min(range(2 * D), key=lambda a: table[i][a]) for i in range(8)]
            all_counts, solo_counts = [], []
            for i in range(8):
                if goods[i] is None:
                    all_counts.append(None)
                    solo_counts.append(None)
                    continue
                all_counts.append((await iface.count(dir_, div, secs / 2,
                                                     sel=best[i], txmask=0xff))[i])
                solo_counts.append((await iface.count(dir_, div, secs / 2,
                                                      sel=best[i], txmask=1 << i))[i])

            def fmt(row):
                return " ".join("    -" if x is None else f"{x:5d}" for x in row)
            self.logger.info("Vio=%.1f V %5g Mbit/s %s errors/%gs  all: %s",
                             vio, rate, f"{src}->{dst}", secs / 2, fmt(all_counts))
            self.logger.info("Vio=%.1f V %5g Mbit/s %s errors/%gs solo: %s",
                             vio, rate, f"{src}->{dst}", secs / 2, fmt(solo_counts))

    @classmethod
    def tests(cls):
        from . import test
        return test.IOStressAppletTestCase
