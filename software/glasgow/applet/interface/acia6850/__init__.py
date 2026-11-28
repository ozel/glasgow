# Glasgow applet: MC6850 ACIA emulator for 68HC000 debug port
#
# Emulates a Motorola MC6850 ACIA on a parallel bus, bridging the 68000's
# debug port to the Glasgow USB interface. This lets you connect to the
# 68000 system's debug/monitor firmware via a modern PC.
#
# 6850 register map:
#   A1=0, Read  → Status register
#   A1=0, Write → Control register (only master reset CR1:0=11 and RIE CR7 are honored)
#   A1=1, Read  → RX data register (host→68000)
#   A1=1, Write → TX data register (68000→host)
#
# Status register bits:
#   Bit 0: RDRF  - Receive Data Register Full (data available from host)
#   Bit 1: TDRE  - Transmit Data Register Empty (always 1, we're fast)
#   Bit 2: DCD   - Data Carrier Detect (0 = connected)
#   Bit 3: CTS   - Clear to Send (0 = clear)
#   Bit 4: FE    - Framing Error (always 0)
#   Bit 5: OVRN  - Overrun (always 0)
#   Bit 6: PE    - Parity Error (always 0)
#   Bit 7: IRQ   - Interrupt Request (set when RDRF=1 and RIE=1)
#
# I5~ is only asserted once the CPU enabled receive interrupts (RIE), as on a real 6850.
# When the E clock stops (target powered off) the ACIA resets itself and discards host data.
#
# CN1009 debug port wiring to Glasgow:
#
#   CN1009 Pin  Signal      Glasgow
#   1           VCC         Vio (set via -V)
#   2-9         D0-D7       port A pins 0-7
#   10          ACI3EN~     port B pin 0
#   11          A1          port B pin 1
#   12          R/W         port B pin 2
#   13          E           port B pin 3
#   14          I5~         port B pin 4
#   15          GND         GND

import os
import sys
import logging
import asyncio
from amaranth import *
from amaranth.lib import wiring, stream, io
from amaranth.lib.wiring import In, Out
from amaranth.lib.cdc import FFSynchronizer

from glasgow.support.logging import dump_hex
from glasgow.support.endpoint import ServerEndpoint
from glasgow.abstract import AbstractAssembly, GlasgowPin
from glasgow.applet import GlasgowAppletV2, GlasgowAppletError


class ACIA6850Component(wiring.Component):
    """Gateware component that emulates an MC6850 ACIA on the 68000 bus.

    Bridges bus read/write cycles to stream interfaces:
      - CPU writes to data register → o_stream → host USB
      - Host USB → i_stream → CPU reads from data register
      - IRQ asserted when i_stream data is buffered and waiting
    """

    # Streams: from the Glasgow convention,
    #   i_stream = data flowing IN from host TO the FPGA (host → 68000 RX buffer)
    #   o_stream = data flowing OUT from FPGA TO the host (68000 TX → host)
    i_stream:   In(stream.Signature(8))
    o_stream:   Out(stream.Signature(8))

    # Expose rx_overflow counter for monitoring
    rx_overflow: Out(16)
    # Diagnostics: {target_off, rie, rx_valid}, E clock edges and ACIA bus cycles (both wrap)
    flags:       Out(3)
    e_edges:     Out(16)
    bus_cycles:  Out(16)

    def __init__(self, ports):
        self.ports = ports
        super().__init__()

    def elaborate(self, platform):
        m = Module()

        # --- I/O buffers ---
        # Data bus D0-D7: bidirectional
        m.submodules.d_buf   = d_buf   = io.Buffer("io", self.ports.d)
        # Control inputs from 68000 bus
        m.submodules.cs_buf  = cs_buf  = io.Buffer("i", self.ports.cs)   # ACI3EN~ (active-low)
        m.submodules.a1_buf  = a1_buf  = io.Buffer("i", self.ports.a1)   # A1 register select
        m.submodules.rw_buf  = rw_buf  = io.Buffer("i", self.ports.rw)   # R/W (high=read)
        m.submodules.e_buf   = e_buf   = io.Buffer("i", self.ports.e)    # E (active-high enable)
        # IRQ output (active-low)
        m.submodules.irq_buf = irq_buf = io.Buffer("o", self.ports.irq)  # I5~ (active-low)

        # --- Synchronize asynchronous bus signals into FPGA clock domain ---
        cs_s  = Signal()
        a1_s  = Signal()
        rw_s  = Signal()
        e_s   = Signal()
        m.submodules += [
            FFSynchronizer(cs_buf.i,  cs_s),
            FFSynchronizer(a1_buf.i,  a1_s),
            FFSynchronizer(rw_buf.i,  rw_s),
            FFSynchronizer(e_buf.i,   e_s),
        ]

        # --- Bus cycle detection ---
        # Active bus cycle: ACI3EN~ low AND E high
        bus_active = Signal()
        m.d.comb += bus_active.eq(~cs_s & e_s)
        bus_active_prev = Signal()
        m.d.sync += bus_active_prev.eq(bus_active)
        with m.If(bus_active & ~bus_active_prev):
            m.d.sync += self.bus_cycles.eq(self.bus_cycles + 1)

        # --- RX holding register (host → 68000) ---
        # One byte latched from i_stream, held until the CPU reads it.
        rx_data  = Signal(8)
        rx_valid = Signal()  # RDRF flag

        # --- Control register state ---
        # Like a real 6850 the IRQ output stays inactive until the CPU sets RIE (CR7); the
        # 68000 boot ROM has no IRQ5 handler and halts on any pending level-5 interrupt.
        # Starts set so that restarting the applet next to a running OS (which enabled RIE long
        # ago) keeps the console alive; a stopped E clock clears it before the next boot.
        rie = Signal(init=1)
        master_reset = Signal()

        # --- Target presence ---
        # E is the free-running 68000 E clock; if it stops the target is powered off (or held
        # in reset), so behave as a freshly reset ACIA and drop whatever the host sends.
        e_prev     = Signal()
        e_idle_cnt = Signal(range(48_001))
        target_off = Signal()
        m.d.sync += e_prev.eq(e_s)
        with m.If(e_s & ~e_prev):
            m.d.sync += e_idle_cnt.eq(0)
        with m.Elif(e_idle_cnt != 48_000):  # ~1 ms at 48 MHz
            m.d.sync += e_idle_cnt.eq(e_idle_cnt + 1)
        m.d.comb += target_off.eq(e_idle_cnt == 48_000)
        with m.If(e_s & ~e_prev):
            m.d.sync += self.e_edges.eq(self.e_edges + 1)
        m.d.comb += self.flags.eq(Cat(rx_valid, rie, target_off))

        # --- Status register ---
        status = Signal(8)
        m.d.comb += [
            status[0].eq(rx_valid),       # RDRF  - data available for CPU
            status[1].eq(1),              # TDRE  - always ready (USB is fast)
            status[2].eq(0),              # DCD   - always connected
            status[3].eq(0),              # CTS   - always clear
            status[4].eq(0),              # FE    - no framing error
            status[5].eq(0),              # OVRN  - no overrun
            status[6].eq(0),              # PE    - no parity error
            status[7].eq(rx_valid & rie), # IRQ   - RDRF with receive interrupts enabled
        ]

        # --- IRQ output (active-low) ---
        m.d.comb += irq_buf.o.eq(~(rx_valid & rie))

        # --- Data bus: default to high-Z (input) ---
        m.d.comb += d_buf.oe.eq(0)

        # --- Prefetch: pull a byte from i_stream when RX buffer is empty ---
        # This is done outside the FSM so data is ready the instant the CPU reads.
        with m.If(target_off):
            # nobody is listening: discard host data instead of queueing it for the next boot
            m.d.comb += self.i_stream.ready.eq(1)
        with m.Elif(~rx_valid & self.i_stream.valid):
            m.d.comb += self.i_stream.ready.eq(1)
            m.d.sync += [
                rx_data.eq(self.i_stream.payload),
                rx_valid.eq(1),
            ]

        # Master reset (CR1:0 = 11) or a vanished target clears RDRF and disables RX IRQs.
        # Placed after the prefetch so that it takes priority over a byte latched this cycle.
        with m.If(master_reset | target_off):
            m.d.sync += [
                rx_valid.eq(0),
                rie.eq(0),
            ]

        # --- TX holding register for back-pressure-safe writes ---
        tx_data  = Signal(8)
        tx_valid = Signal()

        # Push tx_data to o_stream, holding valid until accepted
        with m.If(tx_valid):
            m.d.comb += [
                self.o_stream.payload.eq(tx_data),
                self.o_stream.valid.eq(1),
            ]
            with m.If(self.o_stream.ready):
                m.d.sync += tx_valid.eq(0)

        # --- Latched bus cycle state ---
        latched_a1 = Signal()
        latched_rw = Signal()
        latched_wr_data = Signal(8)

        # --- Bus cycle state machine ---
        with m.FSM():
            with m.State("IDLE"):
                with m.If(bus_active):
                    # Latch control signals at cycle start
                    m.d.sync += [
                        latched_a1.eq(a1_s),
                        latched_rw.eq(rw_s),
                    ]
                    with m.If(rw_s):
                        # CPU read cycle — drive data bus immediately
                        m.d.comb += d_buf.oe.eq(1)
                        with m.If(a1_s):
                            m.d.comb += d_buf.o.eq(rx_data)
                        with m.Else():
                            m.d.comb += d_buf.o.eq(status)
                        m.next = "READ_HOLD"
                    with m.Else():
                        # CPU write cycle — wait for data
                        m.next = "WRITE_HOLD"

            with m.State("READ_HOLD"):
                # Continue driving data bus until bus cycle ends
                m.d.comb += d_buf.oe.eq(1)
                with m.If(latched_a1):
                    m.d.comb += d_buf.o.eq(rx_data)
                with m.Else():
                    m.d.comb += d_buf.o.eq(status)

                with m.If(~bus_active):
                    # Cycle complete: if CPU read the data register, clear RDRF
                    with m.If(latched_a1 & rx_valid):
                        m.d.sync += rx_valid.eq(0)
                    m.next = "IDLE"

            with m.State("WRITE_HOLD"):
                # Continuously sample write data while bus is active
                m.d.sync += latched_wr_data.eq(d_buf.i)

                with m.If(~bus_active):
                    # Cycle complete: if data register write, latch to TX holding register
                    with m.If(latched_a1 & ~tx_valid):
                        m.d.sync += [
                            tx_data.eq(latched_wr_data),
                            tx_valid.eq(1),
                        ]
                    # Track overflow when CPU writes while TX is still busy
                    with m.If(latched_a1 & tx_valid):
                        m.d.sync += self.rx_overflow.eq(self.rx_overflow + 1)
                    # Control register write (A1=0): only master reset and RIE matter, the
                    # data format and clock divider are meaningless for a USB bridge
                    with m.If(~latched_a1):
                        with m.If(latched_wr_data[0:2] == 0b11):
                            m.d.comb += master_reset.eq(1)
                        with m.Else():
                            m.d.sync += rie.eq(latched_wr_data[7])
                    m.next = "IDLE"

        return m


class ACIA6850Interface:
    """Host-side interface to the MC6850 ACIA emulator.

    Provides async read/write/flush methods, mirroring the UARTInterface pattern.
    """

    def __init__(self, logger: logging.Logger, assembly: AbstractAssembly, *,
                 d:   tuple[GlasgowPin, ...] | None,
                 cs:  GlasgowPin | None,
                 a1:  GlasgowPin | None,
                 rw:  GlasgowPin | None,
                 e:   GlasgowPin | None,
                 irq: GlasgowPin | None):
        self._logger = logger
        self._level  = logging.DEBUG if self._logger.name == __name__ else logging.TRACE

        ports = assembly.add_port_group(d=d, cs=cs, a1=a1, rw=rw, e=e, irq=irq)

        # Pull CS high (inactive) and E low (inactive) by default,
        # so the bus is idle when the 68000 isn't addressing us
        if cs is not None:
            assembly.use_pulls({cs: "high"})
        if e is not None:
            assembly.use_pulls({e: "low"})

        component = assembly.add_submodule(ACIA6850Component(ports))
        self._pipe = assembly.add_inout_pipe(component.o_stream, component.i_stream)
        self._rx_overflow = assembly.add_ro_register(component.rx_overflow)
        self._flags       = assembly.add_ro_register(component.flags)
        self._e_edges     = assembly.add_ro_register(component.e_edges)
        self._bus_cycles  = assembly.add_ro_register(component.bus_cycles)

    def _log(self, message, *args):
        self._logger.log(self._level, "ACIA: " + message, *args)

    async def read(self, length: int, *, flush=True) -> memoryview:
        """Read bytes sent by the 68000 (TX data register writes)."""
        self._log("rx len=%d", length)
        if flush:
            await self.flush()
        data = await self._pipe.recv(length)
        self._log("rx data=<%s>", dump_hex(data))
        return data

    async def read_all(self, *, flush=True) -> memoryview:
        """Read all buffered bytes from the 68000, but no less than one byte."""
        self._log("rx all")
        if flush:
            await self.flush()
        if not self._pipe.readable:
            data = await self._pipe.recv(1)
        else:
            data = await self._pipe.recv(self._pipe.readable)
        self._log("rx data=<%s>", dump_hex(data))
        return data

    async def write(self, data: bytes | bytearray | memoryview, *, flush=False):
        """Send bytes to the 68000 (available via RX data register read)."""
        data = memoryview(data)
        self._log("tx data=<%s>", dump_hex(data))
        await self._pipe.send(data)
        if flush:
            await self.flush()

    async def flush(self):
        """Flush all buffered data to the FPGA."""
        self._log("tx flush")
        await self._pipe.flush()

    async def monitor(self, *, interval=1.0):
        """Periodically log overflow statistics."""
        cur_overflow = 0
        while True:
            new_overflow = await self._rx_overflow.get()
            delta = new_overflow - cur_overflow
            if new_overflow < cur_overflow:
                delta += 1 << 16
            if delta > 0:
                self._logger.warning("%d bytes potentially delayed due to back-pressure", delta)
            cur_overflow = new_overflow
            await self._log_state()
            await asyncio.sleep(interval)

    async def _log_state(self):
        """Log target/ACIA state whenever it changes (E edges are only reported as moving or not)."""
        flags      = await self._flags.get()
        e_edges    = await self._e_edges.get()
        bus_cycles = await self._bus_cycles.get()
        state = (flags, e_edges != getattr(self, "_last_e_edges", e_edges),
                 bus_cycles != getattr(self, "_last_bus_cycles", bus_cycles))
        if state != getattr(self, "_last_state", None):
            self._logger.info("state: target=%s RIE=%d RDRF=%d E=%s bus cycles=%s",
                "off" if flags & 4 else "on", (flags >> 1) & 1, flags & 1,
                "running" if state[1] else "still", "active" if state[2] else "idle")
        self._last_state, self._last_e_edges, self._last_bus_cycles = state, e_edges, bus_cycles


class ACIA6850Applet(GlasgowAppletV2):
    logger = logging.getLogger(__name__)
    help = "emulate MC6850 ACIA on 68HC000 debug port"
    description = """
    Emulate a Motorola MC6850 ACIA (Asynchronous Communications Interface Adapter) on a 68HC000
    parallel debug port, bridging the 68000 system's bus interface to USB.

    This allows connecting to a 68000 system's debug/monitor firmware using a modern PC, without
    needing an actual 6850 chip. The Glasgow FPGA responds to bus cycles on the debug port
    connector just as a real 6850 would, while shuttling data to/from the host over USB.

    The active bus cycle is defined by ACI3EN (active-low chip select) combined with E (active-high
    bus enable). R/W selects the transfer direction, and A1 selects between status/control and
    data registers.

    Connect Glasgow port A (pins 0-7) to the 8-bit data bus D0-D7, and Glasgow port B pins to
    the control signals.
    """

    @classmethod
    def add_build_arguments(cls, parser, access):
        super().add_build_arguments(parser, access)

        access.add_pins_argument(parser, "d",   width=8, default=True)
        access.add_pins_argument(parser, "cs",  default=True)   # ACI3EN~
        access.add_pins_argument(parser, "a1",  default=True)   # A1
        access.add_pins_argument(parser, "rw",  default=True)   # R/W
        access.add_pins_argument(parser, "e",   default=True)   # E
        access.add_pins_argument(parser, "irq", default=True)   # I5~

    def build(self, args):
        with self.assembly.add_applet(self):
            self.assembly.use_voltage(args.voltage)
            self.acia_iface = ACIA6850Interface(self.logger, self.assembly,
                d=args.d, cs=args.cs, a1=args.a1, rw=args.rw, e=args.e, irq=args.irq)

    @classmethod
    def add_setup_arguments(cls, parser):
        pass  # No baud rate or other configuration needed

    async def setup(self, args):
        pass  # No runtime setup; the ACIA is always active

    @classmethod
    def add_run_arguments(cls, parser):
        p_operation = parser.add_subparsers(dest="operation", metavar="OPERATION")

        p_tty = p_operation.add_parser(
            "tty", help="connect ACIA to stdin/stdout")
        p_tty.add_argument(
            "-s", "--stream", action="store_true", default=False,
            help="continue reading from I/O port even after EOF on stdin")

        p_pty = p_operation.add_parser(
            "pty", help="connect ACIA to a pseudo-terminal device file")

        p_socket = p_operation.add_parser(
            "socket", help="connect ACIA to a socket")
        ServerEndpoint.add_argument(p_socket, "endpoint")

    async def _forward_fd(self, in_fileno, out_fileno, *, stream=False):
        async def forward_out():
            quit = 0
            while True:
                data = await asyncio.get_event_loop().run_in_executor(None,
                    lambda: os.read(in_fileno, 1024))
                if len(data) == 0:
                    if not stream:
                        raise EOFError
                    # stdin is exhausted; keep receiving from the 68000 but stop polling it
                    return

                if os.isatty(in_fileno):
                    match (quit, data):
                        case (0, b"~"):
                            quit = 1
                            continue
                        case (1, b"."):
                            raise EOFError
                        case (1, _):
                            quit = 0
                            data = b"~" + data

                await self.acia_iface.write(data, flush=True)

        async def forward_in():
            while True:
                data = await self.acia_iface.read_all(flush=False)
                await asyncio.get_event_loop().run_in_executor(None,
                    lambda data=data: os.write(out_fileno, data))

        try:
            async with asyncio.TaskGroup() as group:
                group.create_task(self.acia_iface.monitor())
                group.create_task(forward_out())
                group.create_task(forward_in())
        except* EOFError:
            pass

    async def _run_tty(self, *, stream):
        in_fileno  = sys.stdin.fileno()
        out_fileno = sys.stdout.fileno()

        if os.isatty(in_fileno) and os.name != "nt":
            import termios

            old_stdin_attrs = termios.tcgetattr(sys.stdin)
            [iflag, oflag, cflag, lflag, ispeed, ospeed, cc] = old_stdin_attrs
            lflag &= ~(termios.ECHO | termios.ICANON | termios.ISIG)
            iflag &= ~termios.ICRNL
            cc[termios.VMIN] = 1
            new_stdin_attrs = [iflag, oflag, cflag, lflag, ispeed, ospeed, cc]
            termios.tcsetattr(in_fileno, termios.TCSADRAIN, new_stdin_attrs)

            self.logger.info("running on a TTY; enter `~` then `.` to quit")
            try:
                await self._forward_fd(in_fileno, out_fileno, stream=stream)
            finally:
                termios.tcsetattr(in_fileno, termios.TCSADRAIN, old_stdin_attrs)
        else:
            await self._forward_fd(in_fileno, out_fileno, stream=stream)

    async def _run_pty(self):
        import pty

        primary, secondary = pty.openpty()
        print(os.ttyname(secondary))

        await self._forward_fd(in_fileno=primary, out_fileno=primary)

    async def _run_socket(self, sock_addr):
        endpoint = await ServerEndpoint("socket", self.logger, sock_addr)

        async def forward_out():
            while True:
                try:
                    data = await endpoint.recv()
                except EOFError:
                    continue
                await self.acia_iface.write(data, flush=True)

        async def forward_in():
            while True:
                data = await self.acia_iface.read_all(flush=False)
                await endpoint.send(data)

        async with asyncio.TaskGroup() as group:
            group.create_task(self.acia_iface.monitor())
            group.create_task(forward_out())
            group.create_task(forward_in())

    async def run(self, args):
        match args.operation:
            case None:
                await self._run_tty(stream=False)
            case "tty":
                await self._run_tty(stream=args.stream)
            case "pty":
                await self._run_pty()
            case "socket":
                await self._run_socket(args.endpoint)

    @classmethod
    def tests(cls):
        return None
