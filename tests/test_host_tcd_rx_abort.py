"""RX abort regressions using the real LitePCIe writer and RX CDC queues."""
import unittest
from types import SimpleNamespace

from migen import *
from migen.sim import run_simulation
from litex.gen import LiteXModule
from litex.soc.interconnect import stream
from litepcie.common import request_layout
from litepcie.frontend.dma import LitePCIeDMAWriter

from gateware.fpga_host_descriptor_table import FPGAHostDescriptorTable
from gateware.LimeDFB.host_tcd_rx.src.host_tcd_rx import HostTCDRX


class AbortHarness(LiteXModule):
    def __init__(self, timeout=1000):
        self.capture = Signal(reset=0)
        self.bus_stall = Signal()
        self.flush_stall = Signal()
        self.bus_error = Signal()
        self.host = h = FPGAHostDescriptorTable(0, depth=4, dma_table_depth=4,
            split_size=128, max_channels=2, with_payload_commands=True,
            payload_block_samples=32, with_abort=True, abort_timeout=timeout,
            bus_timeout=16)
        self.rx = r = HostTCDRX(None, rx_stream_en=self.capture,
            s_clk_domain='afe', sink_width=64, source_width=64,
            slot_samples=32, completion_depth=4, command_depth=4, instantiate_rtl=False)
        self.slot_writes = Signal(16)
        self.sync.afe += If(r.ready_slots.sink.valid & r.ready_slots.sink.ready,
            self.slot_writes.eq(self.slot_writes + 1))
        port = SimpleNamespace(source=stream.Endpoint(request_layout(64, 64)), channel=0)
        endpoint = SimpleNamespace(phy=SimpleNamespace(data_width=64, max_payload_size=128, id=0))
        self.writer = w = LitePCIeDMAWriter(endpoint, port, table_depth=4, address_width=64)
        # CSR banks normally collect these fragments. Include their field
        # decoding and device-write logic without a CPU CSR bus in simulation.
        for csr in h.get_csrs() + r.get_csrs() + w.get_csrs():
            self.get_fragment_for_csr(csr)
        self.port = port.source
        b = h.bus
        transfer = b.cyc & b.stb & ~self.bus_stall & ~self.bus_error
        self.comb += [b.ack.eq(transfer), b.err.eq(b.cyc & self.bus_error),
            b.dat_r.eq(w._enable.storage),
            h.command.connect(r.command), h.payload_iq12.eq(r.active_iq12),
            h.child_retired.eq(w.table.source.valid & w.table.source.ready),
            r.child_retired.eq(h.child_retired), r.abort.eq(h.rx_abort),
            r.capture_inhibit.eq(h.rx_capture_hold),
            h.rx_abort_ack.eq(r.abort_ack & ~self.flush_stall),
            r.flush_allowed.eq((~self.capture | h.rx_capture_hold) & ~h.busy.status & ~w.enable),
            r.source.connect(w.sink, keep={'valid', 'ready', 'data', 'last'}),
            w.table.we.re.eq(transfer & b.we & (b.adr == h.DMA_WE//4)),
            w.table.we.storage.eq(b.dat_w),
            w.table.reset.re.eq(transfer & b.we & (b.adr == h.DMA_RESET//4)),
            w.table.reset.storage.eq(1)]
        self.sync += If(transfer & b.we,
            Case(b.adr, {
                h.DMA_ENABLE//4: w._enable.storage[0].eq(b.dat_w[0]),
                h.DMA_VALUE_FLAGS//4: w.table.value.storage[32:].eq(b.dat_w),
                h.DMA_VALUE_ADDRESS//4: w.table.value.storage[:32].eq(b.dat_w),
                h.DMA_LOOP_PROG_N//4: w.table.loop_prog_n.storage.eq(b.dat_w[0]),
            }))

    def get_fragment_for_csr(self, csr):
        if hasattr(csr, "get_fragment"):
            csr.finalize(32, "big")
            self._fragment += csr.get_fragment()


class AbortTests(unittest.TestCase):
    def write(self, csr, value):
        yield csr.storage.eq(value)
        yield csr.re.eq(1)
        yield
        yield csr.re.eq(0)
        yield

    def wait(self, condition, message, cycles=600):
        for _ in range(cycles):
            if (yield condition):
                return
            yield
        self.fail(message)

    def setup_stream(self, d, length=512, loop=False):
        h = d.host
        yield d.port.ready.eq(1)
        yield d.rx.slot_command.ready.eq(1)
        yield d.rx.flush.storage.eq(0)
        for _ in range(20):
            yield
        yield d.capture.eq(1)
        for csr, val in ((h.channel_count, 1), (h.bytes_per_channel, length),
                         (h.address_index, 0), (h.address_low, 0x1000),
                         (h.address_write, 1), (h.submit, 1)):
            yield from self.write(csr, val)
        yield from self.wait(h.submit_status.status[1], 'submission failed')
        if loop:
            yield from self.write(h.loop_prog_n, 1)
        yield from self.write(h.enable, 1)
        yield from self.wait(h.outstanding.status != 0, 'no descriptor issued')

    def check_clean(self, d):
        h, r, w = d.host, d.rx, d.writer
        yield from self.wait(h.stop_status.status[2], 'abort did not complete')
        self.assertEqual((yield h.stop_status.status), 5)
        self.assertEqual((yield h.busy.status), 0)
        self.assertEqual((yield h.level.status), 0)
        self.assertEqual((yield h.outstanding.status), 0)
        self.assertEqual((yield w.enable), 0)
        self.assertEqual((yield w.table.level.status), 0)
        self.assertEqual((yield r.reserved.status), 0)
        self.assertEqual((yield r.level.status), 0)
        self.assertEqual((yield r.fatal), 0)
        self.assertEqual((yield r.source.valid), 0)
        self.assertEqual((yield r.status.status) & 3, 1)
        self.assertEqual((yield r.flush.storage), 1)
        self.assertEqual((yield h.rx_abort), 0)
        self.assertEqual((yield h.rx_capture_hold), 1)

    def block(self, d, tick=100, words=4):
        r = d.rx
        # Publish one full acquisition slot; the VHDL RAM is covered separately.
        posted = (yield d.slot_writes)
        yield r.ready_slots.sink.tick.eq(tick)
        yield r.ready_slots.sink.valid.eq(1)
        yield from self.wait(d.slot_writes != posted, 'slot queue full')
        yield r.ready_slots.sink.valid.eq(0)
        yield from self.wait(r.slot_command.valid, 'no slot command')
        yield
        for i in range(words):
            yield r.formatted.valid.eq(1)
            yield r.formatted.data.eq(sum((tick+i*4+k) << (64*k) for k in range(4)))
            yield from self.wait(r.formatted.ready, 'formatter blocked')
            yield
        yield r.formatted.valid.eq(0)

    def test_starved_abort_and_restart(self):
        for partial in (False, True):
            with self.subTest(partial=partial):
                d = AbortHarness()
                def bench():
                    yield from self.setup_stream(d)
                    if partial:
                        yield from self.block(d)
                        for _ in range(40): yield
                        self.assertGreater((yield d.rx.reserved.status), 0)
                    yield from self.write(d.host.enable, 0)
                    yield from self.check_clean(d)
                    # No old work may reappear while capture's external enable remains high.
                    for _ in range(30): yield
                    self.assertEqual((yield d.rx.status.status) & 3, 1)
                    yield from self.write(d.rx.epoch, 42)
                    yield from self.setup_stream(d, 128)
                    yield from self.block(d, 1000)
                    yield from self.wait(d.rx.level.status == 1, 'new parent did not complete')
                    yield from self.write(d.rx.snapshot, 1)
                    self.assertEqual((yield d.rx.words[0].status), 42)
                    self.assertEqual((yield d.rx.words[14].status), 1000)
                    self.assertEqual((yield d.host.completed_total.status), 1)
                    self.assertEqual((yield d.rx.fatal), 0)
                run_simulation(d, bench(), clocks={'sys': 10, 'afe': 14})

    def test_graceful_stop_still_waits_for_samples(self):
        d = AbortHarness()
        def bench():
            yield from self.setup_stream(d, 128)
            yield from self.write(d.host.stop_mode, 1)
            yield from self.write(d.host.enable, 0)
            for _ in range(40): yield
            self.assertEqual((yield d.host.busy.status), 1)
            self.assertEqual((yield d.host.stop_status.status[1]), 0)
            yield from self.block(d)
            yield from self.wait(d.host.busy.status == 0, 'drain did not finish')
            self.assertEqual((yield d.rx.level.status), 1)
            self.assertEqual((yield d.host.stop_status.status), 1)
            self.assertEqual((yield d.host.stop_mode.storage), 1)
        run_simulation(d, bench(), clocks={'sys': 10, 'afe': 14})

    def test_active_pcie_request_and_timeout_retry(self):
        for release in (True, False):
            with self.subTest(release=release):
                d = AbortHarness(timeout=160)
                def bench():
                    yield from self.setup_stream(d)
                    yield d.port.ready.eq(0)
                    yield from self.block(d)
                    yield from self.wait(d.port.valid, 'no PCIe request')
                    yield from self.write(d.host.enable, 0)
                    for _ in range(25): yield
                    self.assertEqual((yield d.host.stop_status.status[1]), 1)
                    self.assertEqual((yield d.host.rx_abort), 0)
                    if not release:
                        yield from self.wait(d.host.stop_status.status[3], 'no timeout')
                        self.assertEqual((yield d.host.stop_status.status) >> 4, 3)
                        self.assertEqual((yield d.host.busy.status), 1)
                        yield from self.write(d.host.enable, 1)
                        for _ in range(5): yield
                        self.assertEqual((yield d.writer.enable), 0)
                        self.assertEqual((yield d.host.stop_status.status[3]), 1)
                        self.assertEqual((yield d.host.stop_status.status[1]), 0)
                    yield d.port.ready.eq(1)
                    if not release:
                        for _ in range(8): yield
                        yield from self.write(d.host.enable, 0)
                    yield from self.check_clean(d)
                run_simulation(d, bench(), clocks={'sys': 10, 'afe': 14})

    def test_abort_flush_timeout(self):
        d = AbortHarness(timeout=100)
        def bench():
            yield from self.setup_stream(d)
            yield d.flush_stall.eq(1)
            yield from self.write(d.host.enable, 0)
            yield from self.wait(d.host.stop_status.status[3], 'no flush timeout')
            self.assertEqual((yield d.host.stop_status.status) >> 4, 6)
            self.assertEqual((yield d.host.busy.status), 1)
            yield d.flush_stall.eq(0)
            yield from self.write(d.host.enable, 0)
            yield from self.check_clean(d)
        run_simulation(d, bench(), clocks={'sys': 10, 'afe': 14})

    def test_abort_finishes_current_bus_transaction(self):
        d = AbortHarness()
        def bench():
            yield from self.setup_stream(d)
            # Catch a subsequent commit before allowing its acknowledgement.
            yield d.bus_stall.eq(1)
            yield from self.wait(d.host.bus.cyc, 'no transaction to stall')
            address = (yield d.host.bus.adr)
            value = (yield d.host.bus.dat_w)
            yield from self.write(d.host.enable, 0)
            for _ in range(5):
                self.assertEqual((yield d.host.bus.cyc), 1)
                self.assertEqual((yield d.host.bus.adr), address)
                self.assertEqual((yield d.host.bus.dat_w), value)
                yield
            yield d.bus_stall.eq(0)
            yield from self.check_clean(d)
        run_simulation(d, bench(), clocks={'sys': 10, 'afe': 14})

    def test_abort_from_fault_and_repeated_stop(self):
        d = AbortHarness()
        def bench():
            yield from self.setup_stream(d)
            # A bus error during a descriptor transaction faults the sequencer.
            yield d.bus_error.eq(1)
            yield from self.wait(d.host.fatal, 'sequencer did not fault')
            yield d.bus_error.eq(0)
            yield from self.write(d.host.enable, 0)
            yield from self.check_clean(d)
            self.assertEqual((yield d.host.fatal), 0)
            yield from self.write(d.host.enable, 0)
            yield from self.wait(d.host.stop_status.status[1], 'repeat stop not accepted')
            yield from self.check_clean(d)
        run_simulation(d, bench(), clocks={'sys': 10, 'afe': 14})

    def test_abort_cancels_staging_and_loop_mode(self):
        for staging in (True, False):
            with self.subTest(staging=staging):
                d = AbortHarness()
                def bench():
                    h = d.host
                    if staging:
                        yield from self.write(h.bytes_per_channel, 128)
                        yield from self.write(h.address_low, 0x1000)
                        yield from self.write(h.address_write, 1)
                        yield from self.write(h.submit, 1)
                        self.assertEqual((yield h.submitting), 1)
                    else:
                        yield from self.setup_stream(d, loop=True)
                        self.assertEqual((yield h.loop_mode), 1)
                    yield from self.write(h.enable, 0)
                    yield from self.check_clean(d)
                    self.assertEqual((yield h.submitting), 0)
                    self.assertEqual((yield h.addresses_written.status), 0)
                    self.assertEqual((yield h.loop_prog_n.storage), 0)
                run_simulation(d, bench(), clocks={'sys': 10, 'afe': 14})

    def test_abort_bus_failure_preserves_buffers_and_can_retry(self):
        d = AbortHarness()
        def bench():
            yield from self.setup_stream(d)
            yield d.bus_stall.eq(1)
            yield from self.write(d.host.enable, 0)
            yield from self.wait(d.host.stop_status.status[3], 'no bus timeout')
            self.assertEqual((yield d.host.stop_status.status) >> 4, 2)
            self.assertEqual((yield d.host.stop_status.status[0]), 0)
            self.assertEqual((yield d.host.busy.status), 1)
            self.assertEqual((yield d.host.rx_abort), 0)
            yield d.bus_stall.eq(0)
            yield from self.write(d.host.enable, 0)
            yield from self.check_clean(d)
        run_simulation(d, bench(), clocks={'sys': 10, 'afe': 14})

    def test_mode_change_during_abort_does_not_cancel_cleanup(self):
        d = AbortHarness()
        def bench():
            yield from self.setup_stream(d)
            yield d.flush_stall.eq(1)
            yield from self.write(d.host.enable, 0)
            yield from self.wait(d.host.rx_abort, 'abort did not reach flush')
            yield from self.write(d.host.stop_mode, 1)
            self.assertEqual((yield d.host.stop_status.status[1]), 1)
            yield d.flush_stall.eq(0)
            yield from self.check_clean(d)
            self.assertEqual((yield d.host.stop_mode.storage), 1)
        run_simulation(d, bench(), clocks={'sys': 10, 'afe': 14})

    def test_mode_change_during_drain_requires_new_stop_write(self):
        d = AbortHarness()
        def bench():
            yield from self.setup_stream(d)
            yield from self.write(d.host.stop_mode, 1)
            yield from self.write(d.host.enable, 0)
            for _ in range(10): yield
            yield from self.write(d.host.stop_mode, 0)
            for _ in range(20): yield
            self.assertEqual((yield d.host.busy.status), 1)
            self.assertEqual((yield d.host.stop_status.status[1]), 0)
            yield from self.write(d.host.enable, 0)
            yield from self.check_clean(d)
        run_simulation(d, bench(), clocks={'sys': 10, 'afe': 14})

    def test_stop_mode_survives_enable_writes(self):
        d = AbortHarness()
        def bench():
            yield from self.write(d.host.stop_mode, 1)
            yield from self.setup_stream(d, 128)
            self.assertEqual((yield d.host.stop_mode.storage), 1)
            yield from self.write(d.host.enable, 0)
            for _ in range(10): yield
            self.assertEqual((yield d.host.stop_mode.storage), 1)
            self.assertEqual((yield d.host.stop_status.status[1]), 0)
            yield from self.block(d)
            yield from self.wait(d.host.busy.status == 0, 'drain did not finish')
            self.assertEqual((yield d.host.stop_mode.storage), 1)
        run_simulation(d, bench(), clocks={'sys': 10, 'afe': 14})

    def test_flush_release_does_not_restart_capture_after_abort(self):
        d = AbortHarness()
        def bench():
            yield from self.setup_stream(d)
            yield from self.write(d.host.enable, 0)
            yield from self.check_clean(d)
            # External RX enable remains high, as after a sample-starved stop.
            self.assertEqual((yield d.capture), 1)
            yield from self.write(d.rx.flush, 0)
            yield from self.wait(d.rx.status.status[0] == 0, 'flush cannot release while stopped')
            for _ in range(20): yield
            self.assertEqual((yield d.rx.soft_reset), 0)
            self.assertEqual((yield d.rx.status.status[1]), 0)
            self.assertEqual((yield d.host.rx_capture_hold), 1)
            self.assertEqual((yield d.host.enable.storage), 0)
            self.assertEqual((yield d.writer.enable), 0)
            # An additional stop after software released flush must flush again.
            yield from self.write(d.host.enable, 0)
            yield from self.wait(d.host.stop_status.status[1], 'repeat abort not accepted')
            yield from self.check_clean(d)
        run_simulation(d, bench(), clocks={'sys': 10, 'afe': 14})

    def test_software_flush_still_blocked_during_active_dma(self):
        d = AbortHarness()
        def bench():
            yield from self.setup_stream(d)
            yield from self.write(d.rx.flush, 1)
            for _ in range(20): yield
            self.assertEqual((yield d.rx.soft_reset), 0)
            self.assertEqual((yield d.rx.status.status[4]), 1)
            self.assertEqual((yield d.host.rx_capture_hold), 0)
            self.assertEqual((yield d.writer.enable), 1)
            yield from self.write(d.rx.flush, 0)
            yield from self.write(d.host.enable, 0)
            yield from self.check_clean(d)
        run_simulation(d, bench(), clocks={'sys': 10, 'afe': 14})

    def test_existing_software_flush_before_enable_after_abort(self):
        d = AbortHarness()
        def bench():
            h, r = d.host, d.rx
            yield d.port.ready.eq(1)
            yield r.slot_command.ready.eq(1)
            # TRXLooperTCD::Prepare waits for flush release BEFORE submitting
            # descriptors or enabling HostTCD. Repeat that ordering after abort.
            for epoch, iq12 in ((41, 0), (42, 1), (43, 0)):
                yield d.capture.eq(0)
                yield from self.write(r.flush, 1)
                yield from self.wait(r.status.status[0], 'software flush not acknowledged')
                yield from self.write(r.iq12, iq12)
                yield from self.write(r.channel_map, 0xe4)
                yield from self.write(r.epoch, epoch)
                yield from self.write(r.flush, 0)
                yield from self.wait(r.status.status[0] == 0,
                    'existing software cannot release flush before enable')
                self.assertEqual((yield h.enable.storage), 0)
                self.assertEqual((yield r.status.status[1]), 0)
                length = 96 if iq12 else 128
                for csr, val in ((h.loop_prog_n, 0), (h.reset, 1),
                                 (h.split_size, length), (h.channel_count, 1),
                                 (h.bytes_per_channel, length), (h.address_index, 0),
                                 (h.address_low, 0x1000), (h.address_write, 1),
                                 (h.submit, 1)):
                    yield from self.write(csr, val)
                yield from self.wait(h.submit_status.status[1], 'submission rejected')
                yield from self.write(h.enable, 1)
                yield d.capture.eq(1)
                yield from self.wait(h.outstanding.status != 0, 'descriptor not issued')
                yield from self.block(d, tick=epoch*100, words=3 if iq12 else 4)
                yield from self.wait(r.level.status == 1, 'new parent did not complete')
                yield from self.write(r.snapshot, 1)
                self.assertEqual((yield r.words[0].status), epoch)
                self.assertEqual((yield r.words[1].status), 0)
                self.assertEqual(((yield r.words[2].status) >> 8) & 1, iq12)
                self.assertEqual((yield r.words[18].status), 32)
                self.assertEqual((yield r.words[19].status), length)
                yield from self.write(h.enable, 0)
                yield from self.check_clean(d)
        run_simulation(d, bench(), clocks={'sys': 10, 'afe': 14})

    def test_default_stop_mode(self):
        for abort in (False, True):
            h = FPGAHostDescriptorTable(0, with_payload_commands=abort, with_abort=abort)
            def bench():
                self.assertEqual((yield h.enable.storage), 0)
                self.assertEqual(len(h.enable.storage), 1)
                if abort:
                    self.assertEqual((yield h.stop_mode.storage), 0)
                yield
                self.assertEqual((yield h.busy.status), 0)
                self.assertEqual((yield h.rx_abort), 0)
            run_simulation(h, bench())

    def test_existing_csr_offsets(self):
        h = FPGAHostDescriptorTable(0, with_payload_commands=True, with_abort=True)
        names = [c.name for c in h.get_csrs()]
        self.assertEqual(names.index('enable')*4, 0x34)
        self.assertEqual(names.index('ring_size')*4, 0x68)
        self.assertEqual(names.index('stop_status')*4, 0x6c)
        self.assertEqual(names.index('stop_mode')*4, 0x70)


if __name__ == '__main__':
    unittest.main()
