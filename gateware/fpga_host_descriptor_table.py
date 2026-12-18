#
# This file is part of LimeSDR_GW.
#
# SPDX-License-Identifier: Apache-2.0

from migen import *
from migen.genlib.coding import PriorityEncoder

from litex.gen import *
from litex.soc.interconnect import stream, wishbone
from litex.soc.interconnect.csr import *


class FPGAHostDescriptorTable(LiteXModule):
    """Version 2 multi-channel parent table and LitePCIe RX CSR sequencer.

    Each parent describes equal-length channel ranges. Logical blocks visit channels in order;
    each channel block is fragmented at 4 KiB boundaries. Payload must already follow this order.
    With with_payload_commands=True, an ordered, backpressured child command stream is provided
    for a separate channel payload scheduler. This module never separates or timestamps samples.

    Fill parents in program mode, then optionally select loop mode while stopped. RX abort-capable
    builds default to abort-on-stop, quiescing the native writer and clearing descriptor/payload
    state without more samples. Graceful drain remains selectable; other builds default to drain.
    """

    VERSION = 2
    INVALID = 1 << 0
    FULL = 1 << 1
    LOOP_WRITE = 1 << 2
    BAD_CHUNK = 1 << 3
    BUS_ERROR = 1 << 4
    UNEXPECTED_RETIRE = 1 << 5
    RESET_BUSY = 1 << 6
    MODE_BUSY = 1 << 7
    MISSING_ADDRESS = 1 << 8
    STAGING_BUSY = 1 << 9
    BAD_INDEX = 1 << 10

    DMA_ENABLE = 0x00
    DMA_VALUE_FLAGS = 0x04
    DMA_VALUE_ADDRESS = 0x08
    DMA_WE = 0x0c
    DMA_LOOP_PROG_N = 0x10
    DMA_RESET = 0x1c

    def __init__(self, dma_base, depth=16, dma_table_depth=256,
                 split_size=2048, alignment=32, bus_timeout=1024,
                 max_channels=16, with_payload_commands=False, payload_block_samples=0,
                 load_only=False, capability_flags=0, tx_buffer_samples=0, tx_streaming=False,
                 tx_buffer_slots=2, with_abort=False, abort_timeout=1 << 24):
        if with_abort and (not with_payload_commands or tx_buffer_samples):
            raise ValueError("RX abort requires RX payload commands")
        if abort_timeout < 4:
            raise ValueError("abort_timeout must be at least four clocks")
        if tx_buffer_samples and not 2 <= tx_buffer_slots <= 16:
            raise ValueError("TX buffer slots must be from 2 through 16")
        if not 2 <= depth <= 65535 or dma_table_depth < 1:
            raise ValueError("Invalid descriptor table depth")
        if not 1 <= max_channels <= 16:
            raise ValueError("max_channels must be between 1 and 16")
        if alignment < 4 or alignment & (alignment - 1):
            raise ValueError("Alignment must be a power of two, at least 4 bytes")
        if not 0 < split_size < (1 << 24) or split_size % alignment:
            raise ValueError("Default split size must fit 24 bits and be aligned")
        if dma_base % 4 or bus_timeout < 2:
            raise ValueError("Invalid DMA CSR base or bus timeout")

        self.bus = bus = wishbone.Interface(data_width=32, address_width=32, addressing="word")
        # Optional acquisition-path contract. Existing sequencer-only users keep
        # the unrestricted v2 ABI. Change format only while both paths are reset.
        self.payload_iq12 = Signal()
        self.child_retired = child_retired = Signal()
        self.irq = Signal()
        slot_bits = bits_for(depth - 1)
        channel_bits = max(1, bits_for(max_channels - 1))

        # Version 2 CSR ABI, 32-bit words. Explicit high/low addresses avoid CSR word-order ambiguity.
        self.version = CSRStatus(32, name="version")                              # 0x00
        self.capabilities = CSRStatus(32, name="capabilities")                    # 0x04
        self.channel_count = CSRStorage(5, reset=1, name="channel_count")         # 0x08
        self.bytes_per_channel = CSRStorage(32, name="bytes_per_channel")         # 0x0c
        self.flags = CSRStorage(2, reset=2, name="flags", description=
            "Bit 0 disables parent IRQ; bit 1 disables early-last termination (required for multi-channel parents).")
        self.address_index = CSRStorage(5, name="address_index")                  # 0x14
        self.address_high = CSRStorage(32, name="address_high")                   # 0x18
        self.address_low = CSRStorage(32, name="address_low")                     # 0x1c
        self.address_write = CSRStorage(1, name="address_write")                  # 0x20
        self.addresses_written = CSRStatus(16, name="addresses_written")          # 0x24
        self.submit = CSRStorage(1, name="submit")                                # 0x28
        self.submit_status = CSRStatus(3, name="submit_status", description=
            "Bit 0: validation/copy busy. Bit 1: last submission accepted. Bit 2: last submission rejected.")
        self.level = CSRStatus(bits_for(depth), name="level")                      # 0x30
        self.enable = CSRStorage(1, reset=0, name="enable", write_from_dev=with_abort,
            description="1=execute; write 0 to stop using STOP_MODE when supported, otherwise drain.")  # 0x34
        self.loop_prog_n = CSRStorage(1, name="loop_prog_n", write_from_dev=True)  # 0x38
        self.reset = CSRStorage(1, name="reset")                                  # 0x3c
        self.split_size = CSRStorage(24, reset=split_size, name="split_size")      # 0x40
        self.completed_total = CSRStatus(32, name="completed_total")              # 0x44
        self.loop_status = CSRStatus(32, name="loop_status")                       # 0x48
        self.errors = CSRStatus(32, name="errors")                                # 0x4c
        self.clear_errors = CSRStorage(32, name="clear_errors")                   # 0x50
        self.busy = CSRStatus(1, name="busy")                                     # 0x54
        self.outstanding = CSRStatus(bits_for(dma_table_depth), name="outstanding")
        self.child_issued = CSRStatus(32, name="child_issued")                     # 0x5c
        self.child_completed = CSRStatus(32, name="child_completed")              # 0x60
        self.rejected = CSRStatus(32, name="rejected")                            # 0x64
        self.ring_size = CSRStatus(bits_for(depth), name="ring_size")              # 0x68
        if with_abort:
            self.stop_status = CSRStatus(8, name="stop_status", description=
                "Bit0=stopped, bit1=aborting, bit2=abort done, bit3=abort failed; "
                "bits7:4=failure stage (1=bus takeover, 2=disable, 3=idle, "
                "4=program mode, 5=table reset, 6=RX flush).")  # 0x6c
            self.stop_mode = CSRStorage(1, reset=0, name="stop_mode", description=
                "0=abort (default), 1=graceful drain. Sampled on an ENABLE=0 write; "
                "mode changes alone do not request stop or alter a stop in progress.")  # 0x70
        enable = self.enable.storage[0]
        abort_pending = Signal()
        abort_busy = Signal()
        abort_done = Signal()
        abort_failed = Signal()
        abort_stage = Signal(4)
        cleanup = Signal()
        self.rx_abort = Signal()       # Force reset until the RX flush handshake completes.
        self.rx_capture_hold = Signal()  # Keep capture stopped until explicit restart.
        self.rx_abort_ack = Signal()   # RX reset and acquisition-domain flush acknowledged.
        if tx_buffer_samples:
            self.timestamp_low = CSRStorage(32, name="timestamp_low")            # 0x6c
            self.timestamp_high = CSRStorage(32, name="timestamp_high")          # 0x70
            self.iq12 = CSRStorage(1, name="iq12")                                # 0x74
            self.buffer_samples = CSRStatus(32, reset=tx_buffer_samples, name="buffer_samples")
            self.buffer_slots = CSRStatus(32, reset=tx_buffer_slots, name="buffer_slots")  # 0x7c
            self.playback_done = Signal()  # Current parent fully loaded, not played.
            self.playback_retired = Signal()
            self.playback_irq = Signal()
            self.parent_command = stream.Endpoint([
                ("length", 32), ("channels", 5), ("timestamp", 64), ("iq12", 1), ("irq_disable", 1)] +
                ([("samples", 32), ("offset", 32), ("sequence", 32), ("parent_last", 1),
                  ("skip", 1), ("parent_samples", 32)] if tx_streaming else []))
            if tx_streaming:
                self.samples_per_channel = CSRStorage(32, name="samples_per_channel")  # 0x80
                self.preparation_ticks = CSRStorage(32, reset=tx_buffer_samples//2, name="preparation_ticks")  # 0x84
                self.current_tick = Signal(64)  # Coherent, bounded-age snapshot from AFE.
                self.payload_reset = Signal()

        self.active = active = Signal()
        self.armed = armed = Signal()
        self.fatal = fatal = Signal()
        self.parent_address = parent_address = Signal(64)  # Current channel base.
        self.parent_length = parent_length = Signal(32)
        self.next_address = next_address = Signal(64)
        self.remaining = remaining = Signal(32)  # Per-channel bytes left, including current block.
        self.chunk_length = chunk_length = Signal(24)
        self.completed = completed = Signal(32)
        self.issued = issued = Signal()
        self.parent_done = parent_done = Signal()
        self.inflight = inflight = Signal(max=dma_table_depth + 1)
        self.loop_mode = loop_mode = Signal()
        self.loop_index = loop_index = Signal(16)
        self.loop_count = loop_count = Signal(16)
        self.current_channel = channel = Signal(channel_bits)
        self.active_channels = channels = Signal(5)
        self.block_offset = block_offset = Signal(32)
        self.accepted = accepted = Signal()
        self.submitting = submitting = Signal()
        active_slot = Signal(slot_bits)
        ring_size = Signal(max=depth + 1)
        irq_disable = Signal()
        last_disable = Signal()

        # A narrow parent queue holds slot references; addresses are read one channel at a time.
        layout = [("slot", slot_bits), ("length", 32), ("channels", 5),
                  ("irq_disable", 1), ("last_disable", 1)]
        if tx_buffer_samples:
            layout += [("timestamp", 64), ("iq12", 1)]
            if tx_streaming: layout += [("samples", 32)]
        self.fifo = fifo = ResetInserter()(stream.SyncFIFO(layout, depth))
        self.fsm = fsm = FSM(reset_state="OFF")
        self.submit_fsm = sfsm = ResetInserter()(FSM(reset_state="IDLE"))
        used_slots = Signal(depth)
        self.slot_encoder = encoder = PriorityEncoder(depth)
        self.comb += encoder.i.eq(~used_slots)

        # Migen memory ports need at least a one-bit address even for a one-channel build.
        staging = Memory(64, max(2, max_channels))
        staging_wr = staging.get_port(write_capable=True)
        staging_rd = staging.get_port()
        addresses = Memory(64, depth * max_channels)
        addresses_wr = addresses.get_port(write_capable=True)
        addresses_rd = addresses.get_port()
        # Observe the committed address copy, rather than CSR staging alone.
        self.debug_address_write = addresses_wr.we
        self.debug_address_index = addresses_wr.adr
        self.debug_address_data = addresses_wr.dat_w
        self.specials += staging, staging_wr, staging_rd, addresses, addresses_wr, addresses_rd

        written = Signal(max_channels)
        validate_channel = Signal(channel_bits)
        reserved_slot = Signal(slot_bits)
        staged_length = Signal(32)
        staged_channels = Signal(5)
        staged_flags = Signal(2)
        last_accepted = Signal()
        last_rejected = Signal()
        reserve = Signal()
        release_reserved = Signal()
        submission_failure = Signal(32)
        reset_requested = self.reset.re & self.reset.storage
        stopped = ~enable & fsm.ongoing("OFF") & ~(abort_pending | abort_busy | abort_failed)
        reset_ok = (reset_requested & stopped & ~submitting & ~abort_failed) | cleanup
        self.comb += sfsm.reset.eq(abort_pending | abort_busy | abort_failed)
        if tx_streaming: self.comb += self.payload_reset.eq(reset_ok)
        mode_busy = self.loop_prog_n.re & (~stopped | submitting |
            (self.loop_prog_n.storage if tx_buffer_samples else Constant(0)))
        mode_changed = self.loop_prog_n.re & stopped & ~submitting & (self.loop_prog_n.storage != loop_mode)
        recycling = fsm.ongoing("RECYCLE") & ~abort_pending
        submit_request = self.submit.re & self.submit.storage & ~(abort_pending | abort_busy | abort_failed)
        address_request = self.address_write.re & self.address_write.storage
        stage_writes = (self.channel_count.re | self.bytes_per_channel.re | self.flags.re |
                        self.address_index.re | self.address_high.re | self.address_low.re | address_request)
        basic_invalid = ((self.channel_count.storage == 0) |
                         (self.channel_count.storage > max_channels) |
                         (self.bytes_per_channel.storage == 0) |
                         ((self.bytes_per_channel.storage & (alignment - 1)) != 0) |
                         ((self.channel_count.storage > 1) & ~self.flags.storage[1]))
        if tx_buffer_samples:
            # Packed IQ12 uses 3 bytes/sample and DMA uses 32-byte beats.
            # Divisibility by 96 guarantees complete samples and complete beats.
            stage_writes = stage_writes | self.timestamp_low.re | self.timestamp_high.re | self.iq12.re
            packed_sum = Signal(6)
            quotient = self.bytes_per_channel.storage[5:]
            self.comb += packed_sum.eq(sum(quotient[i:min(i+2, len(quotient))]
                for i in range(0, len(quotient), 2)))
            divisible = Constant(0)
            for value in range(0, 43, 3):
                divisible = divisible | (packed_sum == value)
            if tx_streaming:
                stage_writes = stage_writes | self.samples_per_channel.re | self.split_size.re
                n = self.samples_per_channel.storage
                basic_invalid = basic_invalid | (n == 0) | ((n & (tx_buffer_samples-1)) != 0) | \
                    (self.bytes_per_channel.storage != Mux(self.iq12.storage, n*3, n*4)) | \
                    (self.split_size.storage != Mux(self.iq12.storage, tx_buffer_samples*3, tx_buffer_samples*4))
                staged_samples = Signal(32)
                self.sync += If(submit_request & ~submitting, staged_samples.eq(n))
                self.comb += fifo.sink.samples.eq(staged_samples)
            else:
                basic_invalid = basic_invalid | Mux(self.iq12.storage,
                    ~divisible | (self.bytes_per_channel.storage > tx_buffer_samples * 3),
                    (self.bytes_per_channel.storage > tx_buffer_samples * 4))
            staged_timestamp = Signal(64)
            staged_iq12 = Signal()
            self.sync += If(submit_request & ~submitting,
                staged_timestamp.eq(Cat(self.timestamp_low.storage, self.timestamp_high.storage)),
                staged_iq12.eq(self.iq12.storage))
            self.comb += [fifo.sink.timestamp.eq(staged_timestamp), fifo.sink.iq12.eq(staged_iq12)]
            # Timed parents execute once; replaying an old timestamp is invalid.
            basic_invalid = basic_invalid | self.loop_prog_n.storage
        if payload_block_samples:
            if payload_block_samples < 32 or payload_block_samples & (payload_block_samples - 1):
                raise ValueError("payload_block_samples must be a power of two, at least 32")
            # A packed block has 3*N bytes. After testing divisibility by N,
            # test the quotient modulo three using its base-four digit sum.
            # This avoids a general divider in the descriptor validation path.
            shift = payload_block_samples.bit_length() - 1
            quotient = self.bytes_per_channel.storage[shift:]
            digit_sum = Signal(7)
            self.comb += digit_sum.eq(sum(quotient[i:min(i+2, len(quotient))]
                for i in range(0, len(quotient), 2)))
            divisible_by_three = Constant(0)
            for value in range(0, 3*((len(quotient)+1)//2)+1, 3):
                divisible_by_three = divisible_by_three | (digit_sum == value)
            basic_invalid = basic_invalid | Mux(self.payload_iq12,
                ((self.bytes_per_channel.storage & (payload_block_samples-1)) != 0) | ~divisible_by_three,
                (self.bytes_per_channel.storage & (payload_block_samples*4-1)) != 0)
        checked_address_invalid = (((staging_rd.dat_r & (alignment - 1)) != 0) |
            ((Cat(staging_rd.dat_r, Constant(0, 1)) + staged_length) > (1 << 64)))
        bad_chunk = (self.split_size.storage == 0) | ((self.split_size.storage & (alignment - 1)) != 0)
        if tx_streaming: bad_chunk = Constant(0)  # Validated/snapshotted per submitted parent.
        if payload_block_samples:
            bad_chunk = bad_chunk | (self.split_size.storage != Mux(self.payload_iq12,
                payload_block_samples * 3, payload_block_samples * 4))

        self.comb += [
            self.version.status.eq(3 if tx_streaming else self.VERSION),
            self.capabilities.status.eq(max_channels | (depth << 8) | (int(with_payload_commands) << 24) |
                                        (int(load_only) << 31) | (int(with_abort) << 25) | capability_flags),
            submitting.eq(~sfsm.ongoing("IDLE")),
            self.submit_status.status.eq(Cat(submitting, last_accepted, last_rejected)),
            self.addresses_written.status.eq(written),
            staging_wr.adr.eq(self.address_index.storage),
            staging_wr.dat_w.eq(Cat(self.address_low.storage, self.address_high.storage)),
            staging_wr.we.eq(address_request & ~submitting & (self.address_index.storage < max_channels) &
                ~reset_requested & ~(abort_pending | abort_busy | abort_failed)),
            staging_rd.adr.eq(validate_channel),
            addresses_wr.adr.eq(reserved_slot * max_channels + validate_channel),
            addresses_wr.dat_w.eq(staging_rd.dat_r),
            addresses_rd.adr.eq(active_slot * max_channels + channel),
            self.loop_prog_n.we.eq(mode_busy | cleanup),
            self.loop_prog_n.dat_w.eq(Mux(cleanup, 0, loop_mode)),
            fifo.reset.eq(reset_ok),
            fifo.source.ready.eq(parent_done),
            fifo.sink.slot.eq(Mux(recycling, active_slot, reserved_slot)),
            fifo.sink.length.eq(Mux(recycling, parent_length, staged_length)),
            fifo.sink.channels.eq(Mux(recycling, channels, staged_channels)),
            fifo.sink.irq_disable.eq(Mux(recycling, irq_disable, staged_flags[0])),
            fifo.sink.last_disable.eq(Mux(recycling, last_disable, staged_flags[1])),
            If(recycling, fifo.sink.valid.eq(1)),
        ]
        self.sync += [
            If(self.loop_prog_n.re & stopped & ~submitting & ~mode_busy,
                loop_mode.eq(self.loop_prog_n.storage)),
            If(reset_ok | accepted,
                written.eq(0)
            ).Elif(staging_wr.we,
                written.eq(written | (1 << self.address_index.storage))
            ),
            If(reset_ok,
                used_slots.eq(0), last_accepted.eq(0), last_rejected.eq(0)
            ).Else(
                used_slots.eq((used_slots | Mux(reserve, 1 << encoder.o, 0)) &
                    ~Mux(release_reserved, 1 << reserved_slot, 0) &
                    ~Mux(parent_done & ~loop_mode, 1 << active_slot, 0)),
                If(submit_request & ~submitting,
                    last_accepted.eq(0), last_rejected.eq(0)),
                If(submission_failure != 0, last_rejected.eq(1)),
                If(accepted, last_accepted.eq(1), last_rejected.eq(0)),
            ),
        ]

        # Snapshot scalar fields and lock staging RAM until validation/copy completes.
        sfsm.act("IDLE",
            If(submit_request & ~reset_requested,
                If(loop_mode | self.loop_prog_n.storage,
                    submission_failure.eq(self.LOOP_WRITE)
                ).Elif(basic_invalid,
                    submission_failure.eq(self.INVALID)
                ).Elif(encoder.n,
                    submission_failure.eq(self.FULL)
                ).Else(
                    reserve.eq(1),
                    NextValue(reserved_slot, encoder.o),
                    NextValue(staged_length, self.bytes_per_channel.storage),
                    NextValue(staged_channels, self.channel_count.storage),
                    NextValue(staged_flags, self.flags.storage),
                    NextValue(validate_channel, 0),
                    NextState("READ")
                )
            )
        )
        sfsm.act("READ", NextState("CHECK"))
        sfsm.act("CHECK",
            If(~Array([written[i] for i in range(max_channels)])[validate_channel],
                submission_failure.eq(self.MISSING_ADDRESS),
                release_reserved.eq(1), NextState("IDLE")
            ).Elif(checked_address_invalid,
                submission_failure.eq(self.INVALID),
                release_reserved.eq(1), NextState("IDLE")
            ).Else(
                addresses_wr.we.eq(1),
                If(validate_channel == staged_channels - 1,
                    NextState("ENQUEUE")
                ).Else(
                    NextValue(validate_channel, validate_channel + 1), NextState("READ")
                )
            )
        )
        sfsm.act("ENQUEUE",
            fifo.sink.valid.eq(1),
            If(fifo.sink.ready, accepted.eq(1), NextState("IDLE"))
        )

        # Completion accounting. Only one parent group is active, so aggregate child counts suffice.
        retire = Signal()
        unexpected = Signal()
        bus_failure = Signal()
        error_events = Signal(32)
        error_bits = Signal(32)
        issued_count = Signal(32)
        retired_count = Signal(32)
        rejected_count = Signal(32)
        self.comb += [
            retire.eq(armed & child_retired & ((inflight != 0) | issued)),
            unexpected.eq(armed & child_retired & (inflight == 0) & ~issued),
            error_events.eq(submission_failure |
                Mux(submitting & (stage_writes | submit_request), self.STAGING_BUSY, 0) |
                Mux(address_request & ~submitting & (self.address_index.storage >= max_channels), self.BAD_INDEX, 0) |
                Mux(enable & bad_chunk, self.BAD_CHUNK, 0) |
                Mux(bus_failure, self.BUS_ERROR, 0) |
                Mux(unexpected, self.UNEXPECTED_RETIRE, 0) |
                Mux(reset_requested & ~reset_ok, self.RESET_BUSY, 0) |
                Mux(mode_busy, self.MODE_BUSY, 0)),
            self.level.status.eq(fifo.level + recycling),
            self.loop_status.status.eq(Mux(loop_mode, Cat(loop_index, loop_count), completed)),
            self.completed_total.status.eq(completed), self.ring_size.status.eq(ring_size),
            self.busy.status.eq(~fsm.ongoing("OFF") | abort_pending | abort_busy | abort_failed),
            self.outstanding.status.eq(inflight),
            self.child_issued.status.eq(issued_count), self.child_completed.status.eq(retired_count),
            self.rejected.status.eq(rejected_count), self.errors.status.eq(error_bits),
        ]
        self.sync += [
            If(reset_ok,
                completed.eq(0), issued_count.eq(0), retired_count.eq(0),
                rejected_count.eq(0), error_bits.eq(0), inflight.eq(0)
            ).Else(
                error_bits.eq((error_bits & ~Mux(self.clear_errors.re, self.clear_errors.storage, 0)) | error_events),
                If((submission_failure != 0) | (submitting & submit_request),
                    rejected_count.eq(rejected_count + (submission_failure != 0) +
                        (submitting & submit_request))),
                If(issued, issued_count.eq(issued_count + 1)),
                If(retire, retired_count.eq(retired_count + 1)),
                If(issued & ~retire, inflight.eq(inflight + 1)
                ).Elif(retire & ~issued, inflight.eq(inflight - 1)),
                If(self.playback_retired if tx_buffer_samples else parent_done, completed.eq(completed + 1)),
            ),
            If(cleanup, fatal.eq(0)).Elif(bus_failure | unexpected, fatal.eq(1)),
            If(reset_ok | mode_changed,
                loop_index.eq(0), loop_count.eq(0), ring_size.eq(0)
            ).Else(
                If(fsm.ongoing("OFF") & enable & loop_mode, ring_size.eq(fifo.level)),
                If(parent_done & loop_mode,
                    If(loop_index == ring_size - 1,
                        loop_index.eq(0), loop_count.eq(loop_count + 1)
                    ).Else(loop_index.eq(loop_index + 1)))
            ),
            self.irq.eq((self.playback_irq if tx_buffer_samples else (parent_done & ~irq_disable)) & ~fatal & ~unexpected),
        ]

        wait_count = Signal(max=bus_timeout)
        timeout = Signal()
        self.comb += timeout.eq(wait_count == bus_timeout - 1)
        self.sync += If(bus.cyc & bus.stb & ~bus.ack & ~bus.err,
            If(~timeout, wait_count.eq(wait_count + 1))
        ).Else(wait_count.eq(0))

        # Timed TX can fetch ahead of playback; identify commands by fetch order.
        command_sequence = completed
        if tx_buffer_samples:
            command_sequence = Signal(32)
            self.sync += If(reset_ok, command_sequence.eq(0)
                ).Elif(parent_done, command_sequence.eq(command_sequence + 1))

        # Optional ordered payload commands. A queue slot is reserved before programming a child;
        # no other producer can consume it before the acknowledged native commit.
        command_layout = [("channel", channel_bits), ("channel_count", 5), ("length", 24), ("address", 64),
                          ("channel_offset", 32), ("block_offset", 32), ("block_length", 24),
                          ("channel_last", 1), ("block_last", 1), ("sequence", 32)]
        self.command = command = stream.Endpoint(command_layout)
        chunk_limit = Signal(24)
        block_length = Signal(24)
        fragment_offset = Signal(24)
        fragment_remaining = Signal(24)
        page_remaining = Signal(13)
        command_room = Signal()
        commands_drained = Signal()
        if with_payload_commands:
            # Register the read side: a wide asynchronous FIFO output otherwise
            # puts its read-pointer mux in front of payload validation/metadata.
            self.command_fifo = commands = ResetInserter()(stream.SyncFIFO(
                command_layout, dma_table_depth, buffered=True))
            self.comb += [commands.reset.eq(reset_ok), commands.source.connect(command),
                          # Buffered FIFOs have an extra output slot; preserve
                          # the configured reservation limit including that slot.
                          command_room.eq(commands.sink.ready & (commands.level < dma_table_depth)),
                          commands_drained.eq(commands.level == 0)]
            command_sink = commands.sink
        else:
            # Diagnostic command pulses; ready is ignored when no payload scheduler is attached.
            command_sink = command
            self.comb += [command_room.eq(1), commands_drained.eq(1)]
        self.comb += [
            command_sink.valid.eq(issued), command_sink.channel.eq(channel),
            command_sink.address.eq(next_address),
            command_sink.channel_count.eq(channels), command_sink.length.eq(chunk_length),
            command_sink.channel_offset.eq(block_offset + fragment_offset),
            command_sink.block_offset.eq(block_offset), command_sink.block_length.eq(block_length),
            command_sink.channel_last.eq(fragment_remaining == chunk_length),
            command_sink.block_last.eq((fragment_remaining == chunk_length) & (channel == channels - 1)),
            command_sink.sequence.eq(command_sequence),
            command_sink.first.eq((block_offset == 0) & (channel == 0) & (fragment_offset == 0)),
            command_sink.last.eq((remaining == block_length) & (channel == channels - 1) &
                                 (fragment_remaining == chunk_length)),
            page_remaining.eq(4096 - next_address[:12]),
        ]

        transaction_states = set()

        def transaction(name, offset, value, next_state, on_ack=(), read=False, condition=None):
            transaction_states.add(name)
            actions = list(on_ack)
            if condition is None:
                actions.append(NextState(name + "_GAP"))
            else:
                actions = [If(condition, *actions, NextState(name + "_GAP")
                              ).Else(NextState(name + "_RETRY"))]
                fsm.act(name + "_RETRY", NextState(name))
            fsm.act(name,
                bus.cyc.eq(1), bus.stb.eq(1), bus.we.eq(not read), bus.sel.eq(0xf),
                bus.adr.eq((dma_base + offset) >> 2), bus.dat_w.eq(value),
                If(bus.err | (timeout & ~bus.ack), bus_failure.eq(1), NextState("FAULT")
                ).Elif(bus.ack, *actions))
            fsm.act(name + "_GAP", If(fatal, NextState("FAULT")).Else(NextState(next_state)))

        fsm.act("OFF", If(fatal, NextState("FAULT")
            ).Elif(enable & ~reset_requested & ~Constant(int(load_only)), NextState("DMA_DISABLE")))
        transaction("DMA_DISABLE", self.DMA_ENABLE, 0, "DMA_IDLE")
        transaction("DMA_IDLE", self.DMA_ENABLE, 0, "DMA_RESET", read=True, condition=bus.dat_r[1])
        transaction("DMA_RESET", self.DMA_RESET, 1, "DMA_PROGRAM")
        transaction("DMA_PROGRAM", self.DMA_LOOP_PROG_N, 0, "DMA_ENABLE")
        transaction("DMA_ENABLE", self.DMA_ENABLE, 1, "IDLE", on_ack=[NextValue(armed, 1)])
        parent_ready = Constant(1)
        playback_pending = Constant(0)
        stream_cursor = Signal(32)
        stream_samples = Signal(32)
        stream_timestamp = Signal(64)
        stream_iq12 = Signal()
        if tx_buffer_samples:
            playback_pending = Signal(max=depth+2)
            pc = self.parent_command
            if tx_streaming:
                shift = log2_int(tx_buffer_samples)
                total_chunks = stream_samples >> shift
                delta = Signal(64)
                deadline = Signal(64)
                needed = Signal(64)
                candidate = Signal(32)
                skip_target = Signal(32)
                skip_bytes = Signal(32)
                self.comb += [needed.eq((delta + tx_buffer_samples-1) >> shift),
                    candidate.eq(Mux(delta[63], stream_cursor,
                        Mux(needed > total_chunks, total_chunks, Mux(needed > stream_cursor, needed, stream_cursor)))),
                    skip_bytes.eq(Mux(stream_iq12, (skip_target << shift)*3, (skip_target << shift)*4)),
                    pc.valid.eq(fsm.ongoing("CHUNK_RESERVE") & ~fatal),
                    pc.skip.eq(skip_target > stream_cursor),
                    pc.samples.eq(Mux(pc.skip, (skip_target-stream_cursor) << shift, tx_buffer_samples)),
                    pc.length.eq(Mux(pc.skip, 0, block_length)), pc.channels.eq(channels),
                    pc.offset.eq(stream_cursor << shift), pc.timestamp.eq(stream_timestamp + (stream_cursor << shift)),
                    pc.iq12.eq(stream_iq12), pc.irq_disable.eq(irq_disable),
                    pc.sequence.eq(command_sequence), pc.parent_samples.eq(stream_samples),
                    pc.parent_last.eq(Mux(pc.skip, skip_target == total_chunks, remaining == block_length))]
                fsm.act("CHUNK_WAIT", If(fatal, NextState("FAULT")).Elif(pc.ready,
                    NextValue(deadline, self.current_tick+self.preparation_ticks.storage), NextState("CHUNK_DELTA")))
                fsm.act("CHUNK_DELTA", NextValue(delta, deadline-stream_timestamp), NextState("CHUNK_CHOOSE"))
                fsm.act("CHUNK_CHOOSE", NextValue(skip_target, candidate), NextState("CHUNK_RESERVE"))
                fsm.act("CHUNK_RESERVE", If(fatal, NextState("FAULT")).Elif(pc.valid & pc.ready,
                    If(pc.skip, NextState("SKIP_ADVANCE")).Else(NextState("ADDRESS_READ"))))
                fsm.act("SKIP_ADVANCE", If(fatal, NextState("FAULT")).Elif(self.playback_done &
                    (inflight == 0) & commands_drained,
                    NextValue(stream_cursor, skip_target), NextValue(block_offset, skip_bytes),
                    NextValue(remaining, parent_length-skip_bytes), NextState("NEW_BLOCK")))
                admission = fsm.ongoing("IDLE") & enable & fifo.source.valid & ~fatal
            else:
                self.comb += [pc.valid.eq(fsm.ongoing("IDLE") & enable &
                    fifo.source.valid & ~bad_chunk & ~fatal), pc.length.eq(fifo.source.length),
                    pc.channels.eq(fifo.source.channels), pc.timestamp.eq(fifo.source.timestamp),
                    pc.iq12.eq(fifo.source.iq12), pc.irq_disable.eq(fifo.source.irq_disable)]
                admission = pc.valid & pc.ready
            self.sync += If(admission & ~self.playback_retired,
                playback_pending.eq(playback_pending + 1)
            ).Elif(self.playback_retired & ~admission, playback_pending.eq(playback_pending - 1))
            parent_ready = Constant(1) if tx_streaming else pc.ready
        fsm.act("IDLE",
            If(fatal, NextState("FAULT")
            ).Elif(~enable,
                If(playback_pending == 0, NextState("DMA_STOP"))
            ).Elif(fifo.source.valid & ~bad_chunk & parent_ready,
                NextValue(active, 1), NextValue(active_slot, fifo.source.slot),
                NextValue(parent_length, fifo.source.length), NextValue(remaining, fifo.source.length),
                NextValue(channels, fifo.source.channels), NextValue(block_offset, 0),
                NextValue(chunk_limit, Mux(fifo.source.iq12, tx_buffer_samples*3, tx_buffer_samples*4) if tx_streaming else self.split_size.storage),
                NextValue(irq_disable, fifo.source.irq_disable), NextValue(last_disable, fifo.source.last_disable),
                *([NextValue(stream_cursor, 0), NextValue(stream_samples, fifo.source.samples),
                    NextValue(stream_timestamp, fifo.source.timestamp), NextValue(stream_iq12, fifo.source.iq12)] if tx_streaming else []),
                NextState("NEW_BLOCK")))
        fsm.act("NEW_BLOCK",
            If(fatal, NextState("FAULT")
            ).Elif(remaining == 0, NextState("WAIT_PARENT")
            ).Else(
                NextValue(block_length, Mux(remaining < chunk_limit, remaining, chunk_limit)),
                NextValue(channel, 0), NextValue(fragment_offset, 0), NextState("CHUNK_WAIT" if tx_streaming else "ADDRESS_READ")))
        fsm.act("ADDRESS_READ", NextState("ADDRESS_LOAD"))
        fsm.act("ADDRESS_LOAD",
            NextValue(parent_address, addresses_rd.dat_r),
            NextValue(next_address, addresses_rd.dat_r + block_offset),
            NextValue(fragment_remaining, block_length), NextState("CHOOSE"))
        fsm.act("CHOOSE",
            If(fatal, NextState("FAULT")
            ).Elif((inflight < dma_table_depth) & command_room,
                NextValue(chunk_length, Mux(fragment_remaining < page_remaining, fragment_remaining, page_remaining)),
                NextState("WRITE_FLAGS")))
        transaction("WRITE_FLAGS", self.DMA_VALUE_FLAGS,
                    Cat(chunk_length, Constant(1, 1), last_disable, Constant(0, 6)), "WRITE_ADDRESS")
        transaction("WRITE_ADDRESS", self.DMA_VALUE_ADDRESS, next_address[:32], "WRITE_COMMIT")
        transaction("WRITE_COMMIT", self.DMA_WE, next_address[32:], "ADVANCE", on_ack=[
            issued.eq(1), NextValue(next_address, next_address + chunk_length),
            NextValue(fragment_remaining, fragment_remaining - chunk_length),
            NextValue(fragment_offset, fragment_offset + chunk_length)])
        fsm.act("ADVANCE",
            If(fatal, NextState("FAULT")
            ).Elif(fragment_remaining != 0, NextState("CHOOSE")
            ).Elif(channel != channels - 1,
                NextValue(channel, channel + 1), NextValue(fragment_offset, 0), NextState("ADDRESS_READ")
            ).Else(
                NextValue(remaining, remaining - block_length),
                *([NextValue(stream_cursor, stream_cursor+1)] if tx_streaming else []),
                NextValue(block_offset, block_offset + block_length), NextState("NEW_BLOCK")))
        fsm.act("WAIT_PARENT",
            If(fatal | unexpected, NextState("FAULT")
            ).Elif((inflight == 0) & commands_drained & (self.playback_done if tx_buffer_samples else Constant(1)),
                parent_done.eq(1), NextValue(active, 0),
                If(loop_mode, NextState("RECYCLE")).Else(NextState("IDLE"))))
        fsm.act("RECYCLE", If(fatal, NextState("FAULT")
            ).Elif(fifo.sink.ready, NextState("IDLE")))
        transaction("DMA_STOP", self.DMA_ENABLE, 0, "STOP_IDLE")
        transaction("STOP_IDLE", self.DMA_ENABLE, 0, "OFF", read=True,
                    condition=bus.dat_r[1], on_ack=[NextValue(armed, 0)])
        fsm.act("FAULT", NextState("FAULT"))

        if with_abort:
            # Interrupt only between Wishbone transactions. A pending stop must
            # never withdraw a request before acknowledgement/error/timeout.
            request = Signal()
            # Accept explicit stop writes, including retries while disabled.
            # Device-forced clearing of ENABLE must not request another abort.
            self.comb += request.eq(~self.stop_mode.storage & ~enable &
                self.enable.re & ~abort_pending & ~abort_busy)
            self.sync += If(request, abort_pending.eq(1), abort_done.eq(0),
                abort_failed.eq(0), abort_stage.eq(1))
            for name in list(fsm.actions):
                if name not in transaction_states:
                    actions = fsm.actions[name]
                    fsm.actions[name] = [If(abort_pending,
                        NextValue(abort_pending, 0), NextValue(abort_busy, 1),
                        NextState("ABORT_DISABLE")).Else(*actions)]

            # Prevent software re-enabling execution during cleanup or failure.
            self.comb += [self.enable.we.eq(abort_pending | abort_busy | abort_failed),
                self.enable.dat_w.eq(0),
                cleanup.eq(fsm.ongoing("ABORT_CLEAN")),
                self.stop_status.status.eq(Cat(
                    fsm.ongoing("OFF") & ~enable & ~abort_pending & ~abort_busy & ~abort_failed,
                    abort_pending | abort_busy, abort_done, abort_failed, abort_stage))]
            elapsed = Signal(max=abort_timeout)
            expired = Signal()
            self.comb += expired.eq(elapsed == abort_timeout - 1)
            self.sync += If(abort_pending | abort_busy,
                If(~expired, elapsed.eq(elapsed + 1))).Else(elapsed.eq(0))

            def abort_transaction(name, offset, value, next_state, stage, read=False):
                fsm.act(name,
                    bus.cyc.eq(1), bus.stb.eq(1), bus.we.eq(not read), bus.sel.eq(0xf),
                    bus.adr.eq((dma_base + offset) >> 2), bus.dat_w.eq(value),
                    NextValue(abort_stage, stage),
                    If(bus.err | (timeout & ~bus.ack), NextState("ABORT_FAILED")
                    ).Elif(bus.ack,
                        If(expired, NextState("ABORT_FAILED"))
                        .Elif(Constant(int(read)) & ~bus.dat_r[1], NextState(name + "_GAP"))
                        .Else(NextState(next_state))))
                fsm.act(name + "_GAP", If(expired, NextState("ABORT_FAILED"))
                    .Else(NextState(name)))

            abort_transaction("ABORT_DISABLE", self.DMA_ENABLE, 0, "ABORT_IDLE_GAP", 2)
            fsm.act("ABORT_IDLE_GAP", NextState("ABORT_IDLE"))
            abort_transaction("ABORT_IDLE", self.DMA_ENABLE, 0, "ABORT_PROGRAM_GAP", 3, read=True)
            fsm.act("ABORT_PROGRAM_GAP", NextState("ABORT_PROGRAM"))
            abort_transaction("ABORT_PROGRAM", self.DMA_LOOP_PROG_N, 0, "ABORT_RESET_GAP", 4)
            fsm.act("ABORT_RESET_GAP", NextState("ABORT_RESET"))
            abort_transaction("ABORT_RESET", self.DMA_RESET, 1, "ABORT_CLEAN", 5)
            fsm.act("ABORT_CLEAN",
                NextValue(self.rx_abort, 1), NextValue(self.rx_capture_hold, 1),
                NextValue(armed, 0), NextValue(active, 0),
                NextValue(loop_mode, 0), NextValue(remaining, 0), NextValue(channel, 0),
                NextValue(block_offset, 0), NextValue(fragment_remaining, 0),
                NextValue(abort_stage, 6), NextState("ABORT_FLUSH"))
            fsm.act("ABORT_FLUSH",
                If(expired, NextState("ABORT_FAILED"))
                .Elif(self.rx_abort_ack,
                    NextValue(abort_busy, 0), NextValue(abort_done, 1),
                    NextValue(self.rx_abort, 0), NextValue(abort_stage, 0), NextState("OFF")))
            fsm.act("ABORT_FAILED", NextValue(abort_busy, 0),
                NextValue(abort_failed, 1),
                If(request, NextValue(abort_pending, 0), NextValue(abort_busy, 1),
                    NextValue(abort_failed, 0), NextState("ABORT_DISABLE")))
            # FLUSH now belongs to software again, but capture cannot resume
            # until an explicit start. Failed aborts cannot restart execution.
            self.sync += If(fsm.ongoing("OFF") & enable & ~abort_pending & ~abort_failed,
                self.rx_capture_hold.eq(0), abort_done.eq(0))
