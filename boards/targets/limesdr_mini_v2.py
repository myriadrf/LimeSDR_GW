#!/usr/bin/env python3

#
# This file is part of LimeSDR_GW.
#
# Copyright (c) 2024-2025 Lime Microsystems.
#
# SPDX-License-Identifier: Apache-2.0

import os
import sys
import math
from shutil import which

from migen import *
from migen.genlib.resetsync import AsyncResetSynchronizer

from litex.gen import *
from litex.gen.genlib.misc import WaitTimer

from boards.platforms import limesdr_mini_v2_platform as limesdr_mini_v2
from boards.programming import is_program_only, get_gateware_dir, require_image

from litex.soc.interconnect         import stream
from litex.soc.interconnect.csr     import *
from litex.soc.integration.soc_core import *
from litex.soc.integration.builder  import *

from litex.soc.cores.clock          import ECP5PLL
from litei2c import LiteI2C
from litex.soc.cores.spi.spi_master import SPIMaster

from litespi.phy.generic import LiteSPIPHY

from litescope import LiteScopeAnalyzer

from gateware.LimeTop                       import LimeTop

from gateware.LimeDFB.FT601.src.ft601 import FT601
from gateware.LimeDFB.general_periph.src.general_periph import GeneralPeriphTop
from gateware.LimeDFB.self_test.mini_tst_top            import TstTop
from gateware.LimeDFB.general.busy_delay                import BusyDelay
from gateware.Revision import *
from gateware.helpers import write_module_hierarchy_json
from gateware.netlist import write_netlist_json

# Constants ----------------------------------------------------------------------------------------

FTDI_DQ_WIDTH        = 32    # FTDI Data bus size
CTRL0_FPGA_RX_SIZE   = 1024  # Control PC->FPGA, FIFO size in bytes.
CTRL0_FPGA_RX_RWIDTH = 32    # Control PC->FPGA, FIFO rd width.
CTRL0_FPGA_TX_SIZE   = 1024  # Control FPGA->PC, FIFO size in bytes
CTRL0_FPGA_TX_WWIDTH = 32    # Control FPGA->PC, FIFO wr width
STRM0_FPGA_RX_SIZE   = 4096  # Stream PC->FPGA, FIFO size in bytes
STRM0_FPGA_RX_RWIDTH = 128   # Stream PC->FPGA, rd width
STRM0_FPGA_TX_SIZE   = 8192  # Stream FPGA->PC, FIFO size in bytes
STRM0_FPGA_TX_WWIDTH = 64    # Stream FPGA->PC, wr width

LMS_DIQ_WIDTH        = 12
TX_IN_PCT_HDR_SIZE   = 16
# TX buffer: shared payload RAM holds up to TX_MAX_PCT_SIZE bytes total,
# split across at most TX_N_BUFF queued packets.
TX_MAX_PCT_SIZE      = 8192   # Total payload RAM capacity in bytes
TX_N_BUFF            = 16     # Metadata FIFO depth; does not increase payload RAM

# Default USB stream buffer sizes (bytes): ~530 us TX underrun tolerance.
EP03_FIFO_SIZE_DEFAULT = 16384
TX_BUF_SIZE_DEFAULT    = 32768
EP83_FIFO_SIZE_DEFAULT = 32768

C_EP02_RDUSEDW_WIDTH = int(math.ceil(math.log2(CTRL0_FPGA_RX_SIZE / (CTRL0_FPGA_RX_RWIDTH // 8)))) + 1
C_EP82_WRUSEDW_WIDTH = int(math.ceil(math.log2(CTRL0_FPGA_TX_SIZE / (CTRL0_FPGA_TX_WWIDTH // 8)))) + 1
C_EP03_RDUSEDW_WIDTH = int(math.ceil(math.log2(STRM0_FPGA_RX_SIZE / (STRM0_FPGA_RX_RWIDTH // 8)))) + 1
C_EP83_WRUSEDW_WIDTH = int(math.ceil(math.log2(STRM0_FPGA_TX_SIZE / (STRM0_FPGA_TX_WWIDTH // 8)))) + 1

# Sys clock: internal oscillator (OSCG, nominal 310 MHz, not calibrated) divided by OSCG_DIV.
# DIV 4 (~77.5 MHz) did not close timing (CPU bus, SPI flash and PPSDO CPU paths, 67-73 MHz);
# DIV 6 (~51.7 MHz) leaves margin for the oscillator running fast. Stream paths in sys are
# 64-bit (FPGA->PC) and 128-bit (PC->FPGA), still above the FT601's 400 MB/s.
OSCG_FREQ = 310e6
OSCG_DIV  = 6

# CRG ----------------------------------------------------------------------------------------------

class _CRG(LiteXModule):
    def __init__(self, platform):
        self.rst      = Signal()
        self.cd_por   = ClockDomain()
        self.cd_sys   = ClockDomain()
        self.cd_ft601 = ClockDomain()
        self.cd_lmk  = ClockDomain()

        # # #

        # Clk.
        self.ft_clk  = platform.request("FT_CLK")
        self.lmk_clk = platform.request("LMK_CLK")

        # Power-on-Clk/Rst.
        por_count = Signal(4)
        por_done  = Signal()
        por_count.attr.add("keep")
        por_done.attr.add("keep")
        self.specials += Instance("OSCG",
            # DIV values: 2: ~155MHz to 128: ~2.4MHz.
            p_DIV = OSCG_DIV, # ~51.7MHz (see OSCG_DIV).
            o_OSC = self.cd_por.clk,
        )
        self.comb += por_done.eq(Reduce("AND", por_count))
        self.sync.por += por_count.eq(Cat(Constant(1, 1), por_count[0:3]))
        platform.add_platform_command("GSR_NET NET crg_por_done;")

        self.comb += self.cd_sys.clk.eq(self.cd_por.clk)
        self.specials += AsyncResetSynchronizer(self.cd_sys, ~por_done)

        # FT601 Clk/Rst.
        # FT601 RESET_N is released from the free-running OSCG (por) domain, about 5 ms after
        # configuration (2**18 cycles at ~51.7 MHz). It must not depend on FT_CLK: the FT601
        # outputs FT_CLK and may stop it while held in reset, so a release clocked by FT_CLK can
        # deadlock (FT601 never re-enumerated after a JTAG SRAM load). The ft601 domain is held in
        # reset until RESET_N is released and then leaves reset on the first FT_CLK edges.
        ft_rst_count  = Signal(18)
        self.ft_rst_n = ft_rst_n = Signal()
        self.sync.por += If(ft_rst_count == (2**18 - 1),
            ft_rst_n.eq(1),                    # registered: no compare glitch on the RESET_N pin
        ).Else(
            ft_rst_count.eq(ft_rst_count + 1),
        )
        self.comb     += self.cd_ft601.clk.eq(self.ft_clk),
        self.specials += AsyncResetSynchronizer(self.cd_ft601, ~por_done | ~ft_rst_n)

        # LMK_CLK
        self.comb += self.cd_lmk.clk.eq(self.lmk_clk)

# Platform -----------------------------------------------------------------------------------------

def get_platform(toolchain):
    platform      = limesdr_mini_v2.Platform(toolchain=toolchain)
    platform.name = "limesdr_mini_v2"
    return platform

# BaseSoC ------------------------------------------------------------------------------------------

class BaseSoC(SoCCore):
    SoCCore.csr_map = {
        "ppsdo"       : 5,
    }

    def add_uartbone_mod(self, name="uartbone", clk_freq=None, baudrate=115200, cd="sys", with_dynamic_baudrate=False, uart_pads=None):
        # Imports.
        from litex.soc.cores import uart

        # Core.
        if clk_freq is None:
            clk_freq = self.sys_clk_freq
        self.check_if_exists(name)
        uartbone_phy = uart.UARTPHY(uart_pads, clk_freq, baudrate, with_dynamic_baudrate=with_dynamic_baudrate)
        uartbone     = uart.UARTBone(
            phy           = uartbone_phy,
            clk_freq      = clk_freq,
            cd            = cd,
            address_width = self.bus.address_width)
        self.add_module(name=f"{name}_phy", module=uartbone_phy)
        self.add_module(name=name,          module=uartbone)
        self.bus.add_master(name=name, master=uartbone.wishbone)
    #     sys_clk_freq is fixed: OSCG nominal 310 MHz / OSCG_DIV.
    def __init__(self, sys_clk_freq=OSCG_FREQ/OSCG_DIV, cpu_type="vexriscv", toolchain="trellis",
        with_bios      = False,
        with_rx_tx_top = True,
        with_uartbone  = False,
        with_spi_flash = False,
        cpu_firmware   = None,
        with_ppsdo     = True,
        with_fft       = False,
        ep03_fifo_size = EP03_FIFO_SIZE_DEFAULT, # Stream PC->FPGA FIFO (bytes); > 4096 enables free-space read gating.
        tx_buf_size    = TX_BUF_SIZE_DEFAULT,    # TX packet payload RAM (bytes).
        ep83_fifo_size = EP83_FIFO_SIZE_DEFAULT, # Stream FPGA->PC FIFO (bytes).
        **kwargs):

        # Assert Diamond Limitations ---------------------------------------------------------------

        if toolchain == "diamond":
            # CPU.
            if cpu_type == "vexriscv":
                raise ValueError("VexRiscv is not supported with the Diamond toolchain (HDL implementation issues).")
            # SPI Flash.
            if with_spi_flash:
                raise ValueError("SPI Flash is not supported with the Diamond toolchain (HDL implementation issues).")

        # Platform ---------------------------------------------------------------------------------
        platform = get_platform(toolchain=toolchain)
        platform.vhd2v_force = True
        if toolchain == "diamond":
            platform.toolchain.additional_ldf_commands += ["prj_strgy set_value -strategy Strategy1 syn_vhdl2008=True"] # Enable VHDL-2008 support.

        # SoCCore ----------------------------------------------------------------------------------
        assert cpu_type in ["vexriscv", "picorv32", "fazyrv", "firev"]
        cpu_variant = {
            "vexriscv" : "minimal",
            "picorv32" : "minimal",
            "fazyrv"   : "standard",
            "firev"    : "standard",
        }[cpu_type]

        if with_bios:
            integrated_rom_size      = 0x9800
            integrated_rom_init      = []
            integrated_main_ram_size = 0x4800
            integrated_main_ram_init = [] if cpu_firmware is None else get_mem_data(cpu_firmware, endianness="little")
        else:
            integrated_rom_size      = 0x4800
            integrated_rom_init      = [0] if cpu_firmware is None else get_mem_data(cpu_firmware, endianness="little")
            integrated_main_ram_size = 0
            integrated_main_ram_init = []

        SoCCore.__init__(self, platform, sys_clk_freq,
            ident                    = "LiteX SoC on LimeSDR-Mini-V2",
            ident_version            = True,
            cpu_type                 = cpu_type,
            cpu_variant              = cpu_variant,
            integrated_rom_size      = integrated_rom_size,
            integrated_rom_init      = integrated_rom_init,
            integrated_sram_size     = 0x2000,
            integrated_main_ram_size = integrated_main_ram_size,
            integrated_main_ram_init = integrated_main_ram_init,
            with_uart                = False, #needs to be false to be able to add uart manually
            # with_uartbone            = with_uartbone,
            # uart_name                = {True: "crossover", False:"serial"}[with_uartbone],
        )

        # 1 for CSR
        # 2 for FTDI
        self.add_constant("LMS64C_METHOD",2)

        serial_signals = Record(layout=[("tx", 1), ("rx", 1)])
        self.add_uart(name="uart", uart_name={True: "crossover", False:"serial"}[with_uartbone], baudrate=115200, fifo_depth=16, with_dynamic_baudrate=False, uart_pads=serial_signals)
        if with_uartbone:
            self.add_uartbone_mod(baudrate=115200, with_dynamic_baudrate=False, uart_pads=serial_signals)

        # Avoid stalling CPU at startup.
        self.uart.add_auto_tx_flush(sys_clk_freq=sys_clk_freq, timeout=1, interval=128)

        # Automatically jump to pre-initialized firmware.
        self.add_constant("ROM_BOOT_ADDRESS", self.mem_map["main_ram"])

        # Define platform name constant.
        self.add_constant(platform.name.upper())

        # CRG --------------------------------------------------------------------------------------
        self.crg = _CRG(platform)

        # I2C Bus0 (LM75 & EEPROM) -----------------------------------------------------------------
        self.i2c0 = LiteI2C(sys_clk_freq=sys_clk_freq,pads=platform.request("FPGA_I2C"),clock_domain="sys")

        # SPI (LMS7002 & DAC) ----------------------------------------------------------------------
        spi_pads = platform.request("FPGA_SPI")
        self.add_spi_master(name="spimaster", pads=spi_pads, data_width=32, spi_clk_freq=10e6)

        # SPI Flash --------------------------------------------------------------------------------
        if with_spi_flash:
            from litespi.modules import W25Q128JV
            from litespi.opcodes import SpiNorFlashOpCodes as Codes

            self.add_spi_flash(mode="1x", clk_freq=100_000, module=W25Q128JV(Codes.READ_1_1_1), with_master=True)

        # LimeTop ----------------------------------------------------------------------------------
        from gateware.lms7002_clk import ClkCfgRegs
        ClkCfgRegs.phcfg_smpls_reset = 0x0FFF

        revision_pads = platform.request("revision")

        self.limetop  = LimeTop(self, platform, vendor="lattice",
            LMS_DIQ_WIDTH      = LMS_DIQ_WIDTH,
            rx_fixed_packet_size = True,
            one_chnl             = True,
            sink_width         = STRM0_FPGA_RX_RWIDTH,
            sink_clk_domain    = "sys",
            source_width       = STRM0_FPGA_TX_WWIDTH,
            source_clk_domain  = "sys",
            TX_N_BUFF          = TX_N_BUFF,
            TX_MAX_PCT_SIZE    = tx_buf_size,
            with_rx_tx_top     = with_rx_tx_top,

            with_fft           = with_fft,
            # FPGACFG.
            board_id           = 0x0011,
            major_rev          = MajorRevision,
            compile_rev        = CompileRevision,
            revision_pads      = revision_pads,

            with_event_manager = False,
            with_clk_cfg_irq   = False,
        )


        # FT601 ------------------------------------------------------------------------------------
        self.ft601 = FT601(self.platform, platform.request("FT"),
            FT_data_width      = FTDI_DQ_WIDTH,
            FT_be_width        = FTDI_DQ_WIDTH // 8,
            EP02_rdusedw_width = C_EP02_RDUSEDW_WIDTH,
            EP02_rwidth        = CTRL0_FPGA_RX_RWIDTH,
            EP82_wrusedw_width = C_EP82_WRUSEDW_WIDTH,
            EP82_wwidth        = CTRL0_FPGA_TX_WWIDTH,
            EP82_wsize         = 64,
            EP03_rdusedw_width = C_EP03_RDUSEDW_WIDTH,
            EP03_rwidth        = STRM0_FPGA_RX_RWIDTH,
            EP83_wrusedw_width = int(math.ceil(math.log2(ep83_fifo_size / (STRM0_FPGA_TX_WWIDTH // 8)))) + 1,
            EP83_wwidth        = STRM0_FPGA_TX_WWIDTH,
            EP83_wsize         = 2048,
            EP03_fifo_depth    = ep03_fifo_size // (FTDI_DQ_WIDTH // 8),
            EP03_max_burst     = 4096 // (FTDI_DQ_WIDTH // 8), # LimeSuiteNG sets the EP03 stream pipe to 4096 B.
            EP83_fifo_depth    = ep83_fifo_size // (STRM0_FPGA_TX_WWIDTH // 8),
            s_clk_domain       = "sys",
            m_clk_domain       = "sys",
            ft_reset_n         = self.crg.ft_rst_n,
        )

        self.comb += [
            self.ft601.source.connect(self.limetop.sink),
            self.limetop.source.connect(self.ft601.sink),
            # FT601 <-> RXTX Top.
            self.ft601.stream_fifo_fpga_pc_reset_n.eq(self.limetop.stream_start_controller.rx_en),
            self.ft601.stream_fifo_pc_fpga_reset_n.eq(self.limetop.stream_start_controller.tx_en),
        ]


        self.comb += self.limetop.rxtx_top.tx_path.ext_reset_n.eq(self.limetop.stream_start_controller.tx_en)

        rfsw_pads  = platform.request("RFSW")
        tx_lb_pads = platform.request("TX_LB")

        self.gpio = CSRStorage(16, reset=0b0001000101000100) # fpgacfg @23
        self.comb += [
            # RF Switch.
            rfsw_pads.RX_V1.eq(self.gpio.storage[8]),
            rfsw_pads.RX_V2.eq(self.gpio.storage[9]),
            rfsw_pads.TX_V1.eq(self.gpio.storage[12]),
            rfsw_pads.TX_V2.eq(self.gpio.storage[13]),

            # TX
            tx_lb_pads.AT.eq(  self.gpio.storage[1]),
            tx_lb_pads.SH.eq(  self.gpio.storage[2]),
        ]

        # General Periph ---------------------------------------------------------------------------

        gpio_pads     = platform.request("FPGA_GPIO")
        egpio_pads    = platform.request("FPGA_EGPIO")

        self.general_periph = GeneralPeriphTop(platform,
            revision_pads = revision_pads,
            gpio_pads     = gpio_pads,
            gpio_len      = len(gpio_pads),
            egpio_pads    = egpio_pads,
            egpio_len     = 2,
        )

        # cpu_busy(gpo) & busy_delay ---------------------------------------------------------------
        self._gpo = CSRStorage(description="GPO interface", fields=[
            CSRField("cpu_busy", size=1, offset=0, description="CPU state.", values=[
                ("``0b0``", "IDLE."),
                ("``0b1``", "BUSY."),
            ])
        ])

        # LED1 red busy indication held 100 ms after cpu_busy clears; clock_period (ns) follows sys.
        self.busy_delay  = BusyDelay(platform, "sys", clock_period=round(1e9/sys_clk_freq), delay_time=100)
        self.comb       += self.busy_delay.busy_in.eq(self._gpo.fields.cpu_busy)

        self.comb +=[
            self.general_periph.led1_r_in.eq(~self.busy_delay.busy_out),
            self.general_periph.ep03_active.eq(self.ft601.rd_active),
            self.general_periph.ep83_active.eq(self.ft601.wr_active),
        ]


        # Tst Top / Clock Test ---------------------------------------------------------------------

        self.tst_top = TstTop(platform, ClockSignal("ft601"), ClockSignal("lmk"))

        self.comb += [
            # General Periph <-> RXTX Top.
            self.general_periph.tx_txant_en.eq(self.limetop.rxtx_top.tx_path.tx_txant_en),
        ]

        # Assign UART signals to general periph
        self.comb += [
            self.general_periph.gpio_out_val[8].eq(serial_signals.tx),
            serial_signals.rx.eq(self.general_periph.gpio_in_val[9]),
        ]

        # Timing Constraints -----------------------------------------------------------------------

        # FIXME: Improve, minimal for now.

        timings_sdc_filename = "timing.sdc"
        with open(timings_sdc_filename, "w") as f:
            # Write timing constraints.
            f.write("# FT601 / 100MHz.\n")
            f.write("create_clock -name FT_CLK  -period 10.000 [get_ports FT_CLK]\n\n")

            # Sys Clk / OSCG nominal 310 MHz / OSCG_DIV.
            f.write(f"# Sys Clk / {sys_clk_freq/1e6:.2f}MHz.\n")
            f.write(f"create_clock -name SYS_CLK -period {1e9/sys_clk_freq:.3f} [get_pins {{OSCG.OSC}}]\n\n")

            # LMS7002M / 40MHz & 61.44MHz (highest MCLK rate the board runs).
            f.write("# LMS7002M / 40MHz & 61.44MHz.\n")
            f.write("create_clock -name LMK_CLK   -period 25.000 [get_ports LMK_CLK]\n")
            f.write("create_clock -name LMS_MCLK1 -period 16.276 [get_ports LMS_MCLK1]\n")
            f.write("create_clock -name LMS_MCLK2 -period 16.276 [get_ports LMS_MCLK2]\n")
        self.platform.add_sdc(timings_sdc_filename)

        # PPSDO ------------------------------------------------------------------------------------

        if with_ppsdo:
            # Imports.
            from gateware.LimePPSDO.src.ppsdo import PPSDO

            # PPSDO PPS Input.
            class PPSDOPPSInput(LiteXModule):
                def __init__(self, soc):
                    self.pps = Signal()

                    # # #

                    # Set FPGA_GPIO[1] as Input.
                    self.comb += soc.general_periph.gpio_dir[1].eq(0)

                    # Use FPGA_GPIO[1] as PPS.
                    self.comb += self.pps.eq(soc.general_periph.gpio_in_val[1])

            self.ppsdo_pps_input = PPSDOPPSInput(soc=self)

            # PPSDO Instance.
            self.ppsdo = ppsdo = PPSDO(cd_sys="sys", cd_rf="lmk",  with_csr=True)
            self.ppsdo.add_sources(dac_bits=10)
            self.comb += self.ppsdo.pps.eq(self.ppsdo_pps_input.pps)

    # CSR Bridge -----------------------------------------------------------------------------------
    # LiteX registers the Wishbone->CSR bridge only when the SoC has a LiteDRAM "sdram"
    # (soc.py: register=hasattr(self, "sdram")), which this board never has. Unregistered,
    # the CPU address goes combinationally through the bus arbiter grant and the CSR bank
    # decode into the bank read-data register: the worst sys (OSCG) path in every build.
    # The registered bridge adds one cycle per CSR access, irrelevant for firmware.
    def add_csr_bridge(self, name="csr", origin=None, register=False):
        return SoCCore.add_csr_bridge(self, name=name, origin=origin, register=True)

    # LiteScope Analyzer Probes --------------------------------------------------------------------
    def add_debug_probes(self):
        analyzer_signals = [
            self.ppsdo.pps,
        ]
        self.analyzer = LiteScopeAnalyzer(analyzer_signals,
            depth        = 1024,
            clock_domain = "sys",
            register     = True,
            csr_csv      = "analyzer.csv"
        )
    # SoC hierarchy JSON utilities -----------------------------------------------------------------

    def print_soc_hierarchy_json(self, outfile=None):
        """Generate the SoC submodule hierarchy and write it as JSON to soc_structure.json.
        The filename is constant. No terminal printing.
        """
        write_module_hierarchy_json(self, outfile="soc_structure.json", name="SoC")

    def generate_documentation(self, build_name, build_html, **kwargs):
        from litex.soc.doc import generate_docs
        generate_docs(self, "docs/docs/{}/litex_doc".format(build_name),
            project_name = "{}".format(build_name),
            author       = "Lime Microsystems")
        if build_html:
            os.system("sphinx-build -M html docs/docs/{}/litex_doc docs/docs/{}/litex_doc/_build".format(build_name, build_name))

# Build --------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="LimeSDR-Mini-V2 LiteX Gateware.", formatter_class=argparse.ArgumentDefaultsHelpFormatter)

    # Argument groups are shown as tabs in build_gui.py.
    build_args = parser.add_argument_group("Build")
    build_args.add_argument("--build",       action="store_true", help="Build bitstream.")
    build_args.add_argument("--toolchain",   default="trellis", help="Build toolchain.", choices=["diamond", "trellis"])
    build_args.add_argument("--cpu-type",    default="vexriscv", help="Select CPU.", choices=[
        "vexriscv", "picorv32", "fazyrv", "firev"])
    build_args.add_argument("--no-soc-json", action="store_true", help="Disable automatic SoC hierarchy and netlist JSON generation.")
    build_args.add_argument("--doc",         action="store_true", help="Generate SOC ducumentation")

    program_args = parser.add_argument_group("Program")
    program_args.add_argument("--load",         action="store_true", help="Load bitstream.")
    program_args.add_argument("--flash",        action="store_true", help="Flash Golden and User bitstreams using the MCS file.")
    program_args.add_argument("--flash-user",   action="store_true", help="Flash User bitstream.")
    program_args.add_argument("--flash-golden", action="store_true", help="Flash Golden bitstream.")
    program_args.add_argument("--cable",        default="ft2232", help="JTAG cable.")

    features_args = parser.add_argument_group("Features")
    features_args.add_argument("--with-bios",         action="store_true", help="Enable LiteX BIOS.")
    features_args.add_argument("--without-spi-flash", action="store_true", help="Disable SPI Flash (MMAPed).")
    features_args.add_argument("--no-ppsdo",          action="store_true", help="Disable PPSDO support.")
    features_args.add_argument("--with-fft",          action="store_true", help="Enable FFT module examples.")

    # USB streaming buffers (bytes). The originals were 4096 / 8192 / 8192.
    tuning_args = parser.add_argument_group("Tuning")
    tuning_args.add_argument("--ep03-fifo-size", default=EP03_FIFO_SIZE_DEFAULT, type=int, help="Stream PC->FPGA (TX) FIFO size in bytes. >4096 lets the next USB read start once 4 KB fits instead of waiting for empty.")
    tuning_args.add_argument("--ep83-fifo-size", default=EP83_FIFO_SIZE_DEFAULT, type=int, help="Stream FPGA->PC (RX) FIFO size in bytes.")
    tuning_args.add_argument("--tx-buf-size",    default=TX_BUF_SIZE_DEFAULT, type=int, help="TX packet payload RAM in bytes (one 4096 B packet carries 4080 B payload).")

    debug_args = parser.add_argument_group("Debug")
    debug_args.add_argument("--with-uartbone", action="store_true", help="Enable UARTBone.")
    # Litescope Analyzer Probes.
    probeopts = debug_args.add_mutually_exclusive_group()
    probeopts.add_argument("--debug", action="store_true", help="Enable debug probes.")

    args = parser.parse_args()

    platform = get_platform(args.toolchain)

    # Only program the existing images: skip SoC elaboration, firmware build and documentation.
    program_only = is_program_only(args)

    # Build SoC.
    for run in range(0 if program_only else 2):
        prepare = (run == 0)
        build   = ((run == 1) & args.build)
        # SoC.
        soc = BaseSoC(
            cpu_type       = args.cpu_type,
            toolchain      = args.toolchain,
            with_bios      = args.with_bios,
            with_uartbone  = args.with_uartbone,
            with_spi_flash = not args.without_spi_flash,
            cpu_firmware   = None if prepare else "firmware/firmware.bin",
            with_ppsdo     = not args.no_ppsdo,
            with_fft       = args.with_fft,
            ep03_fifo_size = args.ep03_fifo_size,
            tx_buf_size    = args.tx_buf_size,
            ep83_fifo_size = args.ep83_fifo_size,
        )
        # LiteScope Analyzer Probes.
        if args.debug:
            assert args.with_uartbone
            if args.debug:
                soc.add_debug_probes()
        # Builder.
        builder = Builder(soc, csr_csv="csr.csv", bios_console="lite" , libc_mode="full")
        builder.build(run=build)
        # Generate SoC netlist JSON, connections are only complete once the SoC has been built.
        if prepare and not args.no_soc_json:
            write_netlist_json(soc)
        # Firmware build.
        if prepare:
            linker = {
                True  : "linker_main_ram.ld",
                False : "linker_rom.ld",
            }[args.with_bios]
            # Create a makefile fragment with board specific variables
            # delete old one if it exists
            env_mak = os.path.join("firmware", "env.mak")
            if os.path.exists(env_mak):
                os.remove(env_mak)
            with open(env_mak, "w") as f:
                f.write(f"BUILD_DIR={builder.output_dir}\n")
                f.write(f"TARGET={soc.platform.name.upper()}\n")
                f.write(f"LINKER={linker}\n")
                f.write("BSP_PROJECT_DIR=bsp/LimeSDR_Mini_V2\n")
            os.system(f"cd firmware && make clean all")
            bistream_output_dir = "bitstream/LimeSDR_Mini_V2"
            if not os.path.exists(bistream_output_dir):
                os.makedirs(bistream_output_dir)

        # Always generate SoC hierarchy JSON during prepare pass unless disabled.
        if prepare and not args.no_soc_json:
            soc.print_soc_hierarchy_json()

    # Do not prepare bitstream if it has not been built
    if args.build:
        # Prepare User/Golden bitstream.
        if which("ddtcmd") is None:
            msg = "\nUnable to find Diamond ddtcmd tool, please:\n"
            msg += "- Add Diamond toolchain to your $PATH.\n"
            msg += "\nCannot generate the MCS file.\n"
            print(msg)
        else:
            os.system(f"./tools/limesdr_mini_v2_bitstream.py")

    user = os.path.join(get_gateware_dir(platform), platform.name + ".bit")

    # Load Bistream.
    if args.load:
        prog = platform.create_programmer(cable=args.cable)
        prog.load_bitstream(require_image(user))

    # Flash Bitstreams (User + Golden).
    if args.flash:
        prog = platform.create_programmer(cable=args.cable)
        prog.flash(0, require_image("bitstream/LimeSDR_Mini_V2/limesdr_mini_v2.mcs"))

    # Flash Golden Bitstream.
    if args.flash_golden:
        golden = f"bitstream/LimeSDR_Mini_V2/{platform.name}_golden.bit"
        prog = platform.create_programmer(cable=args.cable)
        prog.flash(0x00140000, require_image(golden))

    # Flash User Bitstream.
    if args.flash_user:
        prog = platform.create_programmer(cable=args.cable)
        prog.flash(0, require_image(user))

    # Generate Litex Documentation files and if --doc option is used build also
    if not program_only:
        build_name = soc.build_name.replace("_", "-")
        soc.generate_documentation(build_name, build_html=args.doc)

if __name__ == "__main__":
    main()
