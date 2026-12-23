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

from migen import *
from migen.genlib.resetsync import AsyncResetSynchronizer

from litex.gen import *

from boards.platforms import limesdr_mini_v1_platform as limesdr_mini_v1
from boards.programming import is_program_only, require_image

from litex.soc.interconnect         import stream
from litex.soc.interconnect.csr     import *
from litex.soc.integration.soc      import SoCRegion
from litex.soc.integration.soc_core import *
from litex.soc.integration.builder  import *

from litex.soc.cores.clock          import Max10PLL
from litei2c import LiteI2C
from litex.soc.cores.spi.spi_master import SPIMaster

from litespi.phy.generic import LiteSPIPHY

from litescope import LiteScopeAnalyzer

from gateware.Revision import *
from gateware.helpers import write_module_hierarchy_json
from gateware.netlist import write_netlist_json
from gateware.max10_onchipflash.max10_onchipflash import Max10OnChipFlash
from gateware.max10_dual_cfg.max10_dual_cfg       import Max10DualCfg

from gateware.LimeDFB.FT601.src.ft601 import FT601
from gateware.LimeDFB.general_periph.src.general_periph import GeneralPeriphTop
from gateware.LimeDFB.self_test.mini_tst_top            import TstTop

from gateware.LimeTop                       import LimeTop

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

# Command-line defaults for the USB stream buffers, CPU SRAM and UART FIFOs (bytes / entries).
USER_IMG_DEFAULTS = dict(ep03_fifo_size=5120, tx_buf_size=16384, ep83_fifo_size=12288, sram_size=0x1000, uart_fifo_depth=4)
GOLDEN_IMG_DEFAULTS = dict(ep03_fifo_size=STRM0_FPGA_RX_SIZE, tx_buf_size=TX_MAX_PCT_SIZE, ep83_fifo_size=STRM0_FPGA_TX_SIZE, sram_size=0x2000, uart_fifo_depth=16)

C_EP02_RDUSEDW_WIDTH = int(math.ceil(math.log2(CTRL0_FPGA_RX_SIZE / (CTRL0_FPGA_RX_RWIDTH // 8)))) + 1
C_EP82_WRUSEDW_WIDTH = int(math.ceil(math.log2(CTRL0_FPGA_TX_SIZE / (CTRL0_FPGA_TX_WWIDTH // 8)))) + 1
C_EP03_RDUSEDW_WIDTH = int(math.ceil(math.log2(STRM0_FPGA_RX_SIZE / (STRM0_FPGA_RX_RWIDTH // 8)))) + 1
C_EP83_WRUSEDW_WIDTH = int(math.ceil(math.log2(STRM0_FPGA_TX_SIZE / (STRM0_FPGA_TX_WWIDTH // 8)))) + 1

# CRG ----------------------------------------------------------------------------------------------

class _CRG(LiteXModule):
    def __init__(self, platform, sys_clk_freq):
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
        self.comb += self.cd_por.clk.eq(self.cd_sys.clk)
        self.comb += por_done.eq(Reduce("AND", por_count))
        self.sync.por += por_count.eq(Cat(Constant(1, 1), por_count[0:3]))

        # Sys Clk/Rst.
        self.comb += self.cd_sys.clk.eq(self.lmk_clk)
        self.specials += AsyncResetSynchronizer(self.cd_sys, self.rst | ~por_done)

        # FT601 Clk/Rst.
        self.comb     += self.cd_ft601.clk.eq(self.ft_clk),
        self.specials += AsyncResetSynchronizer(self.cd_ft601, ~por_done)

        # LMK_CLK
        self.comb += self.cd_lmk.clk.eq(self.lmk_clk)

# Platform -----------------------------------------------------------------------------------------

def get_platform(toolchain):
    platform      = limesdr_mini_v1.Platform(toolchain=toolchain)
    platform.name = "limesdr_mini_v1"
    return platform

# BaseSoC ------------------------------------------------------------------------------------------

class BaseSoC(SoCCore):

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
    def __init__(self, sys_clk_freq=40e6, cpu_type="vexriscv", toolchain="quartus",
        with_bios      = False,
        with_rx_tx_top = False,
        with_lms7002   = False,
        flash_boot     = False,
        with_uartbone  = False,
        with_spi_flash = False,
        cpu_firmware   = None,
        gold_img       = False,
        ep03_fifo_size = 4096,  # Stream PC->FPGA FIFO (bytes); > 4096 enables free-space read gating.
        ep83_fifo_size = 8192,  # Stream FPGA->PC FIFO (bytes).
        tx_buf_size    = TX_MAX_PCT_SIZE, # TX packet payload RAM (bytes).
        sram_size      = 0x2000,
        dense_ram_packing = False,
        uart_fifo_depth = 16,   # UART TX/RX FIFO depth; 4 keeps them small in logic.
        **kwargs):

        # Platform ---------------------------------------------------------------------------------
        platform = get_platform(toolchain=toolchain)
        platform.vhd2v_force = False
        platform.dense_ram_packing = dense_ram_packing
        platform.add_platform_command("set_global_assignment -name VHDL_INPUT_VERSION VHDL_2008") # Enable VHDL-2008 support.
        platform.add_platform_command("set_global_assignment -name INTERNAL_FLASH_UPDATE_MODE \"DUAL IMAGES\"") # Required to access internal flash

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
            integrated_main_ram_size = 0x3800
            integrated_main_ram_init = [] if cpu_firmware is None else get_mem_data(cpu_firmware, endianness="little")
            integrated_sram_size     = sram_size
        elif flash_boot:
            integrated_rom_size      = 0
            integrated_rom_init      = []
            integrated_main_ram_size = 0
            integrated_main_ram_init = []
            integrated_sram_size     = sram_size
        else:
            integrated_rom_size      = 0x4000
            integrated_rom_init      = [0] if cpu_firmware is None else get_mem_data(cpu_firmware, endianness="little")
            integrated_main_ram_size = 0
            integrated_main_ram_init = []
            integrated_sram_size     = sram_size

        SoCCore.__init__(self, platform, sys_clk_freq,
            ident                    = "LiteX SoC on LimeSDR-Mini-V1",
            ident_version            = True,
            cpu_type                 = cpu_type,
            cpu_variant              = cpu_variant,
            integrated_rom_size      = integrated_rom_size,
            integrated_rom_init      = integrated_rom_init,
            integrated_sram_size     = integrated_sram_size,
            integrated_main_ram_size = integrated_main_ram_size,
            integrated_main_ram_init = integrated_main_ram_init,
            with_uart                = False, #needs to be false to be able to add uart manually
            # with_uartbone            = with_uartbone,
            # uart_name                = {True: "crossover", False:"serial"}[with_uartbone],
        )

        if gold_img:
            self.add_constant("GOLDEN_IMAGE")

        # 1 for CSR
        # 2 for FTDI
        self.add_constant("LMS64C_METHOD",2)

        serial_signals = Record(layout=[("tx", 1), ("rx", 1)])
        self.add_uart(name="uart", uart_name={True: "crossover", False:"serial"}[with_uartbone], baudrate=115200, fifo_depth=uart_fifo_depth, with_dynamic_baudrate=False, uart_pads=serial_signals)
        if with_uartbone:
            self.add_uartbone_mod(baudrate=115200, with_dynamic_baudrate=False, uart_pads=serial_signals)

        # Avoid stalling CPU at startup.
        self.uart.add_auto_tx_flush(sys_clk_freq=sys_clk_freq, timeout=1, interval=128)

        # Automatically jump to pre-initialized firmware.
        if not flash_boot:
            self.add_constant("ROM_BOOT_ADDRESS", self.mem_map["main_ram"])

        # Define platform name constant.
        self.add_constant(platform.name.upper())

        # CRG --------------------------------------------------------------------------------------
        self.crg = _CRG(platform, sys_clk_freq)

        # I2C Bus0 (LM75 & EEPROM) -----------------------------------------------------------------
        self.i2c0 = LiteI2C(sys_clk_freq=sys_clk_freq,pads=platform.request("FPGA_I2C"),clock_domain="sys")

        # SPI (LMS7002 & DAC) ----------------------------------------------------------------------
        self.add_spi_master(name="spimaster", pads=platform.request("FPGA_SPI"), data_width=32, spi_clk_freq=10e6)

        # Internal Flash ---------------------------------------------------------------------------
        self.internal_flash = Max10OnChipFlash(platform, {True:cpu_firmware, False: None}[flash_boot])

        internal_flash_region = SoCRegion(
                origin = 0x100000, # keep original addr
                size   = 0x8C000,
                mode   = "rwx")
        self.bus.add_slave("internal_flash", self.internal_flash.bus, internal_flash_region)

        if flash_boot:
            self.bus.add_region("rom", SoCRegion(
                origin = self.bus.regions["internal_flash"].origin,
                size   = 32768 * 2,
                linker = True)
            )

            # Automatically jump to pre-initialized firmware.
            self.add_constant("ROM_BOOT_ADDRESS", self.mem_map["main_ram"])
            self.cpu.set_reset_address(self.bus.regions["rom"].origin)

        # Max10 Dual Cfg ---------------------------------------------------------------------------
        self.dual_cfg = Max10DualCfg(platform)
        dual_cfg_region = SoCRegion(
                origin = 0x900000,
                size   = 0x100,
                mode   = "rwx")
        self.bus.add_slave("dual_cfg", self.dual_cfg.bus, dual_cfg_region)

        # SPI Flash --------------------------------------------------------------------------------
        if with_spi_flash:
            from litespi.modules import W25Q128JV
            from litespi.opcodes import SpiNorFlashOpCodes as Codes

            self.add_spi_flash(mode="1x", clk_freq=100_000, module=W25Q128JV(Codes.READ_1_1_1), with_master=True)

        # LimeTop ----------------------------------------------------------------------------------

        revision_pads = platform.request("revision")
        revision_pads.BOM_VER = Cat(revision_pads.BOM_VER0, revision_pads.BOM_VER1, revision_pads.BOM_VER2)

        limetop  = LimeTop(self, platform,
            vendor               ="altera",
            family               ="max10",
            rx_fixed_packet_size = True,
            one_chnl             = True,
            LMS_DIQ_WIDTH        = LMS_DIQ_WIDTH,
            sink_width           = STRM0_FPGA_RX_RWIDTH,
            sink_clk_domain      = "ft601",
            source_width         = STRM0_FPGA_TX_WWIDTH,
            source_clk_domain    = "ft601",
            TX_N_BUFF            = TX_N_BUFF,
            TX_MAX_PCT_SIZE      = tx_buf_size,
            with_rx_tx_top       = with_rx_tx_top,
            with_lms7002         = with_lms7002,

            # FPGACFG.
            board_id             = 0x0011,
            major_rev            =  MajorRevision if not gold_img else 0xDEAD,
            compile_rev          =  CompileRevision if not gold_img else 0xDEAD,
            revision_pads        = revision_pads,

            with_event_manager   = False,
            with_clk_cfg_irq     = False,
        )
        # Make sure all sync statements happen on ft601 clock domain.
        # limetop = ClockDomainsRenamer({"sys": "ft601"})(limetop)
        self.limetop = limetop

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
        if with_rx_tx_top:
            self.comb +=[
                self.general_periph.led1_r_in.eq(self.limetop.lms7002_top.lms7002_clk.pll_locked),
            ]
        self.comb += [
            # General_periph active signals not driven for mini V1
            self.general_periph.ep03_active.eq(0),
            self.general_periph.ep83_active.eq(0),
        ]

        # cpu_busy(gpo) & busy_delay ---------------------------------------------------------------
        self._gpo = CSRStorage(description="GPO interface", fields=[
            CSRField("cpu_busy", size=1, offset=0, description="CPU state.", values=[
                ("``0b0``", "IDLE."),
                ("``0b1``", "BUSY."),
            ])
        ])

        # Tst Top / Clock Test ---------------------------------------------------------------------
        self.tst_top = TstTop(platform, ClockSignal("ft601"), ClockSignal("lmk"))
        if with_lms7002:

            self.comb += [
                # General Periph <-> RXTX Top.
                self.general_periph.tx_txant_en.eq(self.limetop.rxtx_top.tx_path.tx_txant_en),
            ]

        # Assign UART signals to general periph
        self.comb += [
            self.general_periph.gpio_out_val[8].eq(serial_signals.tx),
            serial_signals.rx.eq(self.general_periph.gpio_in_val[9]),
            ]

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
            s_clk_domain       = "ft601",
            m_clk_domain       = "ft601",
        )

        self.comb += [
            self.ft601.source.connect(self.limetop.sink),
            self.limetop.source.connect(self.ft601.sink),
        ]

        if with_rx_tx_top:
            self.comb += [
                self.limetop.rxtx_top.tx_path.ext_reset_n.eq(self.limetop.fpgacfg.rx_en),
                # FT601 <-> RXTX Top.
                self.ft601.stream_fifo_fpga_pc_reset_n.eq(self.limetop.stream_start_controller.rx_en),
                self.ft601.stream_fifo_pc_fpga_reset_n.eq(self.limetop.stream_start_controller.rx_en),
            ]

        # Timing Constraints -----------------------------------------------------------------------

        # FIXME: Add timing constraints.
        # LMS7002M constrains
        # TODO: The SDC file for LMS7002M is currently added directly in the platform. Find a cleaner way to add constraints without cluttering this file.

        # FT601 constraints.
        platform.toolchain.additional_sdc_commands.append("set_input_delay -max 7.0 -clock [get_clocks FT_CLK] [get_ports {FT_RXFn FT_TXEn}]")
        platform.toolchain.additional_sdc_commands.append("set_input_delay -max 7.0 -clock [get_clocks FT_CLK] [get_ports {FT_BE[*] FT_D[*]}]")
        platform.toolchain.additional_sdc_commands.append("set_input_delay -min 4.0 -clock [get_clocks FT_CLK] [get_ports {FT_RXFn FT_TXEn}] -add_delay")
        platform.toolchain.additional_sdc_commands.append("set_input_delay -min 4.0 -clock [get_clocks FT_CLK] [get_ports {FT_BE[*] FT_D[*]}] -add_delay")

        platform.toolchain.additional_sdc_commands.append("set_output_delay -max 0.5 -clock [get_clocks FT_CLK] [get_ports FT_WRn] -add_delay")
        platform.toolchain.additional_sdc_commands.append("set_output_delay -min 0.5 -clock [get_clocks FT_CLK] [get_ports FT_WRn] -add_delay")
        platform.toolchain.additional_sdc_commands.append("set_output_delay -max 0.5 -clock [get_clocks FT_CLK] [get_ports {FT_BE[*] FT_D[*]}] -add_delay")
        platform.toolchain.additional_sdc_commands.append("set_output_delay -min 0.5 -clock [get_clocks FT_CLK] [get_ports {FT_BE[*] FT_D[*]}] -add_delay")

        # Clock groups.
        platform.toolchain.additional_sdc_commands.append(
            "set_clock_groups -asynchronous "
            "-group {LMK_CLK FPGA_SPI_SCLK FPGA_SPI_SCLK_out DUAL_BOOT_CLK ONCHIP_FLASH_CLK FPGA_SPI_SCLK_FPGA} "
            "-group {FT_CLK} "
            "-group {LMS_MCLK2} "
            "-group {TX_C0} "
            "-group {TX_C1 LMS_FCLK1} "
            "-group {RX_C2} "
            "-group {RX_C3 LMS_FCLK2}"
        )

        # False path constraints.
        platform.toolchain.additional_sdc_commands.append("set_false_path -from [get_clocks LMS_MCLK1]")
        platform.toolchain.additional_sdc_commands.append("set_false_path -from [get_clocks LMS_MCLK2] -to [get_clocks LMS_MCLK2]")
        platform.toolchain.additional_sdc_commands.append("set_false_path -from [get_clocks LMS_MCLK2_VIRT] -to [get_clocks LMS_MCLK2]")

        # Timing constrains for Low sample rate path delay on LCELL combinational cells
        platform.toolchain.additional_sdc_commands.append("set_net_delay 	-max 5.1 -from [get_pins -compatibility_mode *lcell*|combout*]")
        platform.toolchain.additional_sdc_commands.append("set_net_delay 	-min 4 -from [get_pins -compatibility_mode *lcell*|combout*]")

    # LiteScope Analyzer Probes --------------------------------------------------------------------

    def add_ft601_ctrl_probe(self):
        analyzer_signals = [
            self.fifo_ctrl.ctrl_fifo.rd,
            self.fifo_ctrl.ctrl_fifo.rdata,
            self.fifo_ctrl.ctrl_fifo.empty,
            self.fifo_ctrl.ctrl_fifo.wr,
            self.fifo_ctrl.ctrl_fifo.wdata,
            self.fifo_ctrl.ctrl_fifo.full,
            self.fifo_ctrl.fifo_reset,

            self.ft601.ctrl_fifo.rd,
            self.ft601.ctrl_fifo.rdata,
            self.ft601.ctrl_fifo.empty,
            self.ft601.ctrl_fifo.wr,
            self.ft601.ctrl_fifo.wdata,
            self.ft601.ctrl_fifo.full,
            self.ft601.ctrl_fifo_fpga_pc_reset_n,
        ]
        self.analyzer = LiteScopeAnalyzer(analyzer_signals,
            depth        = 1024,
            clock_domain = "sys",
            register     = True,
            csr_csv      = "analyzer.csv"
        )

    def add_i2c0_signals_probe(self):
        analyzer_signals = [
            self.i2c0.pads.scl,
            self.i2c0.pads.sda,
        ]
        self.analyzer = LiteScopeAnalyzer(analyzer_signals,
            depth        = 2048,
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
    parser = argparse.ArgumentParser(description="LimeSDR-Mini-V1 LiteX Gateware.", formatter_class=argparse.ArgumentDefaultsHelpFormatter)

    # Argument groups are shown as tabs in build_gui.py.
    build_args = parser.add_argument_group("Build")
    build_args.add_argument("--build",       action="store_true", help="Build bitstream.")
    build_args.add_argument("--toolchain",   default="quartus", help="FPGA toolchain.", choices=["quartus"])
    build_args.add_argument("--golden",      action="store_true", help="Build golden image instead of user")
    build_args.add_argument("--no-soc-json", action="store_true", help="Disable automatic SoC hierarchy and netlist JSON generation.")
    build_args.add_argument("--doc",         action="store_true", help="Generate SOC ducumentation")

    program_args = parser.add_argument_group("Program")
    program_args.add_argument("--flash", action="store_true", help="Flash bitstream.")
    program_args.add_argument("--cable", default="ft2232", help="JTAG cable.")

    features_args = parser.add_argument_group("Features")
    features_args.add_argument("--with-bios",      action="store_true", help="Enable LiteX BIOS.")
    features_args.add_argument("--with-spi-flash", action="store_true", help="Enable SPI Flash (MMAPed).")

    # USB streaming buffers (bytes). Unset options take the user or golden defaults below.
    tuning_args = parser.add_argument_group("Tuning")
    tuning_args.add_argument("--ep03-fifo-size",    default=None, type=int, help="Stream PC->FPGA (TX) FIFO size in bytes. >4096 lets the next USB read overlap the TX drain. Default: 5120 user, 4096 golden.")
    tuning_args.add_argument("--ep83-fifo-size",    default=None, type=int, help="Stream FPGA->PC (RX) FIFO size in bytes. Default: 12288 user, 8192 golden.")
    tuning_args.add_argument("--tx-buf-size",       default=None, type=int, help="TX packet payload RAM in bytes (one 4096 B packet carries 4080 B payload). Default: 16384 user, 8192 golden.")
    tuning_args.add_argument("--uart-fifo-depth",   default=None, type=int, help="UART TX/RX FIFO depth (firmware console output only). 4 keeps the FIFOs small in logic: frees their 2 M9K, saves LEs near the M9K limit. Default: 4 user, 16 golden.")
    tuning_args.add_argument("--dense-ram-packing", action="store_true", help="Put shallow wide buffers (16 x 130 TX sample FIFO) in registers to save 3 M9K (costs LEs).")
    tuning_args.add_argument("--sram-size",         default=None, type=lambda x: int(x, 0), help="CPU SRAM size in bytes. Default: 0x1000 user, 0x2000 golden.")

    debug_args = parser.add_argument_group("Debug")
    debug_args.add_argument("--with-uartbone",           action="store_true", help="Enable UARTBone.")
    # Litescope Analyzer Probes.
    probeopts = debug_args.add_mutually_exclusive_group()
    probeopts.add_argument("--with-ft601-ctrl-probe",   action="store_true", help="Enable FT601 Ctrl Probe.")
    probeopts.add_argument("--with-i2c0-signals-probe", action="store_true", help="Enable I2C0 SDA/SCL Probe.")

    args = parser.parse_args()

    platform = get_platform(args.toolchain)

    # User image: larger USB stream buffers (~233 us TX underrun tolerance); the 4 KB SRAM and
    # 4-deep UART FIFOs free the M9K they need (61/61 M9K). Golden image keeps the original layout.
    defaults = USER_IMG_DEFAULTS if not args.golden else GOLDEN_IMG_DEFAULTS
    for name, value in defaults.items():
        if getattr(args, name) is None:
            setattr(args, name, value)

    cpu_firmware = "firmware/firmware" + {True: ".bin", False: ".hex"}[args.golden]
    cpu_firmware = os.path.join(os.path.abspath(os.path.dirname(".")), cpu_firmware)

    output_dir = os.path.abspath(os.path.join("build", platform.name))
    if args.golden:
        output_dir = output_dir + "_golden"

    # Only program the existing images: skip SoC elaboration, firmware build and documentation.
    program_only = is_program_only(args)

    # Build SoC.
    for run in range(0 if program_only else 2):
        prepare = (run == 0)
        build   = ((run == 1) & args.build)
        # SoC.
        soc = BaseSoC(
            toolchain      = args.toolchain,
            with_bios      = args.with_bios,
            with_rx_tx_top = not args.golden,
            with_lms7002   = not args.golden,
            flash_boot     = not args.golden,
            with_uartbone  = args.with_uartbone,
            with_spi_flash = args.with_spi_flash,
            cpu_firmware   = None if prepare else cpu_firmware,
            gold_img       = args.golden,
            ep03_fifo_size = args.ep03_fifo_size,
            ep83_fifo_size = args.ep83_fifo_size,
            tx_buf_size    = args.tx_buf_size,
            sram_size      = args.sram_size,
            dense_ram_packing = args.dense_ram_packing,
            uart_fifo_depth   = args.uart_fifo_depth,
        )
        # LiteScope Analyzer Probes.
        if args.with_ft601_ctrl_probe:
            assert args.with_uartbone
            soc.add_ft601_ctrl_probe()
        if args.with_i2c0_signals_probe:
            assert args.with_uartbone
            soc.add_i2c0_signals_probe()

        # Always generate SoC hierarchy JSON during prepare pass unless disabled.
        if prepare and not args.no_soc_json:
            soc.print_soc_hierarchy_json()

        # Builder.
        builder = Builder(soc, output_dir=output_dir, csr_csv="csr.csv", bios_console="lite", libc_mode="full")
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
            is_golden = {
                True  : 1,
                False : 0,
            }[args.golden]
            # Create a makefile fragment with board specific variables
            # delete old one if it exists
            env_mak = os.path.join("firmware", "env.mak")
            if os.path.exists(env_mak):
                os.remove(env_mak)
            with open(env_mak, "w") as f:
                f.write(f"BUILD_DIR={builder.output_dir}\n")
                f.write(f"TARGET={soc.platform.name.upper()}\n")
                f.write(f"LINKER={linker}\n")
                f.write(f"GOLDEN={is_golden}\n")
                f.write("BSP_PROJECT_DIR=bsp/LimeSDR_Mini_V1\n")
            os.system(f"cd firmware && make clean all")
            assert os.path.exists(cpu_firmware), f"Error: {cpu_firmware} not available"

    # Prepare pof/rpd files.
    # TODO: add logic so that image generation could use a prebuilt gold image if possible, or requested
    golden_sof = os.path.join(output_dir + "_golden", "gateware/limesdr_mini_v1.sof")
    if os.path.exists(golden_sof):
        image    = "bitstream/LimeSDR_Mini_V1/LimeSDR-Mini_lms7_trx_HW_1.2"
        user_sof = os.path.join(output_dir, "gateware/limesdr_mini_v1.sof")
        if args.flash:
            require_image(user_sof)

        # When only programming, convert again only if the golden or user bitstream is newer.
        def is_outdated():
            sof_time = max(os.path.getmtime(user_sof), os.path.getmtime(golden_sof))
            return not os.path.exists(image + ".svf") or os.path.getmtime(image + ".svf") < sof_time

        if not program_only or is_outdated():
            if os.system("quartus_cpf -c gateware/gen_pof_file.cof") == 0:
                os.system(f"quartus_cpf -c -q 25MHz -g 3.3 -n p {image}.pof {image}.svf")

        # Flash Bitstream.
        if args.flash:
            if is_outdated():
                sys.exit(f"Error: {image}.svf is older than the bitstreams, check the quartus_cpf conversion.")
            prog = platform.create_programmer(cable=args.cable)
            prog.flash(0, image + ".svf")

    else:
        print("RPD/POF: Disabled. Missing Golden bitstream")

        if args.flash:
            print("Can't flash bitstream: Please build golden before.")

    # Generate Litex Documentation files and if --doc option is used build also
    if not program_only:
        build_name = soc.build_name.replace("_", "-")
        soc.generate_documentation(build_name, build_html=args.doc)

if __name__ == "__main__":
    main()
