#!/usr/bin/env python3

#
# This file is part of LimeSDR_GW.
#
# Copyright (c) 2024-2025 Lime Microsystems.
#
# SPDX-License-Identifier: Apache-2.0

import os
import sys
import argparse
import subprocess
from functools import partial

import litepcie.frontend.dma
from migen import *

from migen.genlib.cdc import MultiReg

from litex.gen import *

from boards.platforms import limesdr_xtrx_platform, fairwaves_xtrx_platform

from litex.soc.interconnect     import stream
from litex.soc.interconnect.csr import *
from litex.soc.interconnect.axi import AXIStreamInterface

from litex.soc.integration.soc      import *
from litex.soc.integration.soc_core import *
from litex.soc.integration.builder  import *

from litex.soc.cores.clock     import *
from litex.soc.cores.led       import LedChaser
from litex.soc.cores.icap      import ICAP
from litex.soc.cores.xadc      import XADC
from litex.soc.cores.dna       import DNA
from litex.soc.cores.gpio      import GPIOOut
from litex.soc.cores.spi_flash import S7SPIFlash
from litei2c import LiteI2C
from litex.soc.cores.spi       import SPIMaster

from litex.soc.cores.cpu.vexriscv_smp import VexRiscvSMP

from litepcie.phy.s7pciephy import S7PCIEPHY

from litescope import LiteScopeAnalyzer

from gateware.aux      import AUX
from gateware.GpioTop  import GpioTop
from gateware.GNSSTop import GNSSTop
from gateware.LimeTop  import LimeTop
from gateware.Revision import *
from gateware.helpers import write_module_hierarchy_json
from gateware.xtrx_rfsw import xtrx_rfsw

# Constants ----------------------------------------------------------------------------------------

STRM0_FPGA_RX_RWIDTH = 64    # Stream PC->FPGA, rd width
STRM0_FPGA_TX_WWIDTH = 64    # Stream FPGA->PC, wr width
LMS_DIQ_WIDTH        = 12
TX_IN_PCT_HDR_SIZE   = 16
# TX buffer: shared payload RAM holds up to TX_MAX_PCT_SIZE bytes total,
# split across at most TX_N_BUFF queued packets.
TX_MAX_PCT_SIZE      = 16384 # Total payload RAM capacity in bytes
TX_N_BUFF            = 16     # Metadata FIFO depth; does not increase payload RAM

# CRG ----------------------------------------------------------------------------------------------

class CRG(LiteXModule):
    def __init__(self, platform, sys_clk_freq):
        self.cd_sys    = ClockDomain()
        self.cd_idelay = ClockDomain()
        self.cd_usb = ClockDomain()
        self.cd_xo_fpga = ClockDomain()

        # # #
        if platform.default_clk_name == "clk26":
            self.clk26 = platform.request("clk26")

            self.comb += self.cd_xo_fpga.clk.eq(self.clk26)
        else: # Fairwaves XTRX
            self.clk60 = platform.request("clk60")

            self.comb += self.cd_xo_fpga.clk.eq(self.clk60)

        # Clk / Rst.
        clk125 = ClockSignal("pcie")
        rst125 = ResetSignal("pcie")

        # PLL.
        self.pll = pll = S7MMCM(speedgrade=-2)
        self.comb += pll.reset.eq(rst125)
        pll.register_clkin(clk125, 125e6)
        pll.create_clkout(self.cd_idelay, 200e6, margin=0)
        pll.create_clkout(self.cd_sys,    sys_clk_freq, margin=0)
        pll.create_clkout(self.cd_usb, 26e6, margin=0)

        # IDelayCtrl.
        self.idelayctrl = S7IDELAYCTRL(self.cd_idelay)

# LMS Control CSR----------------------------------------------------------------------------------------
class CNTRL_CSR(LiteXModule):
    def __init__(self, ndmas, nuart):
        self.cntrl          = CSRStorage(512, 0, atomic_write=True)
        self.enable         = CSRStorage()
        self.test           = CSRStorage(32)
        self.ndma           = CSRStatus(4, reset=ndmas)
        self.enable_both    = CSRStorage()
        self.nuart          = CSRStatus(4, reset=nuart)

        # Create event manager for interrupt
        self.ev = EventManager()
        self.ev.cntrl_isr = EventSourcePulse()
        self.ev.finalize()

        # Big CSR word ordering places the header at [480:512]; status is byte 1.
        # re accompanies the committed packet, so replies must not raise an event.
        request_status = self.cntrl.storage[488:496]
        self.comb += self.ev.cntrl_isr.trigger.eq(
            self.cntrl.re & (request_status == 0)
        )

# periphcfg
class periphcfg_csr(LiteXModule):
    def __init__(self):
        self.BOARD_GPIO_OVRD        = CSRStorage(16, reset=2)
        self.BOARD_GPIO_RD          = CSRStorage(16, reset=0)
        self.BOARD_GPIO_DIR         = CSRStorage(16, reset=0)
        self.BOARD_GPIO_VAL         = CSRStorage(16, reset=0)
        self.PERIPH_INPUT_SEL_0     = CSRStorage(16, reset=0)
        self.PERIPH_INPUT_RD_0      = CSRStorage(16, reset=0)
        self.PERIPH_INPUT_RD_1      = CSRStorage(16, reset=0)
        self.PERIPH_OUTPUT_OVRD_0   = CSRStorage(16, reset=0)
        self.PERIPH_OUTPUT_VAL_0    = CSRStorage(16, reset=0)
        self.PERIPH_OUTPUT_OVRD_1   = CSRStorage(16, reset=0)
        self.PERIPH_OUTPUT_VAL_1    = CSRStorage(16, reset=0)
        self.PERIPH_EN              = CSRStorage(16, reset=0)
        self.PERIPH_SEL             = CSRStorage(16, reset=0)

# BaseSoC -----------------------------------------------------------------------------------------

class BaseSoC(SoCCore):
    SoCCore.csr_map = {
        # SoC.
        "uart"        : 0,
        "icap"        : 1,

        # PCIe.
        "pcie_phy"    : 2, #10
        "pcie_msi"    : 3, #11
        "pcie_dma0"   : 5, #12
        "PCIE_UART0"  : 13,
        "PCIE_UART1"  : 14,

        "flash"       : 15,  # 10
        "xadc"        : 16,  # 11
        "dna"         : 17,  # 12

        # XTRX.
        "i2c0"        : 18,
        "i2c1"        : 19,

        "ppsdo"       : 22,
        # CNTRL
        "CNTRL"       : 26,

        # Analyzer.
        "analyzer"    : 31,

    }

    def __init__(self, board="limesdr", sys_clk_freq=int(100e6), cpu_type="picorv32",
        with_bios             = False,
        with_uartbone         = False,
        with_cpu              = True, cpu_firmware=None,
        with_jtagbone         = True,
        with_bscan            = False,
        with_ppsdo            = True,
        with_fft              = False,
        with_host_tcd_rx      = False,
        with_dma_stall_test   = False,
        rx_only               = False,
        flash_boot            = False,
        gold_img              = False,
        firmware_flash_offset = 0x220000,
    ):
        if with_dma_stall_test and not with_host_tcd_rx:
            raise ValueError("DMA stall test requires --with-host-tcd-rx")
        self.csr_map = dict(self.csr_map)
        if with_host_tcd_rx:
            self.csr_map["rx_host_tcd"] = 4  # Retain both PCIe UARTs.
        if with_host_tcd_rx and with_fft:
            raise ValueError("HostTCD RX cannot be combined with FFT")
        # Platform ---------------------------------------------------------------------------------
        platform = {
            "fairwaves_cs"  : fairwaves_xtrx_platform.Platform(variant="xc7a35t"),
            "fairwaves_pro" : fairwaves_xtrx_platform.Platform(variant="xc7a50t"),
            "limesdr"       : limesdr_xtrx_platform.Platform()
        }[board]

        if gold_img:
            platform.toolchain.additional_commands += platform.gold_img_commands
        else:
            platform.toolchain.additional_commands += platform.user_img_commands

        platform.name        = "limesdr_xtrx"
        platform.vhd2v_force = False

        # Enable Compressed Instructions.
        VexRiscvSMP.with_rvc = True
        # Enable JTAG.
        if with_bscan:
            assert cpu_type == "vexriscv_smp"
            VexRiscvSMP.privileged_debug     = True
            VexRiscvSMP.hardware_breakpoints = 4

        # SoCCore ----------------------------------------------------------------------------------
        assert cpu_type in ["vexriscv", "vexriscv_smp", "picorv32", "fazyrv", "firev"]

        cpu_variant = {
            "vexriscv"     : "minimal",
            "vexriscv_smp" : "standard",
            "picorv32"     : "minimal",
            "fazyrv"       : "standard",
            "firev"        : "standard",
        }[cpu_type]

        if with_bios:
            integrated_rom_size      = 0x6800
            integrated_rom_init      = []
            integrated_main_ram_size = 0x6800
            integrated_main_ram_init = [] if cpu_firmware is None else get_mem_data(cpu_firmware, endianness="little")
        else:
            integrated_rom_size      = 0x6800
            integrated_rom_init      = [0] if cpu_firmware is None else get_mem_data(cpu_firmware, endianness="little")
            integrated_main_ram_size = 0
            integrated_main_ram_init = []

        SoCCore.__init__(self, platform, sys_clk_freq,
            ident                    = f"LiteX SoC on {board.capitalize()} XTRX ",
            ident_version            = True,
            cpu_type                 = cpu_type,
            cpu_variant              = cpu_variant,
            integrated_rom_size      = integrated_rom_size,
            integrated_rom_init      = integrated_rom_init,
            integrated_sram_size     = 0x2000,
            integrated_main_ram_size = integrated_main_ram_size,
            integrated_main_ram_init = integrated_main_ram_init,
            with_uartbone            = with_uartbone,
            uart_name                = {True: "crossover", False:"serial"}[with_uartbone],
        )

        # 1 for CSR
        # 2 for FTDI
        self.add_constant("LMS64C_METHOD",1)

        # Avoid stalling CPU at startup.
        self.uart.add_auto_tx_flush(sys_clk_freq=sys_clk_freq, timeout=1, interval=128)

        # Define platform name constant.
        self.add_constant(platform.name.upper())

        self.periphcfg = periphcfg_csr()
        self.CNTRL = CNTRL_CSR(1, 2)
        self.irq.add("CNTRL")

        # CRG --------------------------------------------------------------------------------------
        self.crg = CRG(platform, sys_clk_freq)

        # JTAGBone ---------------------------------------------------------------------------------
        if with_jtagbone:
            self.add_jtagbone()
            platform.add_period_constraint(self.jtagbone_phy.cd_jtag.clk, 1e9/20e6)
            platform.add_false_path_constraints(self.jtagbone_phy.cd_jtag.clk, self.crg.cd_sys.clk)

        # JTAG CPU Debug ---------------------------------------------------------------------------
        if with_bscan:
            self.add_jtag_cpu_debug()

        # Leds -------------------------------------------------------------------------------------
        # self.led_pads = platform.request_all("user_led")
        self.led_placeholder = Signal()
        if gold_img:
            self.leds = LedChaser(
                pads         = self.led_placeholder,
                period       = 2,
                sys_clk_freq = sys_clk_freq
            )
            self.comb += platform.request("user_led",0).eq(self.led_placeholder)
            self.comb += platform.request("user_led",1).eq(self.led_placeholder)
        else:
            self.leds = LedChaser(
                pads         = platform.request_all("user_led"),
                period       = 1,
                sys_clk_freq = sys_clk_freq
            )

        # AXI MMAP ---------------------------------------------------------------------------------
        # AXI MMAP Bus (From CPU).
        self.mmap = axi.AXILiteInterface(address_width=32, data_width=32)
        self.ram  = axi.AXILiteSRAM(0x1000)
        self.comb += self.mmap.connect(self.ram.bus)
        # Connect MMAP interface to SoC.
        self.bus.add_slave(name="limetop_mmap", slave=self.mmap, region=SoCRegion(origin=0x4000_000, size=0x1000))

        # ICAP -------------------------------------------------------------------------------------
        self.icap = ICAP()
        self.icap.add_reload()
        self.icap.add_timing_constraints(platform, sys_clk_freq, self.crg.cd_sys.clk)

        # SPIFlash ---------------------------------------------------------------------------------
        if flash_boot:
            from litespi.modules import N25Q256A
            from litespi.opcodes import SpiNorFlashOpCodes as Codes
            self.add_spi_flash(mode="1x", module=N25Q256A(Codes.READ_1_1_1), with_master=False)

            # Add ROM linker region --------------------------------------------------------------------
            self.bus.add_region("flash", SoCRegion(
                origin = self.bus.regions["spiflash"].origin + firmware_flash_offset,
                size   = 0x40000, # 256kB
                linker = True)
            )
            # Automatically jump to pre-initialized firmware.
            self.add_constant("FLASH_BOOT_ADDRESS", self.bus.regions["flash"].origin)
        else:
            # Automatically jump to pre-initialized firmware.
            self.add_constant("ROM_BOOT_ADDRESS", self.mem_map["main_ram"])
            #self.flash_cs_n = GPIOOut(platform.request("flash_cs_n"))
            self.flash      = S7SPIFlash(platform.request("spiflash"), sys_clk_freq, 4e6)

        # Leds GPIO. -------------------------------------------------------------------------------
        gpio_top_led = platform.request("user_led2")
        self.gpio = GpioTop(platform, gpio_top_led)

        # XADC -------------------------------------------------------------------------------------
        self.xadc = XADC()

        # DNA --------------------------------------------------------------------------------------
        self.dna = DNA()
        self.dna.add_timing_constraints(platform, sys_clk_freq, self.crg.cd_sys.clk)

        # PCIe -------------------------------------------------------------------------------------
        self.pcie_phy = S7PCIEPHY(platform, platform.request(f"pcie_x2"),
            data_width  = 64,
            bar0_size   = 0x40000,
            cd          = "sys",
        )
        self.pcie_phy.update_config({
            #"pcie_id_if"               : "false",  #check this
            "Bar0_64bit"               : "true",
            "Bar0_Prefetchable"        : "false",
            "Vendor_ID"                : "2058",
            "Device_ID"                : "001B",
            "Base_Class_Menu"          : "Wireless_controller",
            "Sub_Class_Interface_Menu" : "Other_type_of_wireless_controller",
            "Class_Code_Base"          : "0D",
            "Class_Code_Sub"           : "80",
            "Revision_ID"              : "0001",
            "Subsystem_Vendor_ID"      : "2058",
            "Subsystem_ID"             : "0001",
            "MSI_64b"                  : "true",
            "MSIx_Table_BIR"           : "BAR_1:0",
            "MSIx_PBA_BIR"             : "BAR_1:0"

            }
        )
        self.add_pcie(phy=self.pcie_phy, address_width=64, ndmas=1,
            with_dma_buffering    = not with_host_tcd_rx, dma_buffering_depth=8192,
            with_dma_loopback     = False,
            with_dma_synchronizer = False,
            with_msi              = True
        )
        platform.add_false_path_constraints(self.crg.cd_sys.clk, self.pcie_phy.cd_pcie.clk)

        if with_host_tcd_rx:
            from gateware.fpga_host_descriptor_table import FPGAHostDescriptorTable
            from gateware.LimeDFB.host_tcd_rx.src.host_tcd_rx import HostTCDRX
            self.rx_host_tcd = host = FPGAHostDescriptorTable(
                dma_base=self.mem_map["csr"] + self.csr_map["pcie_dma0"] * self.csr.paging,
                depth=16, dma_table_depth=256, split_size=4096,
                alignment=32, max_channels=2,
                with_payload_commands=True, payload_block_samples=1024, with_abort=True)
            self.bus.add_master(name="rx_host_tcd", master=host.bus)
            self.comb += host.child_retired.eq(
                self.pcie_dma0.writer.table.source.valid & self.pcie_dma0.writer.table.source.ready)

        # I2C Bus0 ---------------------------------------------------------------------------------
        # - Temperature Sensor (TMP108  @ 0x4a) Lime: (TMP1075 @ 0x4b).
        # - PMIC-LMS           (LP8758  @ 0x60).
        # - VCTCXO DAC         Rev4: (MCP4725 @ 0x62) Rev5: (DAC60501 @ 0x4b) Lime: (AD5693 @ 0x4c).
        self.i2c0 = LiteI2C(sys_clk_freq=sys_clk_freq,pads=platform.request("i2c", 0),clock_domain="sys")

        # I2C Bus1 ---------------------------------------------------------------------------------
        # PMIC-FPGA (LP8758 @ 0x60).
        self.i2c1 = LiteI2C(sys_clk_freq=sys_clk_freq,pads=platform.request("i2c", 1),clock_domain="sys")

        # PMIC-FPGA --------------------------------------------------------------------------------
        # Buck0: 1.0V VCCINT + 1.0V MGTAVCC.
        # Buck1: 1.8V/3.3V VCCIO (DIGPRVDD2/DIGPRVDD3/DIGPRPOC + VDD18_TXBUF of LMS + Bank 0/14/16/34/35 of FPGA).
        # Buck2: 1.2V MGTAVTT + 1.2V VDLMS (VDD12_DIG / VDD_SPI_BUF / DVDD_SXR / DVDD_SXT / DVDD_CGEN).
        # Buck3: 1.8V VCCAUX  + 1.8V VDLMS (VDD18_DIG).

        # PMIC-LMS ---------------------------------------------------------------------------------
        # Buck0: +2.05V (used as input to 1.8V LDO for LMS analog 1.8V).
        # Buck1: +3.3V rail.
        # Buck2: +1.75V (used as input to 1.4V LDO for LMS analog 1.4V).
        # Buck3: +1.5V  (used as input to 1.25V LDO for LMS analog 1.25V).

        # Aux -------------------------------------------------------------------------------------
        self.aux = AUX(platform.request("aux"))

        # Timing Constraints/False Paths -----------------------------------------------------------
        platform.toolchain.pre_placement_commands.append(
            "set_clock_groups "
            "-group [get_clocks -include_generated_clocks main_crg_clkout1] "
            "-group [get_clocks -include_generated_clocks main_s7pciephy_clkout0] "
            "-group [get_clocks -include_generated_clocks main_s7pciephy_clkout1] "
            "-group [get_clocks -include_generated_clocks main_s7pciephy_clkout2] "
            "-group [get_clocks -include_generated_clocks main_s7pciephy_clkout3] "
            "-group [get_clocks -include_generated_clocks txoutclk_x0y0] "
            "-group [get_clocks -include_generated_clocks rxclk_global_clk] "
            "-group [get_clocks -include_generated_clocks txclk_global_clk] "
            "-group [get_clocks -include_generated_clocks clk26] "
            "-group [get_clocks -include_generated_clocks jtag_clk] "
            "-group [get_clocks -include_generated_clocks icap_clk] "
            "-group [get_clocks -include_generated_clocks dna_clk] "
            "-asynchronous"
        )

        # LimeTOP ----------------------------------------------------------------------------------
        # Revision Pads with 4-bit padding (MSB = 0)
        revision_pads = platform.request("revision")
        padded_revision_pads = Record([
            ("HW_VER",  4),
            ("BOM_VER", 4),
        ])
        self.comb += [
            padded_revision_pads.HW_VER.eq(Cat(revision_pads.HW_VER, 0)),
            padded_revision_pads.BOM_VER.eq(Cat(revision_pads.BOM_VER, 0)),
        ]

        self.limetop = LimeTop(self, platform, vendor="xilinx",
            # Configuration.
            LMS_DIQ_WIDTH        = 12,
            sink_width           = 64,
            sink_clk_domain      = "sys",
            source_width         = 64,
            source_clk_domain    = "sys",
            TX_N_BUFF            = TX_N_BUFF,
            TX_MAX_PCT_SIZE      = TX_MAX_PCT_SIZE,
            # Use default value
            # tx_buffer_size       = 512,

            with_rx_tx_top       = True,
            with_fft             = with_fft,

            # FPGACFG.
            board_id             = 27,
            # GOLD image can be recocgnized by 0xDEAD in major and compile revisions
            major_rev            =  MajorRevision if not gold_img else 0xDEAD,
            compile_rev          =  CompileRevision if not gold_img else 0xDEAD,
            revision_pads        =  padded_revision_pads,
            # TODO: maybe it's possible to implement check automatically?
            soc_has_timesource   = True,
            # A shallow asynchronous-read completion FIFO maps to LUT RAM on
            # Artix-7, avoiding sparse BRAM allocation for 768-bit records.
            rx_path_factory      = partial(HostTCDRX, completion_depth=64,
                completion_buffered=False) if with_host_tcd_rx else None,
            with_tx              = not rx_only,
        )
        if with_host_tcd_rx:
            rx = self.limetop.rxtx_top.rx_path
            self.comb += [host.command.connect(rx.command),
                host.payload_iq12.eq(rx.active_iq12), rx.child_retired.eq(host.child_retired),
                rx.abort.eq(host.rx_abort), host.rx_abort_ack.eq(rx.abort_ack),
                rx.capture_inhibit.eq(host.rx_capture_hold),
                rx.flush_allowed.eq((~self.limetop.stream_start_controller.rx_en | host.rx_capture_hold) &
                    ~host.busy.status & ~self.pcie_dma0.writer.enable)]
            name = "PCIE_DMA0_WRITER"
            index = sorted(self.msis).index(name)
            self.msis[name] = Mux(host.busy.status, host.irq, self.pcie_dma0.writer.irq) | rx.irq
            self.comb += self.pcie_msi.irqs[index].eq(self.msis[name])
            self.add_constant("WITH_HOST_TCD_RX")

        # VCTCXO -----------------------------------------------------------------------------------
        vctcxo_pads = platform.request("vctcxo")
        self.comb  += vctcxo_pads.sel.eq(self.limetop.fpgacfg.ext_clk)
        self.comb  += vctcxo_pads.en.eq(self.limetop.fpgacfg.tcxo_en)

        if with_dma_stall_test:
            from gateware.dma_stall_test import DMAStallTest
            self.dma_stall_test = DMAStallTest(self.limetop.source, self.pcie_dma0.sink)
        else:
            self.comb += self.limetop.source.connect(self.pcie_dma0.sink, keep={"valid", "ready", "last", "data"}),

        if not rx_only:
            # PCIE DMA -> TX Path -> LMS7002 Pipeline.
            self.comb += [
                self.pcie_dma0.source.connect(self.limetop.sink, omit=["ready"]),
                self.pcie_dma0.source.ready.eq((self.limetop.sink.ready & self.limetop.fpgacfg.rx_en) | ~self.pcie_dma0.reader.enable),
            ]

            self.comb += self.limetop.rxtx_top.tx_path.ext_reset_n.eq(self.pcie_dma0.reader.enable)
        else:
            self.comb += [self.pcie_dma0.source.ready.eq(1), self.limetop.sink.valid.eq(0)]
            self.add_constant("RX_ONLY")


        # RF Switches -------------------------------------------------------------------------------
        rfsw_pads         = platform.request("rf_switches")
        self.rfsw_control = xtrx_rfsw(platform, rfsw_pads)
        #self.comb += rfsw_pads.tx.eq(1)
        self.comb +=  self.rfsw_control.AUTO_IN.eq(self.limetop.lms7002_top.tx_ant_en)

        # LMS SPI -----------------------------------------------------------------------------------

        self.add_spi_master(name="spimaster", pads=platform.request("lms7002m_spi"), data_width=32, spi_clk_freq=1e6)

        # Interrupt --------------------------------------------------------------------------------

        self.irq.add("limetop")

        # GPS serial connected to LimeUART0
        self.pps_internal = Signal()
        from litex.soc.cores.uart import UARTPHY
        from litex.soc.cores.uart import UART

        self.gps_pads       = platform.request("gps")
        gnss_uart_pads = self.platform.request("gps_serial", loose=True)
        gnss_uart_phy  = UARTPHY(gnss_uart_pads, clk_freq=self.sys_clk_freq, baudrate=9600)
        pcie_uart0     = UART(gnss_uart_phy, tx_fifo_depth=64, rx_fifo_depth=16, rx_fifo_rx_we=True)
        self.add_module(name=f"PCIE_UART0_phy", module=gnss_uart_phy)
        self.add_module(name="PCIE_UART0", module=pcie_uart0)

        # Get UTC time from GNSS, assign UTC data to timestamp logic in rx_path
        self.gnsstop = GNSSTop(self)
        self.comb += [
            self.gnsstop.sink.data.eq (gnss_uart_phy.source.data ),
            self.gnsstop.sink.valid.eq(gnss_uart_phy.source.valid),
            self.gnsstop.pps.eq        (self.pps_internal        ),
            self.limetop.time_seconds.eq(self.gnsstop.zda_parser.time_seconds),
            self.limetop.time_minutes.eq(self.gnsstop.zda_parser.time_minutes),
            self.limetop.time_hours.eq  (self.gnsstop.zda_parser.time_hours  ),
            self.limetop.time_day.eq    (self.gnsstop.zda_parser.time_day    ),
            self.limetop.time_month.eq  (self.gnsstop.zda_parser.time_month  ),
            self.limetop.time_year.eq   (self.gnsstop.zda_parser.time_year   ),
            self.limetop.rxtx_top.rx_path.pps.eq(self.gnsstop.zda_parser.pps ),
        ]
        # CLK Tests --------------------------------------------------------------------------------

        from gateware.LimeDFB.self_test.clk_no_ref_test import clk_no_ref_test
        from gateware.LimeDFB.self_test.singl_clk_with_ref_test import singl_clk_with_ref_test
        self.sys_clock_test = clk_no_ref_test(platform=platform,test_clock_domain="sys")
        self.comb += self.sys_clock_test.RESET_N.eq(self.crg.pll.locked)

        self.lms_clock_test = singl_clk_with_ref_test(platform=platform,test_clock_domain="xo_fpga"
            , ref_clock_domain="sys", clock_target=10000000)
        self.comb += self.lms_clock_test.RESET_N.eq(self.crg.pll.locked)

        # VCTCXO tamer

        synchro_pads = platform.request("synchro")
        self.comb += [
            If(self.periphcfg.PERIPH_INPUT_SEL_0.storage[0:1] == 0b01,
                self.pps_internal.eq(synchro_pads.pps_in)
            ).Else(
                self.pps_internal.eq(self.gps_pads.pps)
            )
        ]


        #pps_out(PPSO_GPIO2) is overriden by user and set to High Z by default.
        #To pass through pps_internal: set 0x00C0(1) to '0'.
        self.pps_out_tri = TSTriple()
        self.specials += self.pps_out_tri.get_tristate(synchro_pads.pps_out)

        self.comb += [
            self.pps_out_tri.oe.eq((self.periphcfg.BOARD_GPIO_OVRD.storage[1]==0) | (self.periphcfg.BOARD_GPIO_DIR.storage[1]==1)),
            self.pps_out_tri.o.eq(Mux(self.periphcfg.BOARD_GPIO_OVRD.storage[1],
                                      self.periphcfg.BOARD_GPIO_VAL.storage[1],
                                      self.pps_internal,
                                      )),
        ]


        # Define a layout for vctcxo_tamer_pads
        vctcxo_tamer_layout        = [("tune_ref", 1)]  # 1-bit wide signal for tune_ref
        vctcxo_tamer_pads          = Record(vctcxo_tamer_layout)
        vctcxo_tamer_pads.tune_ref = self.pps_internal

        from gateware.LimeDFB.legacy_rpcm_tamer.src.vctcxo_tamer_top import vctcxo_tamer_top
        self.vctcxo_tamer = vctcxo_tamer_top(platform=platform,
            vctcxo_tamer_pads = vctcxo_tamer_pads,
            clk100_domain     = "sys",
            vctcxo_clk_domain = "xo_fpga"
        )
        self.comb += self.vctcxo_tamer.RESET_N.eq(self.crg.pll.locked)

        vctcxo_tamer_serial_layout = [("rx", 1),
                                      ("tx", 1)]  # 1-bit wide signal for tune_ref
        vctcxo_tamer_serial_pads = Record(vctcxo_tamer_serial_layout)
        self.comb += vctcxo_tamer_serial_pads.rx.eq(self.vctcxo_tamer.UART_TX)
        self.comb += self.vctcxo_tamer.UART_RX.eq(vctcxo_tamer_serial_pads.tx)

        pcie_uart1_phy = UARTPHY(vctcxo_tamer_serial_pads, clk_freq=self.sys_clk_freq, baudrate=9600)
        pcie_uart1     = UART(pcie_uart1_phy, tx_fifo_depth=16, rx_fifo_depth=16, rx_fifo_rx_we=True)
        self.add_module(name=f"PCIE_UART1_phy", module=pcie_uart1_phy)
        self.add_module(name="PCIE_UART1", module=pcie_uart1)


        ### Misc assignments
        # Stream delay signals
        self.comb += [
            self.limetop.pps.eq(self.limetop.rxtx_top.rx_path.pps_rising),
            self.limetop.pps_valid.eq(self.gnsstop.zda_parser.time_valid),
        ]


        tdd_pads = platform.request_all("tdd_gpio")
        self.comb += tdd_pads.eq(self.rfsw_control.TDD_OUT)

        # PPSDO ------------------------------------------------------------------------------------
        if with_ppsdo:
            # Imports.
            from gateware.LimePPSDO.src.ppsdo import PPSDO

            # PPSDO Instance.
            self.ppsdo = ppsdo = PPSDO(cd_sys="sys", cd_rf="xo_fpga", with_csr=True)
            self.ppsdo.add_sources(dac_bits=16)
            self.comb += ppsdo.pps.eq(self.pps_internal)

    # JTAG CPU Debug -------------------------------------------------------------------------------

    def add_jtag_cpu_debug(self):
        from litex.soc.cores.jtag import XilinxJTAG
        self.jtag = jtag = XilinxJTAG(XilinxJTAG.get_primitive(self.platform.device), chain=4)
        self.comb += [
            self.cpu.jtag_reset.eq(jtag.reset),
            self.cpu.jtag_capture.eq(jtag.capture),
            self.cpu.jtag_shift.eq(jtag.shift),
            self.cpu.jtag_update.eq(jtag.update),
            self.cpu.jtag_clk.eq(jtag.tck),
            self.cpu.jtag_tdi.eq(jtag.tdi),
            self.cpu.jtag_enable.eq(True),
            jtag.tdo.eq(self.cpu.jtag_tdo),
        ]

        self.cd_jtag = ClockDomain()
        self.comb += ClockSignal("jtag").eq(jtag.tck)
        self.platform.add_period_constraint(self.cd_jtag.clk, 1e9/20e6)
        self.platform.add_false_path_constraints(self.cd_jtag.clk, self.crg.cd_sys.clk)

    # LiteScope Analyzer Probes --------------------------------------------------------------------
    def add_debug(self):
        analyzer_signals = [
            self.rfsw_control.AUTO_IN,
            self.rfsw_control.TDD_OUT,
            self.rfsw_control.tdd_manual_val.storage,
            self.rfsw_control.tdd_auto_en.storage,
            self.rfsw_control.tdd_invert.storage,
            self.rfsw_control.rfsw_rx.storage,
            self.rfsw_control.rfsw_tx.storage,
            self.rfsw_control.rfsw_auto_en.storage,

        ]

        self.analyzer = LiteScopeAnalyzer(analyzer_signals,
            depth        = 256,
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

    parser = argparse.ArgumentParser(description="LiteX SoC on Fairwaves/LimeSDR XTRX.")

    parser.add_argument("--board",    default="limesdr",      help="Select XTRX board.", choices=["fairwaves_cs", "fairwaves_pro", "limesdr"])
    parser.add_argument("--cpu-type", default="vexriscv_smp", help="Select CPU.",
        choices=["vexriscv", "vexriscv_smp", "picorv32", "fazyrv", "firev"]
    )
    parser.add_argument("--with-bscan",            action="store_true",     help="Enable CPU debug over JTAG."),
    parser.add_argument("--build",                 action="store_true",     help="Build bitstream.")
    parser.add_argument("--load",                  action="store_true",     help="Load bitstream.")
    parser.add_argument("--flash",                 action="store_true",     help="Flash bitstream.")
    parser.add_argument("--cable",                 default="ft2232",        help="JTAG cable.")
    parser.add_argument("--driver",                action="store_true",     help="Generate PCIe driver from LitePCIe (override local version).")
    parser.add_argument("--flash-boot",            action="store_true",     help="Write Firmware in Flash instead of RAM.")
    parser.add_argument("--firmware-flash-offset", default=0x220000,        help="Firmware SPI Flash offset.")
    parser.add_argument("--gold",                  action="store_true",     help="Build/Flash golden image instead of user")

    # SoC parameters.
    parser.add_argument("--with-bios",      action="store_true", help="Enable LiteX BIOS.")
    parser.add_argument("--with-uartbone",  action="store_true", help="Enable UARTBone.")

    # PPSDO.
    parser.add_argument("--no-ppsdo", action="store_true", help="Disable PPSDO support.")

    # Examples.
    parser.add_argument("--with-fft",       action="store_true", help="Enable FFT module examples.")

    parser.add_argument("--with-host-tcd-rx", action="store_true",
        help="Use shared HostTCD RX acquisition and timestamp completions.")

    parser.add_argument("--with-dma-stall-test", action="store_true",
        help="Add a timed RX DMA backpressure test CSR (requires HostTCD RX).")

    parser.add_argument("--rx-only", action="store_true",
        help="Exclude TX packet processing and payload buffers.")

    # Introspection.
    parser.add_argument("--no-soc-json",    action="store_true", help="Disable automatic SoC hierarchy JSON generation.")

    parser.add_argument("--doc",    action="store_true", help="Generate SOC ducumentation")

    # Litescope Analyzer Probes.
    probeopts = parser.add_mutually_exclusive_group()
    probeopts.add_argument("--debug",       action="store_true", help="Enable Debug Probes.")

    args = parser.parse_args()

    # Build SoC.
    for run in range(2):
        prepare = (run == 0)
        build   = ((run == 1) & args.build)
        # SoC.
        soc = BaseSoC(
            board                 = args.board,
            cpu_type              = args.cpu_type,
            with_bios             = args.with_bios,
            with_uartbone         = args.with_uartbone,
            with_cpu              = True,
            cpu_firmware          = None if prepare else "firmware/firmware.bin",
            with_jtagbone         = not args.with_bscan,
            with_bscan            = args.with_bscan,
            with_ppsdo            = not args.no_ppsdo,
            with_fft              = args.with_fft,
            with_host_tcd_rx      = args.with_host_tcd_rx,
            with_dma_stall_test   = args.with_dma_stall_test,
            rx_only               = args.rx_only,
            flash_boot            = args.flash_boot,
            gold_img              = args.gold,
            firmware_flash_offset = args.firmware_flash_offset,
        )

        # LiteScope Analyzer Probes.
        if args.debug:
            assert args.with_uartbone or not args.with_bscan
            soc.add_debug()

        # Always generate SoC hierarchy JSON during prepare pass unless disabled.
        if prepare and not args.no_soc_json:
            soc.print_soc_hierarchy_json()

        builder = Builder(soc, csr_csv="csr.csv", bios_console="lite", libc_mode="full")
        builder.build(run=build)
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
                f.write("BSP_PROJECT_DIR=bsp/LimeSDR_XTRX\n")
            subprocess.run(["make", "clean", "all"], cwd="firmware", check=True)
            bistream_output_dir = "bitstream/LimeSDR_XTRX"
            if not os.path.exists(bistream_output_dir):
                os.makedirs(bistream_output_dir)

    # Load Bistream.
    if args.load:
        prog = soc.platform.create_programmer(cable=args.cable)
        prog.load_bitstream(os.path.join(builder.gateware_dir, soc.build_name + ".bit"))

    # Flash Bitstream.
    ## Note: enable_quad option is needed because, bitstream is generated with SPIx4 config mode
    if args.flash:
        if args.gold:
            prog = soc.platform.create_programmer(cable=args.cable)
            prog.flash(0, os.path.join(bistream_output_dir, "LimeSDR_XTRX" + "_golden" + ".bin"), enable_quad=True)
        else: #user img
            # TODO: move user img address to a global variable somewhere instead of hardcoding
            prog = soc.platform.create_programmer(cable=args.cable)
            prog.flash(0X00220000, os.path.join(bistream_output_dir, "LimeSDR_XTRX" + "_user" + ".bin"), enable_quad=True)

    # Flash Firmware.
    if args.flash_boot and args.flash:
        from litex.soc.software.crcfbigen import insert_crc
        insert_crc("firmware/firmware.bin", fbi_mode=True, o_filename="firmware/firmware.fbi", little_endian=True)
        prog = soc.platform.create_programmer(cable=args.cable)
        prog.flash(args.firmware_flash_offset, "firmware/firmware.fbi")


    # Generate Litex Documentation files and if --doc option is used build also
    build_name = soc.build_name.replace("_", "-")
    soc.generate_documentation(build_name, build_html=args.doc)

if __name__ == "__main__":
    main()
