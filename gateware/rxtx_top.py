#
# This file is part of LimeSDR_GW.
#
# Copyright (c) 2024-2025 Lime Microsystems.
#
# SPDX-License-Identifier: Apache-2.0

import os
import subprocess

from migen import *

from litex.gen import *

from litex.soc.interconnect.axi.axi_stream import AXIStreamInterface
from litex.soc.interconnect.csr            import CSRStatus, CSRStorage, CSRField

from gateware.common                                    import *
from gateware.LimeDFB.rx_path_top.src.rx_path_top       import RXPathTop
from gateware.LimeDFB.tx_path_top.src.tx_path_top       import TXPathTop

# RXTX Top -----------------------------------------------------------------------------------------

class RXTXTop(LiteXModule):
    def __init__(self, platform, fpgacfg_manager=None,
        rx_stream_en=None,
        tx_stream_en=None,
        # TX parameters
        with_tx            = True,
        TX_N_BUFF          = 4,
        TX_IN_MAX_PCT_SIZE     = 4096,
        TX_IN_PCT_DATA_W   = 128,
        tx_s_clk_domain    = "lms_tx",
        tx_m_clk_domain    = "lms_tx",
        tx_buffer_size     = 512, #TX buffer acts as CDC, so a minimum of 512 (4 cycles of 128bit) is required to instantiate the async FIFO
        tx_4ch_mode        = False,


        # RX parameters
        rx_sink_width      = 128,
        RX_OUT_PCT_DATA_W  = 64,
        rx_s_clk_domain    = "lms_rx",
        rx_int_clk_domain  = "lms_rx",
        rx_m_clk_domain    = "lms_rx",
        rx_fixed_packet_size = False,

        # Misc parameters
        soc_has_timesource = False,
        rx_path_factory   = None,
        ):

        assert fpgacfg_manager is not None

        rx_stream_en = fpgacfg_manager.rx_en if rx_stream_en is None else rx_stream_en
        tx_stream_en = fpgacfg_manager.rx_en if tx_stream_en is None else tx_stream_en

        self.platform              = platform

        self.rx_pct_fifo_aclrn_req = Signal()

        # # #

        # TX Path.
        # --------
        if with_tx:
            self.tx_path = tx_path = TXPathTop(platform, fpgacfg_manager, tx_stream_en,
                PCT_MAX_SIZE    = TX_IN_MAX_PCT_SIZE,
                BUFF_COUNT      = TX_N_BUFF,
                sink_width      = TX_IN_PCT_DATA_W,
                s_clk_domain    = tx_s_clk_domain,
                m_clk_domain    = tx_m_clk_domain,
                rx_clk_domain   = rx_s_clk_domain, # FIXME: unsure
                input_buff_size = tx_buffer_size,
                output4channels = tx_4ch_mode,
            )

        # RX Path.
        # --------
        rx_path_class = RXPathTop if rx_path_factory is None else rx_path_factory
        self.rx_path = rx_path = rx_path_class(platform, fpgacfg_manager, rx_stream_en,
            m_clk_domain       = rx_m_clk_domain,
            int_clk_domain     = rx_int_clk_domain,
            s_clk_domain       = rx_s_clk_domain,
            soc_has_timesource = soc_has_timesource,
            sink_width         = rx_sink_width,
            source_width       = RX_OUT_PCT_DATA_W,
            fixed_packet_size  = rx_fixed_packet_size,
        )

        # Logic.
        # ------
        self.comb += self.rx_pct_fifo_aclrn_req.eq(rx_path.rx_pct_fifo_aclrn_req)
        if with_tx:
            self.comb += [
                tx_path.pct_loss_flg_clr.eq(rx_path.pct_hdr_cap),
                tx_path.rx_sample_nr.eq(rx_path.smpl_nr_cnt_out),
                rx_path.tx_pct_loss_flg.eq(tx_path.pct_loss_flg),
            ]
        else:
            self.comb += rx_path.tx_pct_loss_flg.eq(0)
