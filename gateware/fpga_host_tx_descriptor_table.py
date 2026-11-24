# SPDX-License-Identifier: Apache-2.0
from litex.soc.integration.doc import AutoDoc, ModuleDoc

from gateware.fpga_host_descriptor_table import FPGAHostDescriptorTable


MEMORY_LAYOUT_DOC = """
.. image:: ../images/host_tcd_tx_memory_layout.drawio.svg
   :alt: Parent TX descriptor relation to host memory layout
   :width: 100%

A parent TX descriptor references one contiguous host buffer per channel
(``addr[0]`` .. ``addr[N-1]``), each ``bytes_per_channel`` long. Every buffer is
divided into ``split_size`` segments of 4096 IQ pairs. Segment *k* of all channels
is fetched in channel order, fills one TX buffer slot and plays at RX tick
``timestamp + k*4096``. Each channel segment is read as DMA children split at
4 KiB host page boundaries.
"""


class FPGAHostTXDescriptorTable(FPGAHostDescriptorTable, AutoDoc):
    """TX table with loading, diagnostic-fetch or fully buffered timed mode.

    Uses the RX validation/copy/queue algorithm and identical CSR offsets.
    Capability bit 31 prohibits execution; bit 30 identifies diagnostic fetch.
    Bit 29 identifies timed mode, whose appended CSRs describe each parent.
    """
    def __init__(self, dma_base, load_only=True, timed=False, streaming=False, **kwargs):
        super().__init__(dma_base, load_only=load_only,
            tx_streaming=streaming,
            capability_flags=((1 << 29) | (int(streaming) << 28)) if timed else (0 if load_only else 1 << 30), **kwargs)
        if timed and streaming:
            # Rendered by LiteX generate_docs() above the TX_HOST_TCD register listing.
            self.memory_layout_doc = ModuleDoc(
                title="Parent TX descriptor and host memory layout", body=MEMORY_LAYOUT_DOC)
