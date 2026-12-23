LimeSDR Mini V1 Build Instructions
==================================

To build gateware for the **limesdr_mini_v1** target, first activate the virtual environment and then run the build command:

.. code:: bash

   source .venv/bin/activate
   python3 -m boards.targets.limesdr_mini_v1 --build

.. note::

   - Ensure that the required toolchain is installed and configured before building. See
     :ref:`Requirements <requirements>` for the board-specific requirements.

   - Run the build command from the **project root directory**.

Available Build Options
-----------------------

.. code:: bash

   python3 -m boards.targets.limesdr_mini_v1 --build [--golden] [--flash] [--with-uartbone] [--cable <cable>]

**Options:**

- ``--golden``: Build the golden bitstream. This image excludes the RX/TX path and LMS7002-related
  modules to reduce size.
- ``--flash``: Program both the golden and user bitstreams. Both bitstreams must be built first.
- ``--with-uartbone``: Enable UARTBone in the design.
- ``--cable <cable>``: Specify the programming cable, if required by the selected flash flow.

.. note::

   Without ``--build``, the ``--flash`` option programs only the existing
   image files. The SoC is not elaborated and the firmware is not rebuilt, so other build options
   have no effect. Adding ``--doc`` still elaborates the SoC.
   The combined golden and user image is converted again only if one of the bitstreams is newer.

USB streaming buffer options. The user image defaults hold about 233 us of TX samples before
an underrun. The golden image (``--golden``) keeps the original layout, shown in brackets:

- ``--ep03-fifo-size <bytes>``: PC->FPGA (TX) stream FIFO, default 5120 (golden 4096). Sizes
  above 4096 start the next FT601 read as soon as one 4096-byte burst fits, instead of waiting
  until the FIFO has fully drained into the TX path.
- ``--tx-buf-size <bytes>``: TX packet payload buffer, default 16384, four 4096-byte packets as in
  the original Quartus gateware (golden 8192).
- ``--ep83-fifo-size <bytes>``: FPGA->PC (RX) stream FIFO, default 12288 (golden 8192).
- ``--sram-size <bytes>``: CPU SRAM, default 0x1000 (golden 0x2000). 0x1000 is enough for the
  firmware and frees 4 M9K blocks for the buffers above.
- ``--uart-fifo-depth <n>``: firmware UART TX/RX FIFO depth, default 4 (golden 16). 4 keeps the
  FIFOs small in logic and frees their 2 M9K. The UART only carries firmware console output.
- ``--dense-ram-packing``: put the small TX sample FIFO in logic (saves 3 M9K, costs about
  1,000 LEs; does not fit together with the larger buffers).

The MAX10 device is full with the user defaults: 61 of 61 M9K, about 94 % LEs. Larger buffers
do not fit; the original layout (``--ep03-fifo-size 4096 --tx-buf-size 8192 --ep83-fifo-size 8192
--sram-size 0x2000 --uart-fifo-depth 16``) uses 55 of 61 M9K.
Register ``0x7FF0`` bit 0 reports an EP03 FIFO overflow since stream start (diagnostic).

.. note::

   As of release 3.0:

   - The golden image must be built at least once before building the user image.
   - The ``--flash`` option works only when ``--golden`` is not used.

User and Golden Bitstreams
--------------------------

The ``--load`` option is not supported, because the user bitstream executes firmware from internal
flash.

To update the LimeSDR Mini V1, use the following sequence:

1. Build the golden bitstream, if it has not already been generated, using the ``--golden`` option.
2. Build the user bitstream.
3. After the build completes, the generated output files include ``.rpd``, ``.pof``, and ``.svf``.

Programming Cables
------------------

For supported programming cables and hardware connection details, refer to the following hardware
documentation section:

- `Connecting LimeSDR Mini V2 board to FT2232H Mini Module <https://limesdr-mini.myriadrf.org/documentation/jtag-programming#connecting-limesdr-mini-v2-board-to-ft2232h-mini-module>`_

.. note::

   - The programming-cable guidance is the same for **LimeSDR Mini V1** and **LimeSDR Mini V2**.
   - For this project, only the FT2232H Mini Module connection information from the linked hardware
     documentation is relevant.

Flashing Instructions
---------------------

- **Full flash image (user + golden):**

  .. code:: bash

     python3 -m boards.targets.limesdr_mini_v1 --flash

  Or:

  .. code:: bash

     openFPGALoader -c <cable> LimeSDR-Mini_lms7_trx_HW_1.2.svf