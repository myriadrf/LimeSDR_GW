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

USB streaming buffer options (user image). The defaults keep the original buffer layout:

- ``--ep03-fifo-size <bytes>``: PC->FPGA (TX) stream FIFO, default 4096. With 8192 the FPGA starts
  the next FT601 read as soon as one 4096-byte burst fits, instead of waiting until the FIFO has
  fully drained into the TX path.
- ``--tx-buf-size <bytes>``: TX packet payload buffer, default 8192 (two 4096-byte packets).
  16384 holds four packets, as in the original Quartus gateware.
- ``--ep83-fifo-size <bytes>``: FPGA->PC (RX) stream FIFO, default 8192.
- ``--sram-size <bytes>``: CPU SRAM, default 0x2000. 0x1000 is enough for the firmware and frees
  4 M9K blocks for the buffers above.
- ``--uart-fifo-depth <n>``: firmware UART TX/RX FIFO depth, default 16. The two 16-deep FIFOs use
  2 M9K at the default buffer sizes; close to the M9K limit Quartus moves them to logic anyway.
  4 keeps them small in logic (about 140 LEs less than 16 in logic). The UART only carries firmware
  console output.
- ``--dense-ram-packing``: put the small TX sample FIFO in logic (saves 3 M9K, costs about
  1,000 LEs; does not fit together with the larger buffers).

The MAX10 device is nearly full (about 93 % LEs, 55 of 61 M9K with the defaults). A combination
that fits is ``--ep03-fifo-size 8192 --sram-size 0x1000 --tx-buf-size 16384`` (60 of 61 M9K).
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