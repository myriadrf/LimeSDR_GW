LimeSDR Mini V2 Build Instructions
==================================

To build gateware for the **limesdr_mini_v2** target, first activate the virtual environment and then run the build command:

.. code:: bash

   source .venv/bin/activate
   python3 -m boards.targets.limesdr_mini_v2 --build

.. note::

   - Ensure that the required toolchain is installed and configured before building. See
     :ref:`Requirements <requirements>` for the board-specific requirements.

   - Run the build command from the **project root directory**.

Available Build Options
-----------------------

**Command:**

.. code:: bash

   python3 -m boards.targets.limesdr_mini_v2 --build [--load] [--flash] [--flash-user] [--flash-golden] [--toolchain=TOOLCHAIN] [--cable <cable>]

**Options:**

- ``--load``: Load the bitstream into SRAM.
- ``--flash``: Program the combined user and golden image into SPI flash.
- ``--flash-user``: Program the user bitstream at address ``0x00000000``.
- ``--flash-golden``: Program the golden bitstream at address ``0x00140000``.
- ``--toolchain=TOOLCHAIN``: Select ``trellis`` or ``diamond``. The default is ``trellis``.
- ``--cable <cable>``: Specify the JTAG cable. The default is ``ft2232``.
  Use ``openFPGALoader --list-cables`` to list supported cable names.

.. note::

   Without ``--build``, the ``--load`` and ``--flash*`` options program only the existing
   image files. The SoC is not elaborated and the firmware is not rebuilt, so other build options
   have no effect. Adding ``--doc`` still elaborates the SoC.

USB streaming buffer options. The defaults hold about 530 us of TX samples before an underrun
(the original layout was 4096 / 8192 / 8192):

- ``--ep03-fifo-size <bytes>``: PC->FPGA (TX) stream FIFO, default 16384. Sizes above 4096
  start the next FT601 read as soon as one 4096-byte burst fits, instead of waiting until the
  FIFO has fully drained into the TX path.
- ``--tx-buf-size <bytes>``: TX packet payload buffer, default 32768 (eight 4096-byte packets),
  about 350 us at 23.04 MSps (16-bit samples). It also sets what the TX pre-buffer register
  ``0x0201`` can hold before streaming starts.
- ``--ep83-fifo-size <bytes>``: FPGA->PC (RX) stream FIFO, default 32768, about 350 us of RX
  samples at 23.04 MSps (16-bit samples).

User and Golden Bitstreams
--------------------------

- The **user bitstream** is built using the commands above.
- The **golden bitstream** is located in ``bitstream/LimeSDR_Mini_V2/``.

After generating the user bitstream, the following files are available:

- **limesdr_mini_v2.bin**: Combined image containing both the golden and user bitstreams.
- **tools/limesdr_mini_v2.mcs**: The same image in Intel Hex (iHex) format.

.. note::

   Due to limitations in **prjtrellis**, Lattice Diamond must be installed and available in
   ``$PATH`` to generate ``tools/limesdr_mini_v2.mcs``.

Programming Cables
------------------

For supported programming cables and required hardware connections, refer to the following hardware
documentation section:

- `Connecting LimeSDR Mini V2 board to FT2232H Mini Module <https://limesdr-mini.myriadrf.org/documentation/jtag-programming#connecting-limesdr-mini-v2-board-to-ft2232h-mini-module>`_

.. note::

   Only the section covering the FT2232H Mini Module and the required hardware connections is
   relevant for board programming with this project.

Flashing Instructions
---------------------

To write bitstreams to SPI flash:

- **Full flash image (user + golden):**

  .. code:: bash

     python3 -m boards.targets.limesdr_mini_v2 --flash

- **User bitstream only:**

  .. code:: bash

     python3 -m boards.targets.limesdr_mini_v2 --flash-user

- **Golden bitstream only:**

  .. code:: bash

     python3 -m boards.targets.limesdr_mini_v2 --flash-golden