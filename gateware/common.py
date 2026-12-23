#
# This file is part of LimeSDR_GW.
#
# Copyright (c) 2024-2025 Lime Microsystems.
#
# SPDX-License-Identifier: Apache-2.0

import os

from migen import *

from litex.gen import *

# Board ID's
from enum import IntEnum
class BoardIDs(IntEnum):
    LIME_SDR_USB = 0x000E
    LIME_SDR_XTRX = 27
    LIME_SDR_MINI = 0x0011
    SSDR = 32
    HIPER = 31