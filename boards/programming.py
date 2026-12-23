#
# This file is part of LimeSDR_GW.
#
# Copyright (c) 2024-2026 Lime Microsystems.
#
# SPDX-License-Identifier: Apache-2.0

"""Helpers for the target scripts to program existing images without elaborating the SoC."""

import os
import sys

PROGRAM_OPTIONS = ("load", "flash", "flash_user", "flash_golden")

def is_program_only(args):
    """True if the board only has to be programmed, with nothing to build or generate first."""
    program = any(getattr(args, name, False) for name in PROGRAM_OPTIONS)
    return program and not (args.build or args.doc)

def get_gateware_dir(platform):
    """Default gateware directory of the LiteX Builder."""
    return os.path.abspath(os.path.join("build", platform.name, "gateware"))

def require_image(filename):
    """Return filename, or stop with an error if the image has not been built."""
    if not os.path.isfile(filename):
        sys.exit(f"Error: {filename} not found, build it first with --build.")
    return filename

def require_firmware(platform, filename="firmware/firmware.bin", env_mak="firmware/env.mak"):
    """Return filename, or stop with an error if the firmware was not built for this platform.

    The firmware is built in-tree and shared by all targets: it belongs to the last one that ran.
    """
    target = None
    if os.path.isfile(env_mak):
        with open(env_mak) as f:
            for line in f:
                name, _, value = line.strip().partition("=")
                if name == "TARGET":
                    target = value
    if target != platform.name.upper() or not os.path.isfile(filename):
        sys.exit(f"Error: {filename} is not available for {platform.name} (last built for: {target}), "
            "run the target without --load/--flash first.")
    return filename
