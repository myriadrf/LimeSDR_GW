# AGENTS.md — LimeSDR_GW

LimeSDR_GW provides reusable LiteX-based FPGA gateware and embedded firmware for LimeSDR boards.

## Permissions

### Allowed without additional approval

- Read repository files, dependencies, documentation, logs and build reports.
- Modify source files, tests and documentation within the requested task scope, subject to the restrictions below.
- Run existing local simulations, lint checks and FPGA builds using the configured environment.
- Read hardware status, counters and CSRs using non-destructive operations.

### Requires explicit approval

- Install or upgrade tools or dependencies, initialize or update submodules, or change dependency revisions or toolchain versions.
- Modify external repositories, release artifacts or system configuration.
- Create Git commits, push changes or publish releases.
- Discard user changes or perform destructive file or Git operations.
- Use remote build servers or shared hardware resources unless already authorized for the task.
- Write CSRs, transmit RF, program an FPGA, write flash or perform other state-changing hardware tests. Confirm the target device and image before programming.
- Transfer secrets, private customer data or proprietary artifacts to external services.

These instructions do not override tool-level access controls. Ask for approval before performing a restricted action.

## Repository map

- `boards/`: board-specific integration and configuration.
- `gateware/`: FPGA modules and HDL integration.
- `gateware/LimeDFB/`: LimeDFB HDL library.
- `gateware/LimeDFB/docs/`: LimeDFB documentation.
- `firmware/`: embedded CPU firmware.
- `functions/`: project helper functions.
- `tools/`: development utilities.
- `docs/`: LimeSDR_GW documentation.
- `bitstream/`: bitstream-related files and release artifacts.
- `litex_config.py`, `setup_litex.sh`: LiteX environment configuration and setup.
- `.github/workflows/`: CI configuration.

## Reference documentation

- Read `README.rst` and the relevant local documentation under `docs/` before making board-specific changes or running FPGA builds. Confirm target names, toolchains and build options against the current build scripts. Do not invent command-line arguments.
- Read the relevant module documentation under `gateware/LimeDFB/docs/` before using or modifying LimeDFB modules.
- Use the local checkout and pinned dependencies as the source of truth for implementation details. Report discrepancies between documentation and source code.
- Use official online documentation if the corresponding local documentation is unavailable. Follow the Permissions section before initializing or updating dependencies.

### Hardware references

- Board hardware repositories are maintained under the [MyriadRF GitHub organization](https://github.com/myriadrf). Use the corresponding board repository and hardware revision when consulting schematics, pin assignments, clocking, I/O standards or peripheral connectivity. Prefer local checkouts when available.
- Use [LMS7002M-docs](https://github.com/myriadrf/LMS7002M-docs) for LMS7002M register definitions, digital interfaces, clocking, operating modes and configuration sequences. Select documentation matching the device revision.
- If the required hardware repository or revision is unavailable, report the limitation rather than assuming hardware connectivity.

External references:

- LimeSDR_GW: https://myriadrf.org/projects/limesdr-gw/
- LimeDFB HDL coding guidelines: https://myriadrf.org/projects/limedfb/docs/coding_guidelines/coding_guidelines.html
- LiteX agent guide: https://github.com/enjoy-digital/litex/wiki/LiteX-for-AI-Agents
- LiteX coding style: https://github.com/enjoy-digital/litex/blob/master/doc/coding_style.md
- LiteX hardware debugging: https://github.com/enjoy-digital/litex/wiki/Debug-A-SoC-On-Hardware

## Development rules

- Preserve existing user changes. Do not modify unrelated files or reformat unrelated code.
- Preserve host-visible CSR addresses, register semantics, packet formats, timestamp behavior and LimeSuite/LimeSuiteNG compatibility unless the task explicitly requires an interface change.
- Preserve existing supported boards, sample widths and SISO/MIMO configurations unless the task explicitly requires changing them.
- Modify source files rather than generated HDL, CSR exports or build outputs.

## VHDL coding style

- All new and modified VHDL code must follow the LimeDFB HDL coding guidelines in `gateware/LimeDFB/docs/`. Use the official online guidelines linked above if the local documentation is unavailable.
- Use the existing LimeDFB VSG configuration when running VHDL style checks.
- Do not reformat unrelated legacy HDL or rename existing public interfaces solely for style compliance.

## Documentation

- Follow the [MyriadRF Community Handbook](https://myriadrf.org/projects/handbook), including its documentation structure, formatting and tooling guidelines. Use a local handbook checkout if available.
- Maintain documentation in the existing Sphinx/reStructuredText sources:
  - `docs/`: LimeSDR_GW architecture, board integration, build options and operating instructions.
  - `gateware/LimeDFB/docs/`: LimeDFB modules, interfaces, generics, behavior and usage examples. Place LimeDFB-specific documentation here, not in `docs/`.
- Cross-reference the two documentation trees instead of duplicating module documentation. Follow the Permissions section if changes require modifying a dependency repository.
- Create and maintain diagrams in editable `.drawio.svg` format with embedded draw.io source. Do not replace editable diagrams with flattened SVGs or raster images.
- Use existing diagrams in the relevant documentation tree as style references. Match their fonts, font sizes, colors, shapes, line weights, connector styles and spacing. Reuse an existing diagram as a template when possible.
- Update affected documentation when supported boards, build options, interfaces, register semantics or documented behavior change.

## Change summary

Summarize the changes, checks performed, verification results and remaining limitations. Explicitly state if no verification was performed.
