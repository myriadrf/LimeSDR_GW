# AGENTS.md — LimeSDR_GW

LimeSDR_GW provides reusable LiteX-based FPGA gateware and embedded firmware for LimeSDR boards.

Branches: `develop` (active development), `master` (integration), tagged releases (stable).

## Permissions

### Allowed without additional approval

- Read repository files, dependencies, documentation, logs and build reports.
- Modify source files, tests and documentation within the requested task scope, subject to the restrictions below.
- Run existing local simulations, lint checks and FPGA builds using the configured environment. Builds rewrite tracked files; see [Build workflow](#build-workflow).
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

- `boards/platforms/`: FPGA device, I/O pin lists, timing constraints and programmer definitions.
- `boards/targets/`: per-board LiteX SoC targets and their build, load and flash options.
- `gateware/`: FPGA modules and HDL integration; `gateware/board_specific/` holds per-board HDL and constraints.
- Submodules:
  - `gateware/LimeDFB/`: LimeDFB HDL library; documentation in `gateware/LimeDFB/docs/`.
  - `gateware/LimePPSDO/`: GPS-disciplined oscillator logic.
  - `gateware/AFE79xx/`: private, HiperSDR only; `update = none` in `.gitmodules`, so it is normally not checked out.
- `firmware/`: embedded CPU firmware; board-specific BSPs and LMS64C register remapping in `firmware/bsp/<Board>/`.
- `functions/`: Cloudflare Pages authentication middleware for the hosted documentation. Do not remove or modify.
- `tools/`: development utilities (see `tools/README.md`).
- `docs/`: LimeSDR_GW documentation.
- `bitstream/`: committed release bitstreams and `bitstream/program_board.py`.
- `litex_config.py`, `setup_litex.sh`: pinned LiteX dependency revisions and environment setup (`./setup_litex.sh --check` compares installed and pinned revisions).
- `.github/workflows/`: release archive packaging only. There is no CI build or test.

## Build workflow

- **Setup, prerequisites and general build flow:** [docs/docs/quick_start.rst](docs/docs/quick_start.rst)
- **FPGA and firmware toolchains:** [docs/docs/gateware_toolchains.rst](docs/docs/gateware_toolchains.rst), [docs/docs/firmware_toolchains.rst](docs/docs/firmware_toolchains.rst)
- **Standalone firmware builds and debugging:** [docs/docs/modify_project.rst](docs/docs/modify_project.rst)
- **Flash update and recovery flow:** [docs/docs/update_and_recovery.rst](docs/docs/update_and_recovery.rst)

Agent-specific build notes (not covered in user docs):

- Running `python3 -m boards.targets.<target>` without `--build` runs the prepare pass only (SoC elaboration, CSR/header generation and firmware compilation without vendor synthesis); use it as a fast check, and check `--help` for current target options.
- `--load` and `--flash*` program hardware and require approval. Without `--build` or `--doc` they skip the prepare pass and use the existing images.
- `firmware/env.mak` and in-tree firmware build outputs belong to whichever target ran last; re-run the prepare pass before standalone firmware builds or when switching boards.
- Every target run regenerates tracked files under `docs/docs/<board>/litex_doc/`, and `--build` overwrites tracked release files in `bitstream/<Board>/`. Check `git status` afterward and do not keep unintended changes; updating release artifacts requires approval.
- Root-level generated or scratch files (`csr.csv`, `soc_structure.json`, `analyzer.csv`, `*.vcd`, `build/`, `build_logs/`) are not sources. Do not commit them.

### Targets

See [docs/docs/gateware_overview.rst](docs/docs/gateware_overview.rst) for the board and architecture index, [docs/docs/quick_start.rst](docs/docs/quick_start.rst) for toolchain versions, and the per-board docs below (target modules live in `boards/targets/`):

- `limesdr_xtrx`: [build guide](docs/docs/limesdr-xtrx/build_gw.rst) | [board overview](docs/docs/limesdr_xtrx.rst)
- `ssdr`: [build guide](docs/docs/ssdr_rev2/build_gw.rst) | [board overview](docs/docs/ssdr_rev2.rst)
- `hipersdr_44xx`: [build guide](docs/docs/hipersdr-44xx/build_gw.rst) | [board overview](docs/docs/HiperSDR_44xx.rst)
- `limesdr_mini_v1`: [build guide](docs/docs/limesdr-mini-v1/build_gw.rst) | [board overview](docs/docs/limesdr_mini_v1.rst)
- `limesdr_usb`: [build guide](docs/docs/limesdr-usb/build_gw.rst) | [board overview](docs/docs/limesdr_usb.rst)
- `limesdr_mini_v2`: [build guide](docs/docs/limesdr-mini-v2/build_gw.rst) | [board overview](docs/docs/limesdr_mini_v2.rst)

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
- Preserve host-visible CSR addresses, register semantics, packet formats, timestamp behavior and LimeSuite/LimeSuiteNG compatibility unless the task explicitly requires an interface change. This includes the LMS64C register remapping in `firmware/bsp/<Board>/regremap.c` and `firmware/LMS64C_protocol.h`.
- Preserve existing supported boards, sample widths and SISO/MIMO configurations unless the task explicitly requires changing them.
- Modify source files rather than generated HDL, CSR exports or build outputs. Generated documentation includes `docs/docs/<board>/litex_doc/` and `*_regremap_from_csv.rst`; regenerate register maps with `cd docs && make regmap-all` (or a per-board `regmap-*` target).
- Changes to LimeDFB or LimePPSDO, including their documentation, belong in their upstream repositories and require approval. Integrate them here by updating the submodule pointer.

## Coding style

- **VHDL:**
  - All new and modified VHDL code must follow the LimeDFB HDL coding guidelines in `gateware/LimeDFB/docs/docs/coding_guidelines/coding_guidelines.md`, with module and testbench templates in the same directory. Use the official online guidelines linked above if the local documentation is unavailable.
  - Run VHDL style checks with the LimeDFB VSG configuration: `vsg -c gateware/LimeDFB/vhdl_vsg/vhdl_vsg_cfg.yml -f <file.vhd>`.
  - Do not reformat unrelated legacy HDL or rename existing public interfaces solely for style compliance.
- **LiteX / Python:** Follow `docs/docs/best_practices.rst` (`foo_top.vhd` wrapped by `foo_top.py` / `FooTop`, `UPPER_SNAKE` port signals, `_` prefix for internal signals, `sink`/`source` AXIStream naming, `lower_snake` CSRs with `description=` / `CSRField` metadata) and LiteX style.
- **Firmware C:** Follow `.clang-format` in the repository root (4-space indent, 120-column limit, strict bracing, right-aligned pointers).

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

Summarize the changes, affected boards, host-interface compatibility, checks performed, verification results and remaining limitations. Explicitly state if no verification was performed.
