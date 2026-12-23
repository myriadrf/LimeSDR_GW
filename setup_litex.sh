#!/bin/bash
set -e

# Default configuration
CONFIG_FILE="litex_config.py"
DEPS_DIR="deps"
VENV_DIR=".venv"
INSTALL=false
CHECK=false
FREEZE=false
BYPASS_CONFIG=false
TAG=""
EDITABLE=true

# Help message
function show_help {
    echo "Usage: $0 [options]"
    echo ""
    echo "Options:"
    echo "  --install        Install LiteX environment (requires $CONFIG_FILE)"
    echo "  --check          Check currently installed LiteX versions against $CONFIG_FILE"
    echo "  --freeze         Save currently installed LiteX versions to $CONFIG_FILE"
    echo "  --new            Update all repos in $CONFIG_FILE to their latest branches"
    echo "  --tag TAG        Checkout TAG for all taggable repos in $CONFIG_FILE"
    echo "  --non-editable   Install LiteX repos in non-editable mode"
    echo "  --help           Show this help message"
    echo ""
}

function run_setup_step {
    local status
    printf 'Running:' >> "$INSTALL_LOG"
    printf ' %q' "$@" >> "$INSTALL_LOG"
    printf '\n' >> "$INSTALL_LOG"
    if "$@" >> "$INSTALL_LOG" 2>&1; then
        return 0
    else
        status=$?
        printf 'Setup command failed (exit %s):' "$status" >&2
        printf ' %q' "$@" >&2
        printf '\nSee %s\n' "$INSTALL_LOG" >&2
        return "$status"
    fi
}

# Parse arguments
if [[ $# -eq 0 ]]; then
    show_help
    exit 1
fi

while [[ $# -gt 0 ]]; do
    case $1 in
        --install)
            INSTALL=true
            shift
            ;;
        --check)
            CHECK=true
            shift
            ;;
        --freeze)
            FREEZE=true
            shift
            ;;
        --new)
            BYPASS_CONFIG=true
            INSTALL=true
            shift
            ;;
        --tag)
            TAG="$2"
            INSTALL=true
            shift 2
            ;;
        --non-editable)
            EDITABLE=false
            shift
            ;;
        --help)
            show_help
            exit 0
            ;;
        *)
            echo "Unknown option: $1"
            show_help
            exit 1
            ;;
    esac
done

# Check requirements
if ! command -v python3 &> /dev/null; then
    echo "Error: python3 is not installed."
    exit 1
fi
if ! command -v git &> /dev/null; then
    echo "Error: git is not installed."
    exit 1
fi

# Check if we are in the root of the repo (should have boards/ or gateware/)
if [ ! -d "boards" ] || [ ! -d "gateware" ]; then
    echo "Error: This script must be run from the root of the LimeSDR_GW repository."
    exit 1
fi

# 1. Create and activate a local virtual environment
if [ "$INSTALL" = true ]; then
    INSTALL_LOG=$(mktemp "${TMPDIR:-/tmp}/limesdr-setup.XXXXXX.log")
    echo "Installation log: $INSTALL_LOG"
fi
if [ ! -d "$VENV_DIR" ]; then
    echo "Creating virtual environment in $VENV_DIR..."
    if [ "$INSTALL" = true ]; then
        run_setup_step python3 -m venv "$VENV_DIR"
    else
        python3 -m venv "$VENV_DIR"
    fi
fi
source "$VENV_DIR"/bin/activate

MANAGER="tools/litex_manager.py"
MANAGER_ARGS=(--config "$CONFIG_FILE" --deps-dir "$DEPS_DIR")
if [ -n "$TAG" ]; then
    MANAGER_ARGS+=(--tag "$TAG")
fi
if [ "$EDITABLE" = false ]; then
    MANAGER_ARGS+=(--non-editable)
fi

# 2. Handle Freeze
if [ "$FREEZE" = true ]; then
    python3 "$MANAGER" "${MANAGER_ARGS[@]}" freeze
fi

# 3. Handle Install
if [ "$INSTALL" = true ]; then
    if ! python3 -m pip --version >> "$INSTALL_LOG" 2>&1; then
        echo "Bootstrapping pip in $VENV_DIR..."
        run_setup_step python3 -m ensurepip
    fi
    # LiteX uses Meson and Ninja to build Picolibc for firmware.
    echo "Installing Meson and Ninja in $VENV_DIR..."
    run_setup_step python3 -m pip install meson ninja
    INSTALL_ARGS=(--log-file "$INSTALL_LOG")
    if [ "$BYPASS_CONFIG" = true ]; then
        INSTALL_ARGS+=(--new)
    fi
    python3 "$MANAGER" "${MANAGER_ARGS[@]}" "${INSTALL_ARGS[@]}" install
fi

# 4. Handle Check
if [ "$CHECK" = true ]; then
    python3 "$MANAGER" "${MANAGER_ARGS[@]}" check
fi

if [ "$INSTALL" = true ]; then
    python_version=$(python3 --version)
    meson_version=$("$VENV_DIR/bin/meson" --version)
    ninja_version=$("$VENV_DIR/bin/ninja" --version)
fi
echo "-------------------------------------------------------"
if [ "$INSTALL" = true ]; then
    echo "LiteX installation/update complete."
    printf '%s | Meson %s | Ninja %s\n' "$python_version" "$meson_version" "$ninja_version"
fi
if [ "$FREEZE" = true ]; then
    echo "LiteX configuration saved to $CONFIG_FILE."
fi
echo "Run 'source $VENV_DIR/bin/activate' to use the environment."
echo "-------------------------------------------------------"
