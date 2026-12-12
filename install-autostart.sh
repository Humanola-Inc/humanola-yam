#!/usr/bin/env bash
#
# Installs humanola-yam on a robot in stages. Run with --help for the stages and options.
set -Eeuo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG="$REPO_DIR/install.log"
DEFAULT_ENV_NAME="humanola-yam"
ENV_NAME="$DEFAULT_ENV_NAME"
SERVICE_NAME="$ENV_NAME"
CAN_IFACES=(yam-can-left yam-can-right)
CAN_BITRATE="1000000"
CAN_USB_VENDOR="1d50"
CAN_USB_PRODUCT="606f"
CAN_RULES="/etc/udev/rules.d/90-humanola-can.rules"
CAM_USB_VENDOR="8086"
CAM_USB_PRODUCT="0b5b"
CAM_LINKS=(arm-cam-left arm-cam-right)
CAM_RULES="/etc/udev/rules.d/91-humanola-cam.rules"
DETECT_TIMEOUT_S=15
APT_PACKAGES=(git curl python3 iproute2 udev usbutils can-utils v4l-utils make gcc)
HUMANOLA_INDEX="https://releases.humanola.com/py/"
AUTOSUSPEND_OPT="usbcore.autosuspend=-1"
AUTOSUSPEND_RULES="/etc/udev/rules.d/50-usb-no-autosuspend.rules"
AUTOSUSPEND_CONF="/etc/modprobe.d/usb-autosuspend.conf"
MINIFORGE_URL="https://github.com/conda-forge/miniforge/releases/latest/download"
KERNEL_SRC_URL="https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git/plain"
ALL_STAGES=(system env can tweaks service)
STAGE_ORDER=(clean system env can tweaks detect service uninstall)
CURRENT_STAGE=""
STAGE_PROBLEMS=()
REPORT=()
RUN=()
START_SERVICE=0

# Colors and the live progress line only on a terminal; install.log gets plain text.
INTERACTIVE=0
if [[ -t 1 ]]; then
    INTERACTIVE=1
    RED=$'\e[31m' GREEN=$'\e[32m' YELLOW=$'\e[33m' BLUE=$'\e[34m' CYAN=$'\e[36m'
    BOLD=$'\e[1m' DIM=$'\e[2m' RESET=$'\e[0m'
else
    RED="" GREEN="" YELLOW="" BLUE="" CYAN="" BOLD="" DIM="" RESET=""
fi

usage() {
    cat <<EOF
Usage: ./install-autostart.sh [STAGE...] [OPTIONS]

Installs humanola-yam on a robot (default platform: Jetson Orin Nano, Ubuntu 22.04+).
Every step checks first and skips what is already installed. Stages run in the order
below, whatever order you give them in. Output is also saved to install.log.

Stages (none given = all):
  clean       Only when named: list the conda envs and remove the one you type
              (default '$ENV_NAME'; asks first). Runs before the other stages, so
              'clean env' rebuilds the env from scratch.
  system      Check Ubuntu 22.04+ and the system packages (${APT_PACKAGES[*]}),
              uv and conda/mamba; offer to install missing ones.
  env         Conda env '$ENV_NAME' (Python 3.11), requirements.txt (i2rt by its pinned
              git commit, quadprog) and the humanola SDK (updated to the latest release).
  can         gs_usb CAN kernel module for the USB-CAN adapters: build and install it
              when missing (the Jetson kernel ships without it); check i2rt and CAN.
  tweaks      Turn off USB autosuspend: udev rule, modprobe option and the kernel
              option $AUTOSUSPEND_OPT (needs a reboot when changed).
  detect      Interactive, only when named: find the left and right arm USB-CAN
              adapters one by one and name them ${CAN_IFACES[*]}; then the left
              and right arm cameras (RealSense D405), linked as /dev/arm-cam-left and
              /dev/arm-cam-right to their color stream. Each part asks first. Then runs
              'service' as well.
  service     systemd service '<env name>.service' that runs src/main.py with that env
              at boot; asks whether to enable and start it when the unit changes or it
              is not running.
  uninstall   Only when named, alone: stop and remove the service and the conda env
              (asks first). For the default env '$DEFAULT_ENV_NAME' also the udev rules
              (USB autosuspend, CAN names, camera links), the modprobe option and the
              kernel option. Keeps the system packages, uv, conda and the gs_usb module.
  all         system env can tweaks service

Options:
  --env-name NAME   Conda env name, also the systemd service name NAME.service
                    (default: $ENV_NAME)
  -h, --help        Show this help

Examples:
  ./install-autostart.sh                      Run all stages (first install or update)
  ./install-autostart.sh detect               Name the arm adapters, then (re)install the service
  ./install-autostart.sh env --env-name test  Set up the Python env 'test' only
  ./install-autostart.sh clean env            Remove the env and build it again
  ./install-autostart.sh env service --env-name humanola-yam-dev
                                              Env and service humanola-yam-dev(.service)
  ./install-autostart.sh uninstall            Remove everything the installer set up
EOF
}

ok() { printf '%s✔%s %s\n' "$GREEN" "$RESET" "$*"; }
step() { printf '%s➜%s %s\n' "$BLUE" "$RESET" "$*"; }
note() { printf '%sℹ%s %s\n' "$CYAN" "$RESET" "$*"; }
item() { printf '  %s•%s %s\n' "$DIM" "$RESET" "$*"; }
warn() {
    printf '%s⚠ %s%s\n' "$YELLOW" "$*" "$RESET"
    if [[ -n $CURRENT_STAGE ]]; then STAGE_PROBLEMS+=("$*"); fi
}
die() {
    printf '%s✘ %s%s\n' "$RED$BOLD" "$*" "$RESET"
    if [[ -n $CURRENT_STAGE ]]; then STAGE_PROBLEMS+=("$*"); fi
    exit 1
}

# Asks yes/no; an empty answer means $2 (default y).
confirm() {
    local answer default=${2:-y} hint="[Y/n]"

    [[ $default == y ]] || hint="[y/N]"
    read -r -p "${YELLOW}?${RESET} ${BOLD}$1${RESET} $hint " answer </dev/tty || no_input
    [[ -n $answer ]] || answer=$default
    [[ $answer == [Yy]* ]]
}

wait_enter() {
    read -r -p "${YELLOW}▶${RESET} ${BOLD}$1${RESET}, then press Enter " _ </dev/tty || no_input
}

no_input() {
    echo
    die "No answer: the input was closed. Run the script in a terminal"
}

# Tells why before sudo asks for the password; later sudo calls reuse the cached login.
need_root() {
    sudo -n true 2>/dev/null && return
    printf '%s🔑 Input password for %s%s\n' "$YELLOW" "$1" "$RESET"
    sudo -v
}

# Runs "$@" (step name $1 first) with its output in install.log only; a terminal shows
# one live line with a spinner and the newest output line instead.
run_logged() {
    local label=$1 rcfile pid start rc=0 i=0 cols text t0=$SECONDS
    local frames=(⠋ ⠙ ⠹ ⠸ ⠼ ⠴ ⠦ ⠧ ⠇ ⠏)
    shift

    rcfile=$(mktemp)
    start=$(wc -l <"$LOG")
    if ((INTERACTIVE)); then printf '➜ %s\n' "$label" >>"$LOG"; else step "$label"; fi
    (
        trap - ERR
        set +e
        "$@" </dev/null 2>&1
        echo $? >"$rcfile"
    ) | sed -u -e 's/\r/\n/g' -e 's/\x1b\[[0-9;?]*[A-Za-z]//g' >>"$LOG" &
    pid=$!
    if ((INTERACTIVE)); then
        cols=$(stty size </dev/tty 2>/dev/null | cut -d' ' -f2)
        cols=${cols:-80}
        while kill -0 "$pid" 2>/dev/null; do
            # one row, never wider than the terminal, so \r redraws it in place
            text=$(printf '%dm%02ds %s' $(((SECONDS - t0) / 60)) $(((SECONDS - t0) % 60)) \
                "$label")
            printf '\r\e[K%s%s%s %s' "$BLUE" "${frames[i++ % 10]}" "$RESET" \
                "${text:0:cols-3}" >/dev/tty
            sleep 0.2
        done
        printf '\r\e[K' >/dev/tty
    fi
    wait "$pid" || true
    rc=$(<"$rcfile")
    rm -f "$rcfile"
    if [[ $rc != 0 ]]; then
        printf '%sLast output lines:%s\n' "$DIM" "$RESET"
        tail -n +"$((start + 2))" "$LOG" | grep -v '^[[:space:]]*$' | tail -n 10 | sed 's/^/  /'
        die "$label failed (exit $rc). Full output: $LOG"
    fi
}

version_ge() {
    printf '%s\n%s\n' "$2" "$1" | sort -V -C
}

os_field() {
    # shellcheck source=/dev/null
    (. /etc/os-release && printf '%s' "${!1:-}")
}

detect_platform() {
    local model="unknown"

    if [[ -r /proc/device-tree/model ]]; then
        model=$(tr -d '\0' </proc/device-tree/model)
    elif [[ -r /sys/class/dmi/id/product_name ]]; then
        model=$(</sys/class/dmi/id/product_name)
    fi
    IS_JETSON=0
    PLATFORM_L4T=""
    if [[ -r /etc/nv_tegra_release ]]; then
        IS_JETSON=1
        PLATFORM_L4T=$(sed -nE '1s/^# R([0-9]+).*REVISION: ([0-9.]+).*/R\1.\2/p' \
            /etc/nv_tegra_release)
    fi
    PLATFORM_MODEL=$model
}

print_header() {
    printf '\n%s=== Humanola YAM Installer ===%s\n' "$BOLD" "$RESET"
    printf 'Platform: %s (%s)\n' "$PLATFORM_MODEL" "$(uname -m)"
    if [[ -n $PLATFORM_L4T ]]; then printf 'L4T: %s\n' "$PLATFORM_L4T"; fi
    printf 'Kernel: %s\n' "$(uname -r)"
    printf 'OS: %s %s\n' "$(os_field NAME)" "$(os_field VERSION_ID)"
    printf '%s====%s\n' "$BOLD" "$RESET"
}

find_uv() {
    UV=$(command -v uv || true)
    [[ -n $UV ]] || { [[ -x $HOME/.local/bin/uv ]] && UV=$HOME/.local/bin/uv; }
    [[ -n $UV ]]
}

find_conda() {
    local c

    for c in mamba micromamba conda /opt/mamba/bin/mamba /opt/mamba/bin/conda \
        "$HOME/miniforge3/bin/mamba" "$HOME/miniforge3/bin/conda"; do
        if command -v "$c" >/dev/null 2>&1; then
            CONDA=$(command -v "$c")
            return 0
        fi
    done
    return 1
}

# Prints "<name> <path>" for every conda env except base.
list_envs() {
    "$CONDA" env list --json | python3 -c '
import json, os, sys
for p in json.load(sys.stdin)["envs"]:
    if os.path.basename(os.path.dirname(p)) == "envs":
        print(os.path.basename(p), p)'
}

# Prints the path of conda env $1 (default: $ENV_NAME), or nothing.
env_prefix() {
    local want=${1:-$ENV_NAME} name path

    while read -r name path; do
        if [[ $name == "$want" ]]; then
            echo "$path"
            break
        fi
    done < <(list_envs)
}

require_env() {
    local prefix

    find_conda || die "conda/mamba not found. Run './install-autostart.sh system' first"
    find_uv || die "uv not found. Run './install-autostart.sh system' first"
    prefix=$(env_prefix)
    [[ -n $prefix ]] || die "Conda env '$ENV_NAME' not found. Run './install-autostart.sh env'"
    ENV_PY="$prefix/bin/python"
}

# The installed i2rt as a version. Its own version field stays 1.1.2 in every release, so
# the version comes from the "# i2rt vX.Y.Z" comment when the pinned commit is installed.
i2rt_ref() {
    local commit ver

    commit=$("$UV" pip freeze --python "$ENV_PY" 2>/dev/null |
        sed -n 's/^i2rt @ git+.*@\([0-9a-f]\{40\}\).*/\1/p')
    if [[ -n $commit && $commit == "$(i2rt_pin_commit)" ]]; then
        i2rt_pin
    elif [[ -n $commit ]]; then
        echo "git ${commit:0:7}"
    elif ver=$(pkg_version i2rt); then
        echo "$ver (not from git)"
    else
        echo "not installed"
    fi
}

i2rt_pin_commit() {
    sed -n 's/^i2rt @ git+.*@\([0-9a-f]\{40\}\).*/\1/p' "$REPO_DIR/requirements.txt"
}

# The i2rt version pinned in requirements.txt (its "# i2rt vX.Y.Z" comment).
i2rt_pin() {
    sed -n 's/^# i2rt \(v[0-9][^ ]*\).*/\1/p' "$REPO_DIR/requirements.txt" | grep . ||
        echo "git $(i2rt_pin_commit | cut -c1-7)"
}

# Dry-runs "uv pip install" with the args after step name $1; true when nothing would change.
uv_up_to_date() {
    local label=$1 start
    shift

    start=$(wc -l <"$LOG")
    run_logged "$label" "$UV" pip install --python "$ENV_PY" --dry-run "$@"
    tail -n +"$((start + 1))" "$LOG" | grep -q "Would make no changes"
}

pkg_version() {
    "$UV" pip show --python "$ENV_PY" "$1" 2>/dev/null | sed -n 's/^Version: //p' | grep .
}

# Writes stdin to $1 with sudo (reason $2) when the content differs; returns 1 when unchanged.
install_file() {
    local dest=$1 reason=$2 tmp

    tmp=$(mktemp)
    cat >"$tmp"
    if [[ -f $dest ]] && cmp -s "$tmp" "$dest"; then
        ok "Up to date: $dest"
        rm -f "$tmp"
        return 1
    fi
    need_root "$reason"
    if [[ -f $dest ]]; then
        sudo cp "$dest" "$dest.bak"
        step "Updating $dest (previous version saved as $dest.bak)"
    else
        step "Creating $dest"
    fi
    sudo install -m 644 "$tmp" "$dest"
    rm -f "$tmp"
}

stage_clean() {
    local name="" prefix envs env path unit

    find_conda || die "conda/mamba not found, so there is no env to remove"
    envs=$(list_envs)
    if [[ -z $envs ]]; then
        ok "Nothing to remove: no conda envs found"
        return
    fi
    note "Conda envs:"
    while read -r env path; do item "$(printf '%-25s %s' "$env" "$path")"; done <<<"$envs"
    [[ -z $(env_prefix) ]] || name=$ENV_NAME
    while true; do
        read -r -e -i "$name" \
            -p "${YELLOW}▶${RESET} ${BOLD}Env to remove${RESET} (empty: cancel) " name \
            </dev/tty >/dev/tty 2>/dev/tty || no_input
        if [[ -z $name ]]; then
            note "Nothing removed"
            return
        fi
        prefix=$(env_prefix "$name")
        [[ -z $prefix ]] || break
        note "Conda env '$name' does not exist. Type a name from the list"
        name=""
    done
    unit="/etc/systemd/system/$name.service"
    if grep -qs -- "$prefix/" "$unit"; then
        note "Service $name uses this env; it cannot start until 'env' runs again"
    fi
    if confirm "Remove conda env '$name' ($prefix)?" n; then
        run_logged "Removing conda env '$name'" "$CONDA" env remove -y -n "$name"
        ok "Conda env '$name' removed"
    else
        note "Kept conda env '$name'"
    fi
}

stage_system() {
    local ver pkg status missing=()

    [[ $(os_field ID) == ubuntu ]] ||
        die "Unsupported OS '$(os_field ID)': Ubuntu 22.04 or newer is needed"
    ver=$(os_field VERSION_ID)
    version_ge "$ver" 22.04 || die "Ubuntu $ver is too old: 22.04 or newer is needed"
    ok "Ubuntu $ver is supported"
    for pkg in "${APT_PACKAGES[@]}"; do
        status=$(dpkg-query -W -f='${Status} ${Version}' "$pkg" 2>/dev/null || true)
        if [[ $status == "install ok installed "* ]]; then
            ok "$(printf '%-10s %s' "$pkg" "${status##* }")"
        else
            missing+=("$pkg")
        fi
    done
    if ((${#missing[@]})); then
        note "Missing packages: ${missing[*]}"
        if confirm "Install them now with apt-get?"; then
            need_root "system packages install"
            run_logged "Updating the package list" sudo apt-get update
            run_logged "Installing ${missing[*]}" sudo apt-get install -y "${missing[@]}"
            ok "Installed ${missing[*]}"
        else
            warn "Not installed: ${missing[*]}. Later stages may fail without them"
        fi
    fi

    if ! find_uv; then
        note "uv (Python package installer) not found"
        if confirm "Install uv to ~/.local/bin?"; then
            run_logged "Installing uv" sh -c 'curl -LsSf https://astral.sh/uv/install.sh | sh'
            find_uv || die "uv install failed"
        else
            warn "uv not installed. The 'env' stage needs it"
        fi
    fi
    if [[ -n ${UV:-} ]]; then
        ok "$(printf '%-10s %s' uv "$("$UV" --version | cut -d' ' -f2)")  ${DIM}($UV)${RESET}"
    fi

    if ! find_conda; then
        note "conda/mamba not found"
        if confirm "Install Miniforge (conda + mamba) to ~/miniforge3?"; then
            local installer
            installer=$(mktemp --suffix=.sh)
            run_logged "Downloading Miniforge" \
                curl -fsSL -o "$installer" "$MINIFORGE_URL/Miniforge3-Linux-$(uname -m).sh"
            run_logged "Installing Miniforge" bash "$installer" -b -p "$HOME/miniforge3"
            rm -f "$installer"
            find_conda || die "Miniforge install failed"
        else
            warn "conda/mamba not installed. The 'env' stage needs it"
        fi
    fi
    if [[ -n ${CONDA:-} ]]; then
        ok "$(printf '%-10s %s' "$(basename "$CONDA")" "$("$CONDA" --version | head -1)")" \
            " ${DIM}($CONDA)${RESET}"
    fi
}

stage_env() {
    local prefix ver created=0

    find_conda || die "conda/mamba not found. Run './install-autostart.sh system' first"
    find_uv || die "uv not found. Run './install-autostart.sh system' first"
    prefix=$(env_prefix)
    if [[ -n $prefix ]]; then
        ok "Conda env '$ENV_NAME' exists: $("$prefix/bin/python" --version)" \
            "${DIM}($prefix)${RESET}"
    else
        run_logged "Creating conda env '$ENV_NAME' with Python 3.11" \
            "$CONDA" create -y -n "$ENV_NAME" -c conda-forge python=3.11
        prefix=$(env_prefix)
        [[ -n $prefix ]] || die "Conda env '$ENV_NAME' was not created"
        ok "Conda env '$ENV_NAME' created ${DIM}($prefix)${RESET}"
        created=1
    fi
    ENV_PY="$prefix/bin/python"

    # uv compares the installed i2rt git commit with the pin, not its stale version field.
    # The dry-run clones i2rt and fetches every package's metadata: slow on a cold cache.
    if ((!created)) && uv_up_to_date "Checking requirements.txt" -r "$REPO_DIR/requirements.txt"
    then
        ok "requirements.txt is up to date: i2rt $(i2rt_ref), quadprog $(pkg_version quadprog)"
    else
        run_logged "Installing requirements.txt (i2rt: $(i2rt_ref) -> $(i2rt_pin))" \
            "$UV" pip install --python "$ENV_PY" -r "$REPO_DIR/requirements.txt"
        ok "requirements.txt installed: i2rt $(i2rt_ref), quadprog $(pkg_version quadprog)"
    fi

    # -P upgrades only the SDK, not the packages pinned by requirements.txt
    ver=$(pkg_version humanola || true)
    if [[ -n $ver ]] && uv_up_to_date "Checking for a humanola SDK update" \
        --extra-index-url "$HUMANOLA_INDEX" -P humanola humanola; then
        ok "humanola SDK $ver is up to date"
    else
        run_logged "Installing the humanola SDK${ver:+ (update from $ver)}" "$UV" pip install \
            --python "$ENV_PY" --extra-index-url "$HUMANOLA_INDEX" -P humanola humanola
        ok "humanola SDK $(pkg_version humanola) installed"
    fi
}

build_gs_usb() {
    local kver base tmp

    kver=$(uname -r)
    [[ -d /lib/modules/$kver/build ]] ||
        die "Kernel build files missing (/lib/modules/$kver/build). Install linux-headers-$kver"
    base=${kver%%-*}
    [[ $base == *.*.0 ]] && base=${base%.0}
    tmp=$(mktemp -d)
    run_logged "Downloading gs_usb.c from Linux v$base" \
        curl -fsSL -o "$tmp/gs_usb.c" "$KERNEL_SRC_URL/drivers/net/can/usb/gs_usb.c?h=v$base"
    echo 'obj-m += gs_usb.o' >"$tmp/Makefile"
    run_logged "Building gs_usb.ko for kernel $kver" \
        make -C "/lib/modules/$kver/build" M="$tmp" modules
    need_root "gs_usb kernel module install"
    sudo install -D -m 644 "$tmp/gs_usb.ko" "/lib/modules/$kver/updates/gs_usb.ko"
    rm -rf "$tmp"
    sudo depmod -a
    ok "gs_usb installed ${DIM}(/lib/modules/$kver/updates/gs_usb.ko)${RESET}"
    note "After a kernel update, run './install-autostart.sh can' again"
}

stage_can() {
    local kver magic mod

    kver=$(uname -r)
    magic=$(modinfo -F vermagic gs_usb 2>/dev/null || true)
    if [[ ${magic%% *} == "$kver" ]]; then
        ok "gs_usb module is installed for kernel ${magic%% *}" \
            "${DIM}($(modinfo -n gs_usb))${RESET}"
    else
        if [[ -n $magic ]]; then
            note "gs_usb module is built for kernel ${magic%% *}, but kernel $kver is running"
        else
            note "gs_usb module not found for kernel $kver"
        fi
        if confirm "Build and install the gs_usb CAN module now?"; then
            build_gs_usb
        else
            warn "gs_usb not installed. The arms cannot connect without it"
        fi
    fi

    for mod in can_dev gs_usb; do
        if lsmod | awk '{print $1}' | grep -qx "$mod"; then
            ok "Kernel module $mod is loaded"
        elif modinfo "$mod" >/dev/null 2>&1; then
            need_root "loading the $mod kernel module"
            step "Loading kernel module $mod..."
            sudo modprobe "$mod"
            ok "Kernel module $mod is loaded"
        else
            warn "Kernel module $mod is not available"
        fi
    done

    require_env
    if "$ENV_PY" -c "import i2rt, can.interfaces.socketcan" 2>/dev/null; then
        ok "i2rt $(i2rt_ref) and python-can work in env '$ENV_NAME'"
    else
        warn "i2rt or python-can does not load in env '$ENV_NAME'." \
            "Run './install-autostart.sh env'"
    fi
}

autosuspend_kernel_option() {
    local now conf=/boot/extlinux/extlinux.conf

    now=$(cat /sys/module/usbcore/parameters/autosuspend 2>/dev/null || echo "?")
    if ((IS_JETSON)) && [[ -f $conf ]]; then
        if ! grep -E '^\s*APPEND' "$conf" | grep -qv -- "$AUTOSUSPEND_OPT"; then
            ok "Kernel option $AUTOSUSPEND_OPT is set in $conf (active value: $now)"
            return
        fi
        step "Adding $AUTOSUSPEND_OPT to the boot entries in $conf (backup: $conf.bak)..."
        need_root "kernel option change in $conf"
        sudo cp "$conf" "$conf.bak"
        sudo sed -i -E "/^\s*APPEND/{/$AUTOSUSPEND_OPT/!s/\$/ $AUTOSUSPEND_OPT/}" "$conf"
    elif [[ -f /etc/default/grub ]]; then
        if grep -E '^GRUB_CMDLINE_LINUX_DEFAULT=' /etc/default/grub |
            grep -q -- "$AUTOSUSPEND_OPT"; then
            ok "Kernel option $AUTOSUSPEND_OPT is set in /etc/default/grub (active value: $now)"
            return
        fi
        step "Adding $AUTOSUSPEND_OPT to /etc/default/grub (backup: /etc/default/grub.bak)..."
        need_root "kernel option change in /etc/default/grub"
        sudo cp /etc/default/grub /etc/default/grub.bak
        sudo sed -i -E "s/^(GRUB_CMDLINE_LINUX_DEFAULT=\"[^\"]*)\"/\1 $AUTOSUSPEND_OPT\"/" \
            /etc/default/grub
        run_logged "Updating the GRUB boot config" sudo update-grub
    else
        warn "No extlinux.conf or GRUB config found." \
            "Add $AUTOSUSPEND_OPT to the kernel command line by hand"
        return
    fi
    note "Reboot to apply the new kernel option"
}

stage_tweaks() {
    local changed=0

    if install_file "$AUTOSUSPEND_RULES" "USB autosuspend udev rule" \
        <<'EOF'; then changed=1; fi
ACTION=="add", SUBSYSTEM=="usb", TEST=="power/control", ATTR{power/control}="on"
ACTION=="add", SUBSYSTEM=="usb", TEST=="power/autosuspend_delay_ms", ATTR{power/autosuspend_delay_ms}="-1"
ACTION=="add", SUBSYSTEM=="platform", DRIVER=="tegra-xusb", TEST=="power/control", ATTR{power/control}="on"
EOF
    install_file "$AUTOSUSPEND_CONF" "USB autosuspend modprobe option" \
        <<<"options usbcore autosuspend=-1" || true
    if ((changed)); then
        sudo udevadm control --reload
        ok "udev rules reloaded"
    fi
    autosuspend_kernel_option
}

remove_kernel_option() {
    local conf=/boot/extlinux/extlinux.conf grub=/etc/default/grub

    if [[ -f $conf ]] && grep -qE "^\s*APPEND.*$AUTOSUSPEND_OPT" "$conf"; then
        need_root "kernel option change in $conf"
        sudo cp "$conf" "$conf.bak"
        sudo sed -i -E "/^\s*APPEND/s/ ?$AUTOSUSPEND_OPT//g" "$conf"
        ok "Removed $AUTOSUSPEND_OPT from $conf (backup: $conf.bak)"
    elif grep -qsE "^GRUB_CMDLINE_LINUX_DEFAULT=.*$AUTOSUSPEND_OPT" "$grub"; then
        need_root "kernel option change in $grub"
        sudo cp "$grub" "$grub.bak"
        sudo sed -i -E "/^GRUB_CMDLINE_LINUX_DEFAULT=/s/ ?$AUTOSUSPEND_OPT//g" "$grub"
        run_logged "Updating the GRUB boot config" sudo update-grub
        ok "Removed $AUTOSUSPEND_OPT from $grub (backup: $grub.bak)"
    else
        ok "Kernel option $AUTOSUSPEND_OPT is not set"
        return
    fi
    note "Reboot to apply the kernel option change"
}

stage_uninstall() {
    local unit="/etc/systemd/system/$SERVICE_NAME.service" file files=() prefix="" shared=0

    # The udev rules and boot options serve every env; only the default env owns them.
    [[ $ENV_NAME != "$DEFAULT_ENV_NAME" ]] || shared=1
    for file in "$unit" "$AUTOSUSPEND_RULES" "$CAN_RULES" "$CAM_RULES" "$AUTOSUSPEND_CONF"; do
        [[ -f $file ]] && { ((shared)) || [[ $file == "$unit" ]]; } && files+=("$file")
    done
    if find_conda; then prefix=$(env_prefix); fi
    step "Uninstall removes:"
    [[ -z $prefix ]] || item "Conda env '$ENV_NAME' ($prefix)"
    for file in "${files[@]}"; do item "$file"; done
    if ((shared)); then
        item "Kernel option $AUTOSUSPEND_OPT, if set"
        note "Kept: system packages, uv, conda and the gs_usb module"
    else
        note "Kept: the udev rules, modprobe and kernel options (shared with" \
            "'$DEFAULT_ENV_NAME'), system packages, uv, conda and the gs_usb module"
    fi
    if ! confirm "Uninstall '$ENV_NAME'?" n; then
        note "Nothing removed"
        return
    fi

    # The service runs from the env, so stop it first.
    if [[ -f $unit ]]; then
        need_root "systemd service removal"
        run_logged "Stopping and disabling $SERVICE_NAME" \
            sudo systemctl disable --now "$SERVICE_NAME"
    fi
    if [[ -n $prefix ]]; then
        run_logged "Removing conda env '$ENV_NAME'" "$CONDA" env remove -y -n "$ENV_NAME"
        ok "Conda env '$ENV_NAME' removed"
    fi
    if ((${#files[@]})); then
        need_root "removing the service, udev rules and modprobe option"
        sudo rm -f "${files[@]}"
        sudo systemctl daemon-reload
        sudo udevadm control --reload
        ok "Removed ${#files[@]} files; udev and systemd reloaded"
    fi
    if ((shared)); then remove_kernel_option; fi
}

# Prints "<iface> <serial>" for every connected arm USB-CAN adapter.
list_adapters() {
    local net usb

    for net in /sys/class/net/*; do
        [[ $(cat "$net/type" 2>/dev/null) == 280 && -e $net/device ]] || continue
        usb=$(readlink -f "$net/device/..")
        [[ $(cat "$usb/idVendor" 2>/dev/null) == "$CAN_USB_VENDOR" ]] || continue
        [[ $(cat "$usb/idProduct" 2>/dev/null) == "$CAN_USB_PRODUCT" ]] || continue
        echo "${net##*/} $(cat "$usb/serial" 2>/dev/null || echo "-")"
    done
}

# Prints "D405 <serial>" once per connected arm camera (Intel RealSense D405).
list_cameras() {
    local dev props

    for dev in /sys/class/video4linux/video*; do
        [[ -e $dev ]] || continue
        props=$(udevadm info -q property -p "$dev" 2>/dev/null || true)
        [[ $props == *"ID_VENDOR_ID=$CAM_USB_VENDOR"* ]] || continue
        [[ $props == *"ID_MODEL_ID=$CAM_USB_PRODUCT"* ]] || continue
        echo "D405 $(sed -n 's/^ID_SERIAL_SHORT=//p' <<<"$props" | grep . || echo "-")"
    done | sort -u
}

# Prints the index of the color (YUYV) video node of camera serial $1.
camera_yuyv_index() {
    local dev

    for dev in /sys/class/video4linux/video*; do
        [[ $(udevadm info -q property -p "$dev" 2>/dev/null) == *"ID_SERIAL_SHORT=$1"* ]] ||
            continue
        if v4l2-ctl -d "/dev/${dev##*/}" --list-formats 2>/dev/null | grep -q "'YUYV'"; then
            cat "$dev/index"
            return
        fi
    done
    return 1
}

print_devices() {
    local name serial

    while read -r name serial; do
        item "$(printf '%-15s serial %s' "$name" "$serial")"
    done <<<"$1"
}

# Waits until no device listed by $1 ($2 names them) is plugged in.
wait_unplugged() {
    local list=$1 what=$2 found

    found=$("$list")
    while [[ -n $found ]]; do
        note "These $what are still plugged in:"
        print_devices "$found"
        wait_enter "Unplug ALL $what"
        found=$("$list")
    done
    ok "No $what plugged in"
}

# Waits for one new device from list function $1 ($2 names it), ignoring serial $3;
# sets DETECTED_SERIAL.
detect_device() {
    local list=$1 what=$2 skip=$3 new end

    while true; do
        wait_enter "Plug in the $what"
        step "Looking for the $what (up to $DETECT_TIMEOUT_S s)..."
        new=""
        end=$((SECONDS + DETECT_TIMEOUT_S))
        while ((SECONDS < end)); do
            udevadm settle -t 1 || true
            new=$("$list" | awk -v skip="$skip" '$2 != skip')
            [[ -z $new ]] || break
            sleep 0.5
        done
        if [[ -z $new ]]; then
            note "The $what was not found. Check the USB cable and try again"
        elif (($(wc -l <<<"$new") > 1)); then
            note "More than one new device found. Leave only the $what plugged in:"
            print_devices "$new"
        elif [[ ${new#* } == "-" ]]; then
            die "The $what (${new%% *}) has no USB serial, so no udev rule can match it"
        else
            DETECTED_SERIAL=${new#* }
            ok "Found the $what: ${new%% *}, serial $DETECTED_SERIAL"
            return
        fi
    done
}

can_rule() {
    printf 'SUBSYSTEM=="net", ACTION=="add", SUBSYSTEMS=="usb", ATTRS{idVendor}=="%s", ' \
        "$CAN_USB_VENDOR"
    printf 'ATTRS{idProduct}=="%s", ATTRS{serial}=="%s", NAME="%s"\n' \
        "$CAN_USB_PRODUCT" "$1" "$2"
}

detect_adapters() {
    local left right rules iface

    wait_unplugged list_adapters "arm USB-CAN adapters"
    detect_device list_adapters "LEFT arm USB-CAN adapter" ""
    left=$DETECTED_SERIAL
    detect_device list_adapters "RIGHT arm USB-CAN adapter" "$left"
    right=$DETECTED_SERIAL

    rules="# Written by install-autostart.sh detect"$'\n'
    if ((IS_JETSON)) && [[ -e /sys/bus/platform/devices/c310000.mttcan ]]; then
        rules+=$'\n# Jetson built-in CAN controller (not connected to an arm)\n'
        rules+='SUBSYSTEM=="net", ACTION=="add", KERNELS=="c310000.mttcan", NAME="jetson-can"'$'\n'
    fi
    rules+=$'\n# YAM left arm\n'"$(can_rule "$left" yam-can-left)"$'\n'
    rules+=$'\n# YAM right arm\n'"$(can_rule "$right" yam-can-right)"
    note "Adapter names to save:"
    item "$(printf '%-15s serial %s' yam-can-left "$left")"
    item "$(printf '%-15s serial %s' yam-can-right "$right")"
    if grep -qs "piper-can" "$CAN_RULES"; then
        note "The old piper-can rule is removed (the Piper arm is not used)"
    fi
    if printf '%s\n' "$rules" | install_file "$CAN_RULES" "arm adapter udev rule install"; then
        sudo udevadm control --reload
        sudo udevadm trigger --subsystem-match=net --action=add
        udevadm settle -t 5 || true
    fi

    for iface in "${CAN_IFACES[@]}"; do
        until ip link show "$iface" >/dev/null 2>&1; do
            note "$iface does not exist yet"
            wait_enter "Unplug the ${iface#yam-can-} arm adapter and plug it in again"
            udevadm settle -t 5 || true
        done
        ok "$iface is ready"
    done
}

# Sets YUYV_INDEX for camera serial $1, waiting for its video nodes to appear.
find_yuyv_index() {
    local end=$((SECONDS + 10))

    while ((SECONDS < end)); do
        YUYV_INDEX=$(camera_yuyv_index "$1") && return
        udevadm settle -t 1 || true
        sleep 0.5
    done
    die "Camera $1 has no color (YUYV) video stream"
}

detect_cameras() {
    local side serial index rules="# Written by install-autostart.sh detect" name

    wait_unplugged list_cameras "arm cameras (RealSense D405)"
    serial=""
    for side in left right; do
        detect_device list_cameras "${side^^} arm camera (RealSense D405)" "$serial"
        serial=$DETECTED_SERIAL
        find_yuyv_index "$serial"
        index=$YUYV_INDEX
        ok "Color (YUYV) stream of the $side camera: video node index $index"
        rules+=$'\n\n'"# YAM $side arm camera, color stream"$'\n'
        rules+="SUBSYSTEM==\"video4linux\", ENV{ID_SERIAL_SHORT}==\"$serial\", "
        rules+="ATTR{index}==\"$index\", SYMLINK+=\"arm-cam-$side\""
    done
    if printf '%s\n' "$rules" | install_file "$CAM_RULES" "arm camera udev rule install"; then
        sudo udevadm control --reload
        sudo udevadm trigger --subsystem-match=video4linux --action=change
        udevadm settle -t 5 || true
    fi

    for name in "${CAM_LINKS[@]}"; do
        until [[ -e /dev/$name ]]; do
            note "/dev/$name does not exist yet"
            wait_enter "Unplug the ${name#arm-cam-} arm camera and plug it in again"
            udevadm settle -t 5 || true
        done
        ok "/dev/$name is ready ${DIM}(-> $(readlink "/dev/$name"))${RESET}"
    done
}

stage_detect() {
    if confirm "Name the arm USB-CAN adapters (${CAN_IFACES[*]})?"; then
        detect_adapters
    else
        note "Arm adapters skipped"
    fi
    if confirm "Name the arm cameras (/dev/${CAM_LINKS[0]}, /dev/${CAM_LINKS[1]})?"; then
        detect_cameras
    else
        note "Arm cameras skipped"
    fi
}

stage_service() {
    local unit="/etc/systemd/system/$SERVICE_NAME.service" ip_bin iface dev devs="" pre=""
    local changed=0

    require_env
    ip_bin=$(command -v ip)
    for iface in "${CAN_IFACES[@]}"; do
        dev="sys-subsystem-net-devices-$(systemd-escape "$iface").device"
        devs+=" $dev"
        pre+="ExecStartPre=-$ip_bin link set $iface down"$'\n'
        pre+="ExecStartPre=$ip_bin link set $iface up type can bitrate $CAN_BITRATE"$'\n'
    done
    if install_file "$unit" "systemd service install" <<EOF; then
[Unit]
Description=Humanola YAM
Wants=network-online.target
After=network-online.target$devs
BindsTo=${devs# }

[Service]
Type=simple
User=root
WorkingDirectory=$REPO_DIR/src
Environment=PYTHONUNBUFFERED=1
${pre}ExecStart=$ENV_PY $REPO_DIR/src/main.py
KillSignal=SIGINT
Restart=on-failure
RestartSec=30

[Install]
WantedBy=multi-user.target$devs
EOF
        sudo systemctl daemon-reload
        changed=1
    fi
    if ((changed)) || ! systemctl is-active --quiet "$SERVICE_NAME"; then START_SERVICE=1; fi
    ok "Service $SERVICE_NAME is $(systemctl is-enabled "$SERVICE_NAME" || true)" \
        "and $(systemctl is-active "$SERVICE_NAME" || true)"
    for iface in "${CAN_IFACES[@]}"; do
        ip link show "$iface" >/dev/null 2>&1 ||
            warn "$iface not found, so the service waits for it." \
                "Run './install-autostart.sh detect'"
    done
}

# Prints the other installed services that bind the arm CAN adapters.
other_arm_services() {
    local f

    for f in /etc/systemd/system/*.service; do
        if [[ $f != */$SERVICE_NAME.service ]] && grep -qsF 'yam\x2dcan' "$f"; then
            basename "$f" .service
        fi
    done
}

start_service() {
    local other

    if confirm "Run $SERVICE_NAME.service now?"; then
        # Two services on the same CAN buses would both command the arms.
        for other in $(other_arm_services); do
            systemctl is-enabled --quiet "$other" || systemctl is-active --quiet "$other" ||
                continue
            note "Service $other also drives the arms"
            if confirm "Stop and disable $other first?"; then
                need_root "stopping $other"
                sudo systemctl disable --now "$other"
                ok "Service $other stopped and disabled"
            else
                warn "$other and $SERVICE_NAME both drive the arms: do not run them together"
            fi
        done
        need_root "systemd service start"
        # reenable also links the service to the adapter devices from [Install]
        sudo systemctl reenable "$SERVICE_NAME"
        step "Starting $SERVICE_NAME..."
        if sudo systemctl restart "$SERVICE_NAME"; then
            ok "Service $SERVICE_NAME is $(systemctl is-enabled "$SERVICE_NAME" || true)" \
                "and $(systemctl is-active "$SERVICE_NAME" || true)"
        else
            warn "Service $SERVICE_NAME did not start. See: journalctl -u $SERVICE_NAME"
        fi
    else
        note "Service not started. Start it later with: sudo systemctl enable --now $SERVICE_NAME"
    fi
}

finish_stage() {
    local problem

    if ((${#STAGE_PROBLEMS[@]} == 0)); then
        REPORT+=("${GREEN}✔ PASS${RESET}  $(stage_title "$CURRENT_STAGE")")
    else
        REPORT+=("${RED}✘ FAIL${RESET}  $(stage_title "$CURRENT_STAGE")")
        for problem in "${STAGE_PROBLEMS[@]}"; do
            REPORT+=("        ${YELLOW}⚠ $problem${RESET}")
        done
    fi
    CURRENT_STAGE=""
    STAGE_PROBLEMS=()
}

print_report() {
    local stage line

    printf '\n%s=== Report ===%s\n' "$BOLD" "$RESET"
    for line in "${REPORT[@]}"; do printf '%s\n' "$line"; done
    for stage in "${RUN[@]}"; do
        printf '%s\n' "${REPORT[@]}" | grep -qF "$(stage_title "$stage")" ||
            printf '%s– SKIP  %s (not run)%s\n' "$DIM" "$(stage_title "$stage")" "$RESET"
    done
    printf '%s====%s\n' "$BOLD" "$RESET"
}

# Runs on every exit: closes a stage stopped by an error and prints the report once.
on_exit() {
    if [[ -n $CURRENT_STAGE ]]; then
        ((${#STAGE_PROBLEMS[@]})) || STAGE_PROBLEMS+=("Stopped by an error")
        finish_stage
    fi
    if ((${#REPORT[@]})) && [[ -z ${REPORTED:-} ]]; then
        print_report
        printf '%sLog: %s%s\n' "$DIM" "$LOG" "$RESET"
    fi
}

stage_title() {
    case $1 in
    clean) echo "Clean: Remove the Python environment" ;;
    system) echo "System: Check and install system packages" ;;
    env) echo "Env: Set up the Python environment and libraries" ;;
    can) echo "CAN: Check, build and load the CAN kernel module" ;;
    tweaks) echo "Tweaks: Turn off USB autosuspend" ;;
    detect) echo "Detect: Find and name the arm USB-CAN adapters and cameras" ;;
    service) echo "Service: Install the systemd service" ;;
    uninstall) echo "Uninstall: Remove the service, env, udev rules and kernel option" ;;
    esac
}

main() {
    local stages=() stage i=0 full=0

    while (($#)); do
        case $1 in
        -h | --help)
            usage
            exit 0
            ;;
        --env-name)
            [[ -n ${2:-} ]] || die "--env-name needs a value"
            ENV_NAME=$2
            shift
            ;;
        --env-name=*) ENV_NAME=${1#*=} ;;
        all)
            stages+=("${ALL_STAGES[@]}")
            full=1
            ;;
        clean | system | env | can | tweaks | detect | service | uninstall)
            stages+=("$1")
            ;;
        *) die "Unknown argument '$1'. See './install-autostart.sh --help'" ;;
        esac
        shift
    done
    # The service has the env's name, so each env gets its own service.
    [[ $ENV_NAME =~ ^[A-Za-z0-9_.-]+$ ]] ||
        die "Invalid env name '$ENV_NAME': use letters, digits and - _ ."
    SERVICE_NAME=$ENV_NAME
    if [[ " ${stages[*]} " == *" uninstall "* ]] && ((${#stages[@]} > 1)); then
        die "'uninstall' runs alone, without other stages"
    fi
    if ((${#stages[@]} == 0)); then
        stages=("${ALL_STAGES[@]}")
        full=1
    fi
    # new adapter names need the service unit that waits for them
    [[ " ${stages[*]} " != *" detect "* ]] || stages+=(service)
    for stage in "${STAGE_ORDER[@]}"; do
        [[ " ${stages[*]} " == *" $stage "* ]] && RUN+=("$stage")
    done
    ((EUID != 0)) || die "Run as a normal user: the script calls sudo where it needs root"

    # The terminal keeps the colors; install.log gets the same output without them.
    touch "$LOG"
    exec > >(tee >(sed -u 's/\x1b\[[0-9;]*m//g' >>"$LOG")) 2>&1
    # stderr, so the message never ends up inside a captured $(...) value
    trap 'warn "Failed at line $LINENO: $BASH_COMMAND (log: $LOG)" >&2' ERR
    detect_platform
    if ((full)); then print_header; fi

    trap on_exit EXIT
    for stage in "${RUN[@]}"; do
        i=$((i + 1))
        printf '\n%sStage [%d/%d]. %s%s\n' "$BOLD$YELLOW" "$i" "${#RUN[@]}" \
            "$(stage_title "$stage")" "$RESET"
        CURRENT_STAGE=$stage
        "stage_${stage//-/_}"
        finish_stage
    done
    print_report
    REPORTED=1
    if ((START_SERVICE)); then start_service; fi
    printf '%sLog: %s%s\n' "$DIM" "$LOG" "$RESET"
}

main "$@"
