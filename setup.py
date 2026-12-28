#!/usr/bin/env python3

import argparse
import json
import os
import platform
import re
import readline
import shlex
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import traceback
import urllib.request
from contextlib import suppress
from itertools import count
from pathlib import Path
from subprocess import STDOUT

INTERACTIVE = sys.stdout.isatty()
_C = INTERACTIVE
RED, GREEN, YELLOW = ("\033[31m", "\033[32m", "\033[33m") if _C else ("", "", "")
BOLD, RESET = ("\033[1m", "\033[0m") if _C else ("", "")
Q_YELLOW, Q_BOLD, Q_RESET = (f"\001{c}\002" if c else "" for c in (YELLOW, BOLD, RESET))
FRAMES = "|/-\\"
REPO_DIR = Path(__file__).resolve().parent
LOG = REPO_DIR / "install.log"
TMP_DIR = tempfile.TemporaryDirectory(prefix="humanola-setup-")
TMP = TMP_DIR.name
ALL_STAGES = ["system", "env", "can", "tweaks", "service"]
log_file = None
terminal = threading.Lock()
pending: list[str] = []
stage_line = ""

DEFAULT_ENV_NAME = "humanola-yam"
DEFAULT_CONDA_DIR = "/opt/mamba"
env_name = DEFAULT_ENV_NAME
conda_dir = DEFAULT_CONDA_DIR
conda = ""
uv = ""
env_py = ""

INSTALLERS = {
    "mamba": "https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-{arch}.sh",
    "conda": "https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-{arch}.sh",
}
UV_INSTALL = "https://astral.sh/uv/install.sh"
APT_PACKAGES = "git curl python3 iproute2 udev usbutils can-utils v4l-utils make gcc g++".split()

REQUIREMENTS = REPO_DIR / "requirements.txt"
HUMANOLA_INDEX = "https://releases.humanola.com/py/"
SDK_ARGS = ["--extra-index-url", HUMANOLA_INDEX, "-P", "humanola", "humanola"]

KERNEL_SRC_URL = "https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git/plain"

AUTOSUSPEND_OPT = "usbcore.autosuspend=-1"
AUTOSUSPEND_RULES = Path("/etc/udev/rules.d/50-usb-no-autosuspend.rules")
AUTOSUSPEND_CONF = Path("/etc/modprobe.d/usb-autosuspend.conf")
EXTLINUX = Path("/boot/extlinux/extlinux.conf")
NO_AUTOSUSPEND = """\
ACTION=="add", SUBSYSTEM=="usb", TEST=="power/control", ATTR{power/control}="on"
ACTION=="add", SUBSYSTEM=="usb", TEST=="power/autosuspend_delay_ms", \
ATTR{power/autosuspend_delay_ms}="-1"
ACTION=="add", SUBSYSTEM=="platform", DRIVER=="tegra-xusb", TEST=="power/control", \
ATTR{power/control}="on"
"""

CAN_IFACES = ["yam-can-left", "yam-can-right"]
CAN_USB_ID = ("1d50", "606f")
CAN_RULES = Path("/etc/udev/rules.d/90-humanola-can.rules")
ARPHRD_CAN = "280"
MTTCAN = "c310000.mttcan"
CAM_USB_ID = ("8086", "0b5b")
CAM_LINKS = ["arm-cam-left", "arm-cam-right"]
CAM_RULES = Path("/etc/udev/rules.d/91-humanola-cam.rules")
V4L = Path("/sys/class/video4linux")
NAME_RE = re.compile(r"[A-Za-z0-9_.-]+")
DETECT_TIMEOUT_S = 15

JETSON_CAN_RULE = f'SUBSYSTEM=="net", ACTION=="add", KERNELS=="{MTTCAN}", NAME="jetson-can"'
CAN_RULE = (
    'SUBSYSTEM=="net", ACTION=="add", SUBSYSTEMS=="usb", ATTRS{{idVendor}}=="{id[0]}", '
    'ATTRS{{idProduct}}=="{id[1]}", ATTRS{{serial}}=="{serial}", NAME="{name}"'
)
CAM_RULE = (
    'SUBSYSTEM=="video4linux", ENV{{ID_SERIAL_SHORT}}=="{serial}", '
    'ATTR{{index}}=="{index}", SYMLINK+="{name}"'
)

CAN_BITRATE = "1000000"
UNIT_DIR = Path("/etc/systemd/system")
UNIT = """\
[Unit]
Description=Humanola YAM
Wants=network-online.target
After=network-online.target{after}
BindsTo={binds}

[Service]
Type=simple
User=root
WorkingDirectory={src}
Environment=PYTHONUNBUFFERED=1
{pre}ExecStart={python} {src}/main.py
KillSignal=SIGINT
Restart=on-failure
RestartSec=30

[Install]
WantedBy=multi-user.target{after}
"""

HELP = f"""\
Stages (default: {" ".join(ALL_STAGES)}):
  system          Install system packages, uv and mamba or conda
  env [NAME]      Create the conda env NAME (default {DEFAULT_ENV_NAME})
  can             Build and load the gs_usb CAN module
  tweaks          Turn off USB autosuspend
  detect          Name the arm CAN adapters and cameras
  service [NAME]  Install and start NAME.service
  all             Run all stages step-by-step (default)
"""


class Fail(Exception):
    pass


def die(text: str) -> None:
    raise Fail(text)


def log(text: str) -> None:
    if log_file:
        log_file.write(text + "\n")


def show(text: str) -> None:
    with terminal:
        print(f"\r\033[K{text}" if INTERACTIVE else text, flush=True)


def note(text: str) -> None:
    log(text)
    pending.append(text)


def warn(text: str) -> None:
    log(f"⚠ {text}")
    show(f"{YELLOW}⚠ {text}{RESET}")


def spin(stop: threading.Event) -> None:
    for i in count():
        if stop.wait(0.1):
            return
        if i % 600 == 0:
            out("sudo -n -v")
        if INTERACTIVE:
            with terminal:
                print(f"\r\033[K{FRAMES[i % 4]} {stage_line}", end="", flush=True)


def ask(question: str, prefill: str = "", mark: str = "▶") -> str:
    prompt = f"{Q_YELLOW}{mark}{Q_RESET} {Q_BOLD}{question}{Q_RESET} "
    if prefill:
        readline.set_pre_input_hook(lambda: (readline.insert_text(prefill), readline.redisplay()))
    with terminal:
        print("\r\033[K" if INTERACTIVE else "", end="")
        print("".join(f"{line}\n" for line in pending), end="")
        pending.clear()
        try:
            answer = input(prompt).strip()
        except EOFError:
            answer = None
        finally:
            readline.set_pre_input_hook(None)
    if answer is None:
        die("No answer: the input was closed. Run the script in a terminal")
    log(f"{mark} {question} {answer}")
    return answer


def confirm(question: str, default: bool = True) -> bool:
    answer = ask(f"{question} {'[Y/n]' if default else '[y/N]'}", mark="?")
    return answer.lower().startswith("y") if answer else default


def out(cmd: str | list[str]) -> str:
    cmd = shlex.split(cmd) if isinstance(cmd, str) else cmd
    with suppress(FileNotFoundError):
        run = subprocess.run(cmd, capture_output=True, text=True)
        return run.stdout.strip()
    return ""


def sh(cmd: str | list[str], label: str = "", stdin: str = "") -> None:
    cmd = shlex.split(cmd) if isinstance(cmd, str) else cmd
    log(f"➜ {label or shlex.join(cmd)}")
    run = subprocess.run(cmd, input=stdin, stdout=log_file, stderr=STDOUT, text=True)
    if run.returncode:
        die(f"{label or shlex.join(cmd)} failed (exit {run.returncode})")


def read(path: Path) -> str:
    with suppress(OSError):
        return path.read_text().strip()
    return ""


def download(url: str, dest: str) -> None:
    log(f"➜ download {url}")
    request = urllib.request.Request(url, headers={"User-Agent": "humanola-setup"})
    try:
        with urllib.request.urlopen(request, timeout=60) as src, open(dest, "wb") as dst:
            shutil.copyfileobj(src, dst)
    except OSError as e:
        die(f"Download failed: {url} ({e})")


def install_file(dest: Path, content: str) -> bool:
    if dest.is_file() and dest.read_text() == content:
        return False
    backup = "--backup=simple --suffix=.bak"
    sh(f"sudo install -m 644 {backup} /dev/stdin {dest}", stdin=content)
    return True


def find_tools(need: bool = False) -> None:
    global uv, conda, conda_dir
    path = os.environ.get("PATH", "")
    uv = shutil.which("uv", path=f"{path}:{Path.home()}/.local/bin") or ""
    while True:
        tools = ("mamba", "micromamba", "conda")
        found = (shutil.which(t, path=f"{conda_dir}/bin:{path}") for t in tools)
        conda = next(filter(None, found), "")
        if conda or not need:
            break
        note(f"conda/mamba not found in {conda_dir} or PATH")
        folder = ask("Conda/mamba folder (empty: stop)", conda_dir)
        if not folder:
            die("conda/mamba not found. Run './setup.py system' first")
        conda_dir = str(Path(folder).expanduser().resolve())
    if need and not uv:
        die("uv not found. Run './setup.py system' first")


def list_envs() -> dict[str, str]:
    info = json.loads(out([conda, "info", "--json"]) or "{}")
    own = Path(info.get("root_prefix") or info.get("base environment", ""), "envs")
    envs = json.loads(out([conda, "env", "list", "--json"]) or "{}").get("envs", [])
    return {Path(p).name: p for p in envs if Path(p).parent == own}


def require_env() -> None:
    global env_py
    find_tools(need=True)
    if not (prefix := list_envs().get(env_name)):
        die(f"Conda env '{env_name}' not found. Run './setup.py env'")
    env_py = f"{prefix}/bin/python"


def stage_system() -> None:
    global conda_dir
    osr = platform.freedesktop_os_release()
    ver = osr.get("VERSION_ID", "0")
    if osr.get("ID") != "ubuntu" or tuple(map(int, ver.split("."))) < (22, 4):
        die(f"Ubuntu 22.04 or newer is needed, found {osr.get('PRETTY_NAME', '?')}")
    query = ["dpkg-query", "-W", "-f=${Package} ${Status}\\n", *APT_PACKAGES]
    lines = out(query).splitlines()
    ok = {x.split()[0] for x in lines if x.endswith(" install ok installed")}
    missing = [p for p in APT_PACKAGES if p not in ok]
    if missing:
        names = " ".join(missing)
        note(f"Missing packages: {names}")
        if confirm("Install them now with apt-get?"):
            sh("sudo apt-get update")
            sh(f"sudo apt-get install -y {names}")
        else:
            warn(f"Not installed: {names}. Later stages may fail without them")

    find_tools()
    if not uv:
        if confirm("uv not found. Install it to ~/.local/bin?"):
            download(UV_INSTALL, f"{TMP}/uv.sh")
            sh(["sh", f"{TMP}/uv.sh"])
            find_tools()
            if not uv:
                die("uv install failed")
        else:
            warn("uv not installed. The 'env' stage needs it")
    while not conda:
        tool = ask("conda/mamba not found. Install mamba or conda? (empty: skip)", "mamba")
        if not tool:
            warn("conda/mamba not installed. The 'env' stage needs it")
            return
        if tool not in INSTALLERS:
            note("Type mamba or conda")
            continue
        folder = ask(f"Install {tool} to", conda_dir)
        conda_dir = str(Path(folder or conda_dir).expanduser().resolve())
        prefix = Path(conda_dir)
        if not os.access(prefix if prefix.exists() else prefix.parent, os.W_OK):
            owner = ["-o", str(os.getuid()), "-g", str(os.getgid())]
            sh(["sudo", "install", "-d", *owner, conda_dir])
        download(INSTALLERS[tool].format(arch=os.uname().machine), f"{TMP}/{tool}.sh")
        sh(["bash", f"{TMP}/{tool}.sh", "-b", "-u", "-p", conda_dir])
        find_tools()
        if not conda:
            die(f"{tool} install failed")
    if (init := Path(conda).with_name("conda")).is_file():
        result = out([str(init), "init", "bash"])
        log(f"➜ conda init bash\n{result}")
        if "No action taken" not in result:
            warn("conda added to ~/.bashrc. Open a new terminal to use 'conda activate'")


def stage_env() -> None:
    find_tools(need=True)
    if not list_envs().get(env_name):
        create = [conda, "create", "-y", "-n", env_name, "-c", "conda-forge"]
        sh([*create, "python=3.11"])
    require_env()
    pip = [uv, "pip", "install", "--python", env_py]
    sh([*pip, "-r", str(REQUIREMENTS)])
    sh([*pip, *SDK_ARGS])
    freeze = out([uv, "pip", "freeze", "--python", env_py])
    i2rt = re.search(r"^i2rt @ git\+.*@([0-9a-f]{7,40})", freeze, re.M)
    log(f"i2rt commit {i2rt[1][:7] if i2rt else 'unknown (not installed from git)'}")
    log(f"➜ uv pip freeze\n{freeze}")


def stage_can() -> None:
    kver = os.uname().release
    if out("modinfo -F vermagic gs_usb").split(" ")[0] != kver:
        if not confirm(f"gs_usb is missing for kernel {kver}. Build and install it?"):
            warn("gs_usb not installed. The arms cannot connect without it")
            return
        build = f"/lib/modules/{kver}/build"
        if not Path(build).is_dir():
            die(f"Kernel build files missing ({build}). Install linux-headers-{kver}")
        base = kver.split("-")[0]
        if re.fullmatch(r"\d+\.\d+\.0", base):
            base = base[:-2]
        download(f"{KERNEL_SRC_URL}/drivers/net/can/usb/gs_usb.c?h=v{base}", f"{TMP}/gs_usb.c")
        Path(f"{TMP}/Makefile").write_text("obj-m += gs_usb.o\n")
        sh(f"make -C {build} M={TMP} modules")
        sh(f"sudo install -D -m 644 {TMP}/gs_usb.ko /lib/modules/{kver}/updates/gs_usb.ko")
        sh("sudo depmod -a")
    sh("sudo modprobe gs_usb")


def stage_tweaks() -> None:
    if install_file(AUTOSUSPEND_RULES, NO_AUTOSUSPEND):
        sh("sudo udevadm control --reload")
    install_file(AUTOSUSPEND_CONF, "options usbcore autosuspend=-1\n")
    if not EXTLINUX.is_file():
        warn(f"No {EXTLINUX}. Add {AUTOSUSPEND_OPT} to the kernel command line by hand")
        return
    opt = AUTOSUSPEND_OPT
    line = rf"^(\s*APPEND\b(?!.*{re.escape(opt)}).*)$"
    new = re.sub(line, rf"\1 {opt}", EXTLINUX.read_text(), flags=re.M)
    if install_file(EXTLINUX, new):
        warn(f"{AUTOSUSPEND_OPT} added to {EXTLINUX}: reboot to apply it")


def settle(timeout_s: int) -> None:
    out(f"udevadm settle -t {timeout_s}")


def wait_for(check, timeout_s: int):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        settle(1)
        if result := check():
            return result
        time.sleep(0.5)
    return None


def udev_props(dev: Path) -> dict[str, str]:
    lines = out(f"udevadm info -q property -p {dev}").splitlines()
    return dict(line.split("=", 1) for line in lines if "=" in line)


def list_devices(cameras: bool) -> list[tuple[str, str]]:
    found = set()
    if cameras:
        for dev in V4L.glob("video*"):
            p = udev_props(dev)
            ids = (p.get("ID_VENDOR_ID"), p.get("ID_MODEL_ID"))
            if ids == CAM_USB_ID:
                found.add(("D405", p.get("ID_SERIAL_SHORT") or "-"))
    else:
        for net in Path("/sys/class/net").iterdir():
            usb = (net / "device/..").resolve()
            ids = (read(usb / "idVendor"), read(usb / "idProduct"))
            if read(net / "type") == ARPHRD_CAN and ids == CAN_USB_ID:
                found.add((net.name, read(usb / "serial") or "-"))
    return sorted(found)


def yuyv_index(serial: str) -> str:
    def find() -> str:
        for dev in sorted(V4L.glob("video*")):
            if udev_props(dev).get("ID_SERIAL_SHORT") != serial:
                continue
            if "'YUYV'" in out(f"v4l2-ctl -d /dev/{dev.name} --list-formats"):
                return read(dev / "index")
        return ""

    return wait_for(find, 10) or die(f"Camera {serial} has no color stream")


def detect_device(cameras: bool, what: str, skip: str) -> str:
    def new_devices() -> list[tuple[str, str]]:
        return [d for d in list_devices(cameras) if d[1] != skip]

    while True:
        ask(f"Plug in the {what}, then press Enter")
        new = wait_for(new_devices, DETECT_TIMEOUT_S) or []
        if len(new) == 1 and new[0][1] == "-":
            die(f"The {what} ({new[0][0]}) has no USB serial, so no udev rule matches it")
        if len(new) == 1:
            log(f"Found the {what}: {new[0][0]}, serial {new[0][1]}")
            return new[0][1]
        if new:
            note(f"More than one new device ({new}). Leave only the {what} plugged in")
        else:
            note(f"The {what} was not found. Check the USB cable and try again")


def saved_names(cameras: bool) -> list[str]:
    path, defaults = (CAM_RULES, CAM_LINKS) if cameras else (CAN_RULES, CAN_IFACES)
    key = r"SYMLINK\+" if cameras else r'ATTRS\{serial\}=="[^"]*", NAME'
    names = re.findall(key + r'="([^"]+)"', read(path))
    return names if len(names) == 2 else defaults


def ask_name(what: str, default: str, taken: list[str], cameras: bool) -> str:
    while True:
        name = ask(f"Name for the {what}", default)
        if not NAME_RE.fullmatch(name):
            note("Use letters, digits and - _ .")
        elif not cameras and (len(name) > 15 or name == "jetson-can"):
            note("A CAN name has at most 15 characters and is not jetson-can")
        elif name in taken:
            note(f"{name} is already used for the other arm")
        else:
            return name


def detect(cameras: bool) -> None:
    what = "arm camera" if cameras else "arm USB-CAN adapter"
    while found := list_devices(cameras):
        note(f"Still plugged in: {', '.join(f'{n} ({s})' for n, s in found)}")
        ask(f"Unplug ALL {what}s, then press Enter")
    rules, names, serial = "# Written by setup.py detect\n", [], ""
    if not cameras and Path(f"/sys/bus/platform/devices/{MTTCAN}").exists():
        rules += "\n# Jetson built-in CAN controller (not connected to an arm)"
        rules += f"\n{JETSON_CAN_RULE}\n"
    for side, default in zip(["left", "right"], saved_names(cameras), strict=True):
        serial = detect_device(cameras, f"{side.upper()} {what}", serial)
        names.append(name := ask_name(f"{side} {what}", default, names, cameras))
        if cameras:
            index = yuyv_index(serial)
            rule = CAM_RULE.format(serial=serial, index=index, name=name)
            rules += f"\n# YAM {side} arm camera, color stream\n{rule}\n"
        else:
            rule = CAN_RULE.format(serial=serial, name=name, id=CAN_USB_ID)
            rules += f"\n# YAM {side} arm adapter\n{rule}\n"
    if install_file(CAM_RULES if cameras else CAN_RULES, rules):
        subsystem, action = ("video4linux", "change") if cameras else ("net", "add")
        sh("sudo udevadm control --reload")
        match = f"--subsystem-match={subsystem} --action={action}"
        sh(f"sudo udevadm trigger {match}")
        settle(5)
    for side, name in zip(["left", "right"], names, strict=True):
        while not Path(f"/dev/{name}" if cameras else f"/sys/class/net/{name}").exists():
            ask(f"{name} does not exist yet. Replug the {side} {what}, then press Enter")
            settle(5)


def stage_detect() -> None:
    if confirm(f"Name the arm USB-CAN adapters ({' '.join(saved_names(False))})?"):
        detect(cameras=False)
    links = " ".join(f"/dev/{n}" for n in saved_names(True))
    if confirm(f"Name the arm cameras ({links})?"):
        detect(cameras=True)


def stage_service() -> None:
    require_env()
    ifaces = saved_names(False)
    devs = [f"sys-subsystem-net-devices-{out(f'systemd-escape {i}')}.device" for i in ifaces]
    ip = shutil.which("ip") or "/usr/sbin/ip"
    pre = "".join(
        f"ExecStartPre=-{ip} link set {i} down\n"
        f"ExecStartPre={ip} link set {i} up type can bitrate {CAN_BITRATE}\n"
        for i in ifaces
    )
    after = "".join(f" {d}" for d in devs)
    src = REPO_DIR / "src"
    unit = UNIT.format(after=after, binds=" ".join(devs), src=src, pre=pre, python=env_py)
    changed = install_file(UNIT_DIR / f"{env_name}.service", unit)
    if changed:
        sh("sudo systemctl daemon-reload")
    for iface in ifaces:
        if not Path(f"/sys/class/net/{iface}").exists():
            warn(f"{iface} not found, the service waits for it. Run './setup.py detect'")
    if changed or out(f"systemctl is-active {env_name}") != "active":
        start_service()


def start_service() -> None:
    name = env_name
    if not confirm(f"Run {name}.service now?"):
        log(f"Service not started. Start it later: sudo systemctl enable --now {name}")
        return
    ifaces = saved_names(False)
    for unit in sorted(UNIT_DIR.glob("*.service")):
        other = unit.stem
        if other == name or not any(f"link set {i} " in read(unit) for i in ifaces):
            continue
        enabled = out(f"systemctl is-enabled {other}") == "enabled"
        if not enabled and out(f"systemctl is-active {other}") != "active":
            continue
        if confirm(f"Service {other} also drives the arms. Stop and disable it first?"):
            sh(f"sudo systemctl disable --now {other}")
        else:
            warn(f"{other} and {name} both drive the arms: do not run them together")
    sh(f"sudo systemctl reenable {name}")
    out(f"sudo systemctl restart {name}")
    if out(f"systemctl is-active {name}") != "active":
        warn(f"Service {name} did not start. See: journalctl -u {name}")


STAGES = {
    "system": (stage_system, "System: Check and install system packages"),
    "env": (stage_env, "Env: Set up the Python env and libraries"),
    "can": (stage_can, "CAN: Build and load the CAN kernel module"),
    "tweaks": (stage_tweaks, "Tweaks: Turn off USB autosuspend"),
    "detect": (stage_detect, "Detect: Name arm CAN adapters and cameras"),
    "service": (stage_service, "Service: Install the systemd service"),
}


def parse_args() -> tuple[list[str], str]:
    parser = argparse.ArgumentParser(
        usage="./setup.py [STAGE...] | env NAME | service NAME",
        description=HELP,
        epilog="Full output goes to install.log.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("words", nargs="*", help=argparse.SUPPRESS)
    stages, name = parser.parse_args().words, DEFAULT_ENV_NAME
    if len(stages) == 2 and stages[0] in ("env", "service") and stages[1] not in STAGES:
        stages, name = stages[:1], stages[1]
        if not NAME_RE.fullmatch(name):
            parser.error(f"invalid env name '{name}': use letters, digits and - _ .")
    for stage in stages:
        if stage not in STAGES and stage != "all":
            parser.error(f"unknown stage '{stage}'")
    wanted = set(stages) | (set(ALL_STAGES) if not stages or "all" in stages else set())
    if "detect" in wanted:
        wanted.add("service")
    return [s for s in STAGES if s in wanted], name


def run_stage(line: str, fn) -> bool:
    global stage_line
    log(f"\n{line}")
    stage_line = line
    pending.clear()
    stop = threading.Event()
    spinner = threading.Thread(target=spin, args=(stop,), daemon=True)
    spinner.start()
    error = ""
    try:
        fn()
    except Fail as e:
        error = str(e)
    except KeyboardInterrupt:
        error = "Stopped by Ctrl+C"
    except Exception:
        log(traceback.format_exc())
        error = "Stopped by an error, see the log"
    stop.set()
    spinner.join()
    if error:
        log(f"✘ {error}")
        show(f"{RED}✘{RESET} {line}\n  {RED}{error}{RESET}")
    else:
        show(f"{GREEN}✔{RESET} {line}")
    return not error


def main() -> int:
    global log_file, env_name
    order, env_name = parse_args()
    if os.geteuid() == 0:
        sys.exit("Run as a normal user: the script calls sudo where it needs root")
    log_file = open(LOG, "a", buffering=1)
    no_sudo = subprocess.run("sudo -n true".split(), capture_output=True)
    if order != ["env"] and no_sudo.returncode:
        show(f"{YELLOW}sudo password needed for system changes{RESET}")
        if subprocess.run(["sudo", "-v"]).returncode:
            sys.exit("No root access")
    stages = [
        (f"Stage [{i}/{len(order)}]. {STAGES[s][1]}", STAGES[s][0]) for i, s in enumerate(order, 1)
    ]
    ok = all(run_stage(line, fn) for line, fn in stages)
    show(f"Log: {LOG}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
