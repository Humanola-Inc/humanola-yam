from __future__ import annotations

import ast
import json
import os
import subprocess
import sys
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from typing import TypeVar

PING_TIMEOUT_S = 60

T = TypeVar("T")


def ip_link(channel: str) -> dict | None:
    res = subprocess.run(
        ["ip", "-j", "-d", "link", "show", channel], check=False, capture_output=True, text=True
    )
    return json.loads(res.stdout)[0] if res.returncode == 0 else None


def check_can(channel: str, motors: list[int]) -> str | None:
    link = ip_link(channel)
    if link is None:
        return f"{channel}: CAN interface not found"
    if "UP" not in link["flags"]:
        sudo = [] if os.geteuid() == 0 else ["sudo"]
        up = ["ip", "link", "set", channel, "up", "type", "can", "bitrate", "1000000"]
        res = subprocess.run(sudo + up, check=False, capture_output=True, text=True)
        if res.returncode != 0:
            return f"{channel}: cannot bring up: {res.stderr.strip()}"
        link = ip_link(channel)
    state = link.get("linkinfo", {}).get("info_data", {}).get("state")
    if link["operstate"] != "UP" or state != "ERROR-ACTIVE":
        return f"{channel}: operstate={link['operstate']} state={state}, check power and cable"
    try:
        res = subprocess.run(
            [sys.executable, "-m", "i2rt.motor_config_tool.ping_motors", "--channel", channel],
            check=False,
            capture_output=True,
            text=True,
            timeout=PING_TIMEOUT_S,
        )
    except subprocess.TimeoutExpired:
        return f"{channel}: ping_motors timed out after {PING_TIMEOUT_S} s"
    lines = [ln for ln in res.stdout.splitlines() if ln.startswith("online motors:")]
    online = ast.literal_eval(lines[-1].split(":", 1)[1].strip()) if lines else []
    missing = [m for m in motors if m not in online]
    if missing:
        return f"{channel}: motors {missing} do not answer\n{res.stdout}{res.stderr}"
    return None


def exit_on_errors(errors: list[str | None]) -> None:
    errors = [e for e in errors if e]
    for e in errors:
        print(f"preflight: {e}", file=sys.stderr)
    if errors:
        sys.exit(1)


def start_arms(makers: dict[str, Callable[[], T]], pool: ThreadPoolExecutor) -> dict[str, T]:
    futures = {side: pool.submit(make) for side, make in makers.items()}
    failed = {side: f.exception() for side, f in futures.items() if f.exception()}
    arms = {side: f.result() for side, f in futures.items() if side not in failed}
    if failed:
        for side, e in failed.items():
            print(f"start: {side} arm: {e}", file=sys.stderr)
        list(pool.map(lambda arm: arm.close(), arms.values()))
        sys.exit(1)
    return arms
