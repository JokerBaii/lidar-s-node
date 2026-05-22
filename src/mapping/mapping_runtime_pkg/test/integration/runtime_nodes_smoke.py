#!/usr/bin/env python3

import subprocess
import sys
import time
from pathlib import Path


def _drain_output(process: subprocess.Popen[str]) -> str:
    if process.stdout is None:
        return ""
    try:
        return process.stdout.read()
    except Exception:
        return ""


def smoke_node(executable: str, params_file: str) -> None:
    command = [
        executable,
        "--ros-args",
        "--params-file",
        params_file,
    ]
    process = subprocess.Popen(
        command,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    try:
        time.sleep(1.5)
        if process.poll() is not None:
            output = _drain_output(process)
            raise RuntimeError(
                f"{Path(executable).name} exited early with code {process.returncode}\n{output}"
            )
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5.0)


def main() -> int:
    arguments = sys.argv[1:]
    if len(arguments) == 0 or len(arguments) % 2 != 0:
        raise SystemExit(
            "usage: runtime_nodes_smoke.py <node-executable> <params-file> ..."
        )

    for index in range(0, len(arguments), 2):
        smoke_node(arguments[index], arguments[index + 1])

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
