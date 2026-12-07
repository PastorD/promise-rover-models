"""Describe the machine a benchmark ran on: CPU, GPU, GPU memory, RAM, OS and software versions.

Works on Linux, Windows and macOS without root. Every probe is optional: a
missing tool (``nvidia-smi``, ``lspci``) leaves its fields empty instead of
failing. GPU data comes from Warp (what the simulation actually uses), with
``nvidia-smi`` adding driver, clocks and power limit when it is available.
"""

from __future__ import annotations

import json
import os
import platform
import shutil
import subprocess
import sys
from pathlib import Path


def _run(cmd: list[str], timeout: float = 10.0) -> str:
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    except (OSError, subprocess.SubprocessError):
        return ""
    return out.stdout.strip() if out.returncode == 0 else ""


def _read(path: str) -> str:
    try:
        return Path(path).read_text().strip()
    except OSError:
        return ""


def cpu_info() -> dict:
    import psutil  # noqa: PLC0415

    name = ""
    system = platform.system()
    if system == "Linux":
        for line in _read("/proc/cpuinfo").splitlines():
            if line.startswith("model name"):
                name = line.split(":", 1)[1].strip()
                break
    elif system == "Darwin":
        name = _run(["sysctl", "-n", "machdep.cpu.brand_string"])
    elif system == "Windows":
        name = _run(
            ["powershell", "-NoProfile", "-Command", "(Get-CimInstance Win32_Processor | Select-Object -First 1).Name"]
        )
    freq = psutil.cpu_freq()
    return {
        "name": name or platform.processor() or platform.machine(),
        "architecture": platform.machine(),
        "physical_cores": psutil.cpu_count(logical=False),
        "logical_cores": psutil.cpu_count(logical=True),
        "max_mhz": round(freq.max) if freq and freq.max else None,
        "governor": _read("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor") or None,
    }


def memory_info() -> dict:
    import psutil  # noqa: PLC0415

    vm = psutil.virtual_memory()
    return {
        "total_GB": round(vm.total / 2**30, 1),
        "available_GB": round(vm.available / 2**30, 1),
        "swap_GB": round(psutil.swap_memory().total / 2**30, 1),
    }


def _nvidia_smi() -> list[dict]:
    if not shutil.which("nvidia-smi"):
        return []
    fields = "index,name,memory.total,driver_version,clocks.max.sm,power.limit,pci.bus_id"
    out = _run(["nvidia-smi", f"--query-gpu={fields}", "--format=csv,noheader,nounits"])
    gpus = []
    for line in out.splitlines():
        parts = [p.strip() for p in line.split(",")]
        if len(parts) != 7:
            continue

        def num(v):
            try:
                return float(v)
            except ValueError:
                return None

        gpus.append(
            {
                "index": int(parts[0]),
                "name": parts[1],
                "memory_GB": round(num(parts[2]) / 1024, 2) if num(parts[2]) else None,
                "driver": parts[3],
                "max_sm_clock_MHz": num(parts[4]),
                "power_limit_W": num(parts[5]),
                "pci_bus_id": parts[6],
            }
        )
    return gpus


def _pci_display_devices() -> list[str]:
    """Display adapters seen on the PCI bus, even when no driver is loaded (Linux only)."""
    out = _run(["lspci"])
    return [ln.split(": ", 1)[1] for ln in out.splitlines() if any(k in ln for k in ("VGA", "3D controller", "Display"))]


def gpu_info() -> dict:
    """GPUs Warp can use, plus a diagnosis when an NVIDIA GPU is present but unusable."""
    import warp as wp  # noqa: PLC0415

    wp.config.quiet = True
    wp.init()
    smi = {g["pci_bus_id"].lower()[-12:]: g for g in _nvidia_smi()}
    devices = []
    for d in wp.get_cuda_devices():
        entry = {
            "name": d.name,
            "alias": d.alias,
            "compute_capability": f"{d.arch // 10}.{d.arch % 10}",
            "sm_count": getattr(d, "sm_count", None),
            "memory_GB": round(d.total_memory / 2**30, 2),
            "free_memory_GB": round(d.free_memory / 2**30, 2),
        }
        pci = (getattr(d, "pci_bus_id", "") or "").lower()[-12:]
        if pci in smi:
            entry.update({k: v for k, v in smi[pci].items() if k in ("driver", "max_sm_clock_MHz", "power_limit_W")})
        devices.append(entry)
    driver = wp.get_cuda_driver_version()
    info = {
        "cuda_available": bool(devices),
        "devices": devices,
        "cuda_driver_api": ".".join(map(str, driver)) if isinstance(driver, tuple) else driver,
        "cuda_toolkit": ".".join(map(str, wp.get_cuda_toolkit_version())),
        "pci_display_devices": _pci_display_devices(),
    }
    if not devices:
        nvidia_on_bus = any("NVIDIA" in d for d in info["pci_display_devices"])
        info["problem"] = (
            "An NVIDIA GPU is on the PCI bus but CUDA is unavailable: the NVIDIA driver is not loaded "
            "(often a kernel update without the matching driver module). Benchmarks fall back to CPU."
            if nvidia_on_bus
            else "No CUDA GPU found. Benchmarks that need a GPU are skipped; rigid-ground runs use the CPU."
        )
    return info


def power_info() -> dict:
    """Laptop power state; GPU and CPU clocks drop on battery, so results depend on it."""
    import psutil  # noqa: PLC0415

    battery = psutil.sensors_battery() if hasattr(psutil, "sensors_battery") else None
    return {
        "on_battery": None if battery is None else not battery.power_plugged,
        "battery_percent": None if battery is None else round(battery.percent),
        "platform_profile": _read("/sys/firmware/acpi/platform_profile") or None,
    }


def software_info() -> dict:
    from importlib.metadata import PackageNotFoundError, version  # noqa: PLC0415

    versions = {}
    for pkg in ("newton", "warp-lang", "mujoco", "mujoco-warp", "numpy"):
        try:
            versions[pkg] = version(pkg)
        except PackageNotFoundError:
            versions[pkg] = None
    return {"python": platform.python_version(), **versions}


def system_info() -> dict:
    vendor = _read("/sys/class/dmi/id/sys_vendor")
    product = _read("/sys/class/dmi/id/product_name")
    os_name = platform.platform()
    pretty = next(
        (ln.split("=", 1)[1].strip('"') for ln in _read("/etc/os-release").splitlines() if ln.startswith("PRETTY_NAME=")),
        "",
    )
    return {
        "hostname": platform.node(),
        "machine": " ".join(p for p in (vendor, product) if p) or None,
        "os": pretty or os_name,
        "kernel": platform.release(),
        "cpu": cpu_info(),
        "memory": memory_info(),
        "gpu": gpu_info(),
        "power": power_info(),
        "software": software_info(),
        "env": {k: os.environ[k] for k in ("CUDA_VISIBLE_DEVICES",) if k in os.environ},
    }


if __name__ == "__main__":
    print(json.dumps(system_info(), indent=2))
    sys.exit(0)
