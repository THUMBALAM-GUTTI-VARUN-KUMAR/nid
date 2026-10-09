"""Environment and System Inspection Script for NIDAR AirMouse Visual SLAM.

Checks OS, CPU, RAM, GPU, Python environment, OpenCV capabilities,
and WSL/ROS 2 availability on low-end hardware.
"""

import os
import platform
import sys
import subprocess
from typing import Dict, Any


def get_ram_info() -> Dict[str, Any]:
    """Inspect system RAM on Windows or Linux."""
    ram_info = {"total_gb": None, "available_gb": None}
    try:
        if platform.system() == "Windows":
            output = subprocess.check_output(
                ["powershell", "-NoProfile", "-Command",
                 "Get-CimInstance Win32_OperatingSystem | Select-Object TotalVisibleMemorySize, FreePhysicalMemory | ConvertTo-Json"],
                text=True, timeout=5
            )
            import json
            data = json.loads(output)
            ram_info["total_gb"] = round(data["TotalVisibleMemorySize"] / (1024 * 1024), 2)
            ram_info["available_gb"] = round(data["FreePhysicalMemory"] / (1024 * 1024), 2)
        else:
            with open("/proc/meminfo", "r") as f:
                lines = f.readlines()
            for line in lines:
                if "MemTotal" in line:
                    ram_info["total_gb"] = round(int(line.split()[1]) / (1024 * 1024), 2)
                elif "MemAvailable" in line:
                    ram_info["available_gb"] = round(int(line.split()[1]) / (1024 * 1024), 2)
    except Exception as e:
        ram_info["error"] = str(e)
    return ram_info


def get_gpu_info() -> Dict[str, Any]:
    """Inspect GPU adapter."""
    gpu_info = {"name": "Unknown", "is_dedicated": False}
    try:
        if platform.system() == "Windows":
            output = subprocess.check_output(
                ["powershell", "-NoProfile", "-Command",
                 "Get-CimInstance Win32_VideoController | Select-Object -ExpandProperty Name"],
                text=True, timeout=5
            ).strip()
            gpu_info["name"] = output.replace("\r", "").replace("\n", ", ")
            gpu_info["is_dedicated"] = any(k in output.lower() for k in ["nvidia", "radeon", "geforce", "rtx", "gtx"])
    except Exception as e:
        gpu_info["error"] = str(e)
    return gpu_info


def inspect() -> None:
    print("=" * 65)
    print("      NIDAR AirMouse - Environment & Hardware Inspection")
    print("=" * 65)

    print(f"OS: {platform.system()} {platform.release()} (Architecture: {platform.machine()})")
    print(f"Python: {sys.version.split()[0]} ({platform.architecture()[0]})")

    ram = get_ram_info()
    if ram.get("total_gb"):
        print(f"RAM: Total {ram['total_gb']} GB | Available: {ram.get('available_gb', 'N/A')} GB")
    else:
        print(f"RAM: {ram}")

    gpu = get_gpu_info()
    print(f"GPU: {gpu.get('name', 'None detected')} (Dedicated: {gpu.get('is_dedicated', False)})")

    # Check Git
    try:
        git_ver = subprocess.check_output(["git", "--version"], text=True, timeout=3).strip()
        print(f"Git: {git_ver}")
    except Exception:
        print("Git: Not found or not in PATH")

    # Check OpenCV
    try:
        import cv2
        print(f"OpenCV: Version {cv2.__version__} (Build info GUI: {'Available' if hasattr(cv2, 'imshow') else 'Headless'})")
    except ImportError:
        print("OpenCV: NOT installed")

    # Check NumPy
    try:
        import numpy as np
        print(f"NumPy: Version {np.__version__}")
    except ImportError:
        print("NumPy: NOT installed")

    # Check PyYAML
    try:
        import yaml
        print(f"PyYAML: Version {yaml.__version__}")
    except ImportError:
        print("PyYAML: NOT installed")

    # Check WSL and ROS 2
    if platform.system() == "Windows":
        try:
            wsl_out = subprocess.check_output(["wsl", "--list", "--verbose"], text=True, timeout=5)
            print("WSL Distributions detected:\n" + "\n".join(["  " + line for line in wsl_out.splitlines() if line.strip()]))
        except Exception:
            print("WSL: Not configured or unavailable")

    print("=" * 65)
    print("Recommendation:")
    print("  - Hardware profile: Resource-constrained (Integrated GPU, ~8 GB RAM).")
    print("  - Execution strategy: CPU-optimized classical computer vision (KLT / ORB).")
    print("  - Target frame size: 640x360 for high FPS on CPU.")
    print("  - ROS 2: Install in WSL2 Ubuntu 24.04 (Jazzy Jalisco) during Phase 4.")
    print("=" * 65)


if __name__ == "__main__":
    inspect()
