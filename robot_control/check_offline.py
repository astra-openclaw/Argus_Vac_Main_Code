"""Run the maintained offline checks without opening a motor or serial port.

Usage: python robot_control/check_offline.py
Requires Python, Node.js and a C++ compiler on PATH. Board compilation is a
separate Arduino CLI task because it needs the installed board toolchain.
"""

from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parent
PYTHON = ROOT / "argus_avoidance"
ESP32 = ROOT / "firmware" / "esp32_wifi_controlcam_auto"
MEGA = ROOT / "firmware" / "mega"


def run(command, directory):
    print(f"\nChecking {directory.name}: {' '.join(map(str, command))}", flush=True)
    subprocess.run(command, cwd=directory, check=True)


def main():
    node = shutil.which("node")
    compiler = shutil.which("g++")
    if not node or not compiler:
        print("Install Node.js and a C++ compiler (g++) to run every offline check.",
              file=sys.stderr)
        return 2

    try:
        run([sys.executable, "-B", "-m", "unittest", "discover", "-s", "tests", "-v"], PYTHON)
        run([node, str(ESP32 / "tests" / "browser_check.js")], ESP32)
        run([node, str(PYTHON / "tests" / "controller33_check.js")], PYTHON)
        with tempfile.TemporaryDirectory(prefix="argus-check-") as folder:
            binary = Path(folder) / ("host_check.exe" if sys.platform == "win32" else "host_check")
            run([compiler, "-std=c++17", "-I", str(ESP32 / "tests" / "stubs"),
                 str(ESP32 / "tests" / "host_check.cpp"), "-o", str(binary)], ESP32)
            run([str(binary)], ESP32)
            run([compiler, "-std=c++17", "-I", str(MEGA / "tests" / "stubs"),
                 str(MEGA / "tests" / "host_check.cpp"), "-o", str(binary)], MEGA)
            run([str(binary)], MEGA)
            run([compiler, "-std=c++17", "-I", str(MEGA / "tests" / "stubs"),
                 str(MEGA / "tests" / "ramp_check.cpp"), "-o", str(binary)], MEGA)
            run([str(binary)], MEGA)
            run([compiler, "-std=c++17", str(MEGA / "ArgusMega33" / "tests" / "host_check.cpp"),
                 "-o", str(binary)], MEGA)
            run([str(binary)], MEGA)
    except subprocess.CalledProcessError as error:
        print(f"Offline check failed with exit code {error.returncode}.", file=sys.stderr)
        return error.returncode
    print("\nAll available offline checks passed. No hardware was contacted.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
