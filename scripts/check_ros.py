"""Build and test the X2 package in a fresh colcon workspace under build/."""
import argparse
from importlib.metadata import version
import os
from pathlib import Path
import platform
import re
import secrets
import shlex
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build"
PACKAGE = "nav_goal_ros"


def gtest_cases(path):
    """Validate the individual gtest cases as well as aggregate counts."""
    root = ET.parse(path).getroot()
    cases = root.findall("./testsuite/testcase")
    if (not cases or int(root.get("tests", "-1")) != len(cases)
            or any(int(root.get(k, "0")) for k in ("errors", "failures", "disabled", "skipped"))):
        raise ValueError(f"missing or unsuccessful tests in {path.name}")
    for case in cases:
        if (case.get("status") != "run" or case.get("result") != "completed"
                or any(case.find(k) is not None for k in ("failure", "error", "skipped"))):
            raise ValueError(f"unsuccessful test: {case.get('name')}")
    return [f"{case.get('classname')}.{case.get('name')}" for case in cases]


def check(log):
    if os.getenv("ROS_VERSION") != "2" or not os.getenv("ROS_DISTRO"):
        raise ValueError("source a ROS 2 installation first, e.g. source /opt/ros/humble/setup.bash")
    work = Path(tempfile.mkdtemp(prefix="ros2-", dir=BUILD)).relative_to(ROOT)
    build = work / "build"
    # Keep DDS ports below the usual Linux ephemeral range, away from domain 0.
    env = dict(os.environ, MAKEFLAGS="-j2", CMAKE_BUILD_PARALLEL_LEVEL="2",
               ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID=str(20 + secrets.randbelow(80)))
    for key in ("GTEST_FILTER", "GTEST_TOTAL_SHARDS", "GTEST_SHARD_INDEX", "GTEST_REPEAT"):
        env.pop(key, None)
    log(f"ROS 2 {env['ROS_DISTRO']} on {platform.system()} {platform.machine()}, "
        f"Python {platform.python_version()}, colcon-core {version('colcon-core')}")
    log(f"ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID={env['ROS_DOMAIN_ID']} "
        "MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2")

    def run(command):
        log("$ " + shlex.join(command))
        result = subprocess.run(command, cwd=ROOT, env=env, text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        log(result.stdout.rstrip().replace(str(ROOT) + "/", ""))
        log(f"exit={result.returncode}")
        return result

    def colcon(*args):
        return run(["colcon", "--log-base", str(work / "log"), *args])

    options = ["--base-paths", "ros2", "--packages-select", PACKAGE, "--executor", "sequential",
               "--build-base", str(build), "--install-base", str(work / "install")]
    colcon("build", *options, "--cmake-args", "-DBUILD_TESTING=ON",
           "-DCMAKE_BUILD_TYPE=Release").check_returncode()
    test = colcon("test", *options, "--return-code-on-test-failure")
    results = colcon("test-result", "--verbose", "--all", "--test-result-base", str(build))
    test.check_returncode()
    results.check_returncode()
    if not re.search(r"^Summary: [1-9]\d* tests?, 0 errors?, 0 failures?, 0 skipped\s*$",
                     results.stdout, re.M):
        raise ValueError("missing, skipped or unsuccessful colcon tests")
    cases = gtest_cases(ROOT / build / PACKAGE / "test_results" / PACKAGE / "adapter_test.gtest.xml")
    required = {"ValleyC", "StaleBodyScanCanBeCorrected", "MaskedBodyHeadingStops",
                "SimulationTimeNanoseconds"}
    if missing := required - {name.rsplit(".", 1)[-1] for name in cases}:
        raise ValueError(f"missing adapter tests: {sorted(missing)}")
    log(f"PASS adapter_test ({len(cases)} gtest cases): " + ", ".join(cases))
    # Build-tree tests alone cannot detect missing dependencies after install.
    run(["bash", "-c", 'source "$1" && exec "$2"', "smoke",
         str(work / "install/local_setup.bash"),
         str(work / f"install/{PACKAGE}/lib/{PACKAGE}/flat_scan.py")]).check_returncode()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="also save a text report under build/")
    args = parser.parse_args()
    BUILD.mkdir(exist_ok=True)
    if args.output and not args.output.resolve().is_relative_to(BUILD):
        parser.error("report path must stay inside the repository's build/ directory")
    lines = []

    def log(line):
        print(line, flush=True)
        lines.append(line)

    try:
        check(log)
    except (OSError, subprocess.CalledProcessError, ValueError, ET.ParseError, ImportError) as exc:
        log(f"FAIL {exc}")
        return 1
    finally:
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
