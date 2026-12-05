"""Check Go1 driver imports without starting ROS 2 or opening a socket."""

import argparse
import importlib
from platform import libc_ver, machine, system
import sys


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native-sdk", action="store_true", help="also load Unitree robot_interface")
    args = parser.parse_args(argv)
    libc, libc_version = libc_ver()
    print(f"{system()} {machine()}, Python {sys.version.split()[0]}", flush=True)
    if libc:
        print(f"{libc} {libc_version}", flush=True)

    checks = [
        "rclpy",
        "geometry_msgs.msg",
        "sensor_msgs.msg",
        "trajectory_msgs.msg",
        "go1_driver.node",
        "ucl.unitree_safety",
    ]
    if args.native_sdk:
        checks.append("robot_interface")

    errors = 0
    for name in checks:
        try:
            importlib.import_module(name)
        except (ImportError, OSError) as exc:
            print(f"ERROR {name}: {exc}", file=sys.stderr, flush=True)
            errors += 1
        else:
            print(f"OK {name}", flush=True)
    return int(errors > 0)


if __name__ == "__main__":
    raise SystemExit(main())
