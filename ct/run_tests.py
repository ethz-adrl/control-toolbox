#!/usr/bin/env python3
"""Run CTest unit test executables and emit GTest XML reports."""

import os
import subprocess
import sys


def main(argv=None):
    """Execute listed unit test binaries inside the given working directory."""
    args = sys.argv[1:] if argv is None else argv
    if not args:
        print("Usage: run_tests.py <working_dir> <test_binary>...", file=sys.stderr)
        return 2

    working_dir = args[0]
    tests = args[1:]
    print(f"Working directory: {working_dir}")
    print("Running tests:", tests)

    test_dir = os.path.join(working_dir, "test_results")
    os.makedirs(test_dir, exist_ok=True)

    for entry in os.listdir(test_dir):
        file_path = os.path.join(test_dir, entry)
        try:
            if os.path.isfile(file_path):
                os.unlink(file_path)
        except OSError as err:
            print(err, file=sys.stderr)

    commands = []
    for cmd in tests:
        binary_path = os.path.join(".", cmd)
        xml_dir = f"{working_dir}/test_results/"
        test_cmd = f"{binary_path} --gtest_output=xml:{xml_dir}"
        print("Running:", test_cmd)
        rc = subprocess.call(test_cmd, cwd=working_dir, shell=True)
        if rc != 0:
            return 1
        commands.insert(0, test_cmd)

    print("Ran the following commands:")
    for cmd in commands:
        print("--", cmd)
    return 0


if __name__ == "__main__":
    sys.exit(main())
