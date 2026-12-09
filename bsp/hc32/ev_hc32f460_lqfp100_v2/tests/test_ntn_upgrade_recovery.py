#!/usr/bin/env python3
"""Host fault-injection regression tests for ntn_upgrade sector verify/repair & ROM error mapping."""
import os
import subprocess
import sys
import tempfile

BSP_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
APP_DIR = os.path.join(BSP_DIR, "applications")
TEST_C = os.path.join(BSP_DIR, "tests", "test_ntn_upgrade_recovery.c")


def main():
    with tempfile.TemporaryDirectory() as tmpdir:
        exe = os.path.join(tmpdir, "test_ntn_upgrade_recovery.exe")
        compile_res = subprocess.run(
            ["gcc", "-O2", "-Wall", "-Wextra", "-Werror", f"-I{APP_DIR}", TEST_C, "-o", exe],
            capture_output=True, text=True
        )
        if compile_res.returncode != 0:
            print(compile_res.stdout)
            print(compile_res.stderr, file=sys.stderr)
            raise SystemExit(compile_res.returncode)

        run_res = subprocess.run([exe], capture_output=True, text=True)
        print(run_res.stdout.strip())
        if run_res.returncode != 0:
            print(run_res.stderr, file=sys.stderr)
            raise SystemExit(run_res.returncode)


if __name__ == "__main__":
    main()
