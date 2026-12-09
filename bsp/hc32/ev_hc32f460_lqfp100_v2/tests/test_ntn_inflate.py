#!/usr/bin/env python3
"""Host regression tests for ntn_upgrade_inflate cross-frame boundary safety."""
import os
import random
import subprocess
import sys
import tempfile
import zlib

BSP_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
APP_DIR = os.path.join(BSP_DIR, "applications")
TEST_C = os.path.join(BSP_DIR, "tests", "test_ntn_inflate.c")
INFLATE_C = os.path.join(APP_DIR, "ntn_upgrade_inflate.c")


def raw_deflate(data: bytes) -> bytes:
    c = zlib.compressobj(level=9, wbits=-15)
    return c.compress(data) + c.flush()


def stored_block(data: bytes, final: bool = False) -> bytes:
    out = bytearray()
    n = len(data)
    out.append(1 if final else 0)
    out.extend(n.to_bytes(2, "little"))
    out.extend((n ^ 0xFFFF).to_bytes(2, "little"))
    out.extend(data)
    return bytes(out)


def run_case(exe: str, tmpdir: str, name: str, stream: bytes, expected: bytes, chunks):
    in_path = os.path.join(tmpdir, "in.bin")
    out_path = os.path.join(tmpdir, "out.bin")
    with open(in_path, "wb") as f:
        f.write(stream)
    for csz in chunks:
        if os.path.exists(out_path):
            os.remove(out_path)
        res = subprocess.run(
            [exe, str(csz), str(len(expected)), in_path, out_path],
            capture_output=True, text=True
        )
        if res.returncode != 0:
            raise AssertionError(f"{name} chunk={csz} failed rc={res.returncode} stderr={res.stderr}")
        with open(out_path, "rb") as f:
            got = f.read()
        if got != expected:
            raise AssertionError(f"{name} chunk={csz} output mismatch")


def main():
    with tempfile.TemporaryDirectory() as tmpdir:
        exe = os.path.join(tmpdir, "test_ntn_inflate.exe")
        compile_res = subprocess.run(
            ["gcc", "-O2", "-Wall", "-Wextra", "-Werror", f"-I{APP_DIR}", TEST_C, INFLATE_C, "-o", exe],
            capture_output=True, text=True
        )
        if compile_res.returncode != 0:
            print(compile_res.stdout)
            print(compile_res.stderr, file=sys.stderr)
            raise SystemExit(compile_res.returncode)

        # 1. Employee 1 exact repro: 1,001B non-final stored block + 160 KiB 'Z' dynamic block
        prefix = b"\x55" * 1001
        tail = b"Z" * (160 * 1024)
        stream_repro = stored_block(prefix, final=False) + raw_deflate(tail)
        run_case(exe, tmpdir, "repro_1001_160k", stream_repro, prefix + tail, [1, 7, 1020, 1024, 0])

        # 2. 28 shifted 1,020-byte frame boundary tests moving dynamic Huffman table across split
        for shift in range(28):
            p = b"\x55" * (995 + shift)
            t = (b"A" * 4096) + (b"B" * 4096) + (b"\x00\xff" * 4096) + (b"Z" * 8192)
            s = stored_block(p, final=False) + raw_deflate(t)
            run_case(exe, tmpdir, f"shift_{shift}", s, p + t, [1020, 1024])

        # 3. 45 diverse streams (stored, fixed, dynamic rep 16/17/18, mixed) across 1/7/1020/1024/full
        rng = random.Random(20261209)
        for i in range(45):
            kind = i % 5
            if kind == 0:
                raw = b"\x00" * (1024 + i * 313)
            elif kind == 1:
                raw = bytes((j * 17 + i) & 0xFF for j in range(2048 + i * 257))
            elif kind == 2:
                raw = rng.randbytes(1500 + i * 199)
            elif kind == 3:
                raw = (b"\xaa" * 500 + rng.randbytes(256) + b"\x00" * 1200) * 3
            else:
                raw = b"".join(bytes([b]) * (30 + (b % 7) * 20) for b in range(256))
            s = stored_block(raw[:300], False) + raw_deflate(raw[300:]) if (i % 3 == 0 and len(raw) > 300) else raw_deflate(raw)
            run_case(exe, tmpdir, f"corpus_{i}", s, raw, [1, 7, 1020, 1024, 0])

        print("PASS: test_ntn_inflate (repro + 28 shifted 1020B + 45 corpus streams)")


if __name__ == "__main__":
    main()
