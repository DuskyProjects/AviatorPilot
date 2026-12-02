#!/usr/bin/env python3
"""Build AviatorPilot's standalone static aarch64 ELF installer for comma 3/3X/4 (AGNOS).

Produces a ~3 KB zero-dependency aarch64 Linux ELF binary that invokes:
  execve("/bin/bash", ["/bin/bash", "-c", <tools/installer/install.sh>], envp)
and exits 127 on execve failure. Run on an aarch64 Linux host (e.g. comma device) with clang/ld.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import subprocess
import tempfile

ASM_TEMPLATE = """\
.section .text
.global _start
.p2align 2
_start:
  ldr x3, [sp]
  add x2, sp, #16
  add x2, x2, x3, lsl #3
  sub sp, sp, #32
  adr x0, .Lbash
  adr x3, .Lflag
  adr x4, .Lscript
  stp x0, x3, [sp]
  stp x4, xzr, [sp, #16]
  mov x1, sp
  mov x8, #221
  svc #0
  mov x0, #127
  mov x8, #93
  svc #0

.Lbash:
  .asciz "/bin/bash"
.Lflag:
  .asciz "-c"
.Lscript:
  {script_bytes}
  .byte 0
"""


def build_installer(script_path: Path, out_path: Path) -> None:
  raw = script_path.read_bytes().replace(b"\r\n", b"\n")
  if b"\x00" in raw:
    raise ValueError("Installer script must not contain NUL bytes")
  lines = []
  for i in range(0, len(raw), 16):
    chunk = raw[i:i + 16]
    lines.append(".byte " + ", ".join(str(b) for b in chunk))
  asm_src = ASM_TEMPLATE.format(script_bytes="\n  ".join(lines))

  with tempfile.TemporaryDirectory() as tmp:
    asm_file = Path(tmp) / "installer.S"
    obj_file = Path(tmp) / "installer.o"
    asm_file.write_text(asm_src, encoding="utf-8")
    subprocess.check_call(["clang", "-c", "-x", "assembler", str(asm_file), "-o", str(obj_file)])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    subprocess.check_call([
      "ld",
      "-static",
      "--no-dynamic-linker",
      "--build-id=none",
      "-z", "noexecstack",
      "-s",
      "-e", "_start",
      str(obj_file),
      "-o", str(out_path),
    ])
    out_path.chmod(0o755)


def main() -> None:
  root = Path(__file__).resolve().parents[2]
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--script", type=Path, default=root / "tools/installer/install.sh")
  parser.add_argument("--out", type=Path, default=root / "install")
  args = parser.parse_args()
  build_installer(args.script, args.out)
  data = args.out.read_bytes()
  assert data[:4] == b"\x7fELF", "Output is not an ELF binary"
  print(f"Built {args.out} ({len(data)} bytes)")


if __name__ == "__main__":
  main()
