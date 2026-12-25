#!/bin/sh
# Host-side test of the cmd 0x05 drum sample start/end path in
# port/dual_engine_entry.c. Generates a test copy (neutralizes the two ELF
# section attributes host clang rejects, prepends string.h for memset/memcpy),
# compiles against stubs.c + main.c, and runs. No ARM toolchain needed.
set -e
cd "$(dirname "$0")"
SRC=../../port/dual_engine_entry.c

python3 - "$SRC" <<'EOF'
import sys
src = open(sys.argv[1]).read()
n1 = src.count('__attribute__((section(".packbank"), aligned(4)))')
n2 = src.count('__attribute__((section(".packkeep"), aligned(4)))')
assert n1 >= 1 and n2 >= 1, "section attributes not found - source drifted, fix run.sh"
src = src.replace('__attribute__((section(".packbank"), aligned(4)))', '')
src = src.replace('__attribute__((section(".packkeep"), aligned(4)))', '')
open('entry_host.c', 'w').write('#include <string.h>\n' + src)
print(f"generated entry_host.c from source (neutralized {n1}+{n2} section attrs)")
EOF

clang -DHOST_TEST -I../../port -w -o se_test entry_host.c stubs.c main.c
./se_test