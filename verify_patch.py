#!/usr/bin/env python3
"""Verify that ct_uploader.html patches reproduce the built binary from stock."""
import sys, re, json, base64
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "tools"))
import ct_fw

HTML = Path("ct_uploader.html")
STOCK = Path("stock/circuittracks-firmware-4486.syx")
BUILT = Path("build/dual_drum/circuittracks-4486-dual-drum.bin")

# Extract PATCHES from HTML using brace matching
html = HTML.read_text()
idx = html.find("__PATCHES_START__")
start = html.find("{", idx)
depth = 0
end = start
for i in range(start, len(html)):
    if html[i] == "{":
        depth += 1
    elif html[i] == "}":
        depth -= 1
        if depth == 0:
            end = i + 1
            break
raw = html[start:end].replace("<\\/", "</")
patches = json.loads(raw)

# Load stock firmware
raw_stock = STOCK.read_bytes()
stock_img = ct_fw.decode(raw_stock)["image"] if raw_stock[:1] == b"\xF0" else raw_stock

print(f"Stock image: {len(stock_img)} bytes")
print(f"Built binary: {BUILT.stat().st_size} bytes")
print(f"Patches: {list(patches.keys())}")

for key, p in patches.items():
    print(f"\n=== Patch {key}: {p['label']} ===")
    print(f"  size: {p['size']}, crc32: 0x{p['crc32']:08x}")
    print(f"  ops: {len(p['ops'])}")

    # Apply patches
    chunks = []
    total = 0
    for op in p["ops"]:
        if op[0] == 0:
            off, length = op[1], op[2]
            if off < 0 or length < 0 or off + length > len(stock_img):
                print(f"  ERROR: copy out of range: off={off} len={length}")
                sys.exit(1)
            chunks.append(stock_img[off:off + length])
            total += length
        elif op[0] == 1:
            data = base64.b64decode(op[1])
            chunks.append(data)
            total += len(data)
        elif op[0] == 2:
            val, length = op[1], op[2]
            chunks.append(bytes([val]) * length)
            total += length
        else:
            print(f"  ERROR: unknown opcode {op[0]}")
            sys.exit(1)

    out = b"".join(chunks)
    print(f"  Patched size: {len(out)} bytes")

    if len(out) != p["size"]:
        print(f"  ERROR: size mismatch: patched={len(out)} expected={p['size']}")
        sys.exit(1)

    # Compare with built binary
    built = BUILT.read_bytes()
    if out == built:
        print(f"  MATCH: patched output == built binary")
    else:
        # Find first difference
        for i in range(min(len(out), len(built))):
            if out[i] != built[i]:
                print(f"  MISMATCH at byte {i}: patched=0x{out[i]:02x} built=0x{built[i]:02x}")
                print(f"  Context around {i}:")
                print(f"    patched: {out[max(0,i-8):i+8].hex()}")
                print(f"    built:   {built[max(0,i-8):i+8].hex()}")
                break
        if len(out) != len(built):
            print(f"  Length difference: {len(out)} vs {len(built)}")
        sys.exit(1)

    # Verify SHA-256
    out_sha = ct_fw.sha256(out)
    if out_sha != p["image_sha256"]:
        print(f"  ERROR: SHA-256 mismatch: {out_sha} vs {p['image_sha256']}")
        sys.exit(1)
    print(f"  SHA-256 verified: {out_sha[:16]}...")

print("\nAll patches verified successfully!")
