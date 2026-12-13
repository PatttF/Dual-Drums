#!/usr/bin/env python3
"""
Check if pack storage writes are actually reaching the pack_files dict.
"""

import sys
sys.path.insert(0, "tools")
import dual_drum
from emu_dual_exec import make_mu, attach_pack_api, run, SENTINEL, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_LR

def test_write_path():
    """Trace the write path to see where data goes."""
    print("=== Pack Write Path Trace ===")
    
    mu = make_mu(hw_shift=1)
    pack_files = attach_pack_api(mu, current_pack=1)
    
    # Set up a minimal save context
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 84, UC_ARM_REG_R2: 111,
        UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    
    print(f"Before save - pack_files keys: {list(pack_files.keys())}")
    
    # Save slot 64
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 64,
        UC_ARM_REG_LR: SENTINEL | 1,
    })
    
    print(f"After save - pack_files keys: {list(pack_files.keys())}")
    
    # Check bank (1, 0) which should contain slot 64-71
    if (1, 0) in pack_files:
        buf = pack_files[(1, 0)]
        print(f"\nBank (1, 0) size: {len(buf)}")
        
        # Slot 64 should be at row 0, offset PACK_PAD_OFFSET (340)
        # Row 0 starts at offset 0, pad at 340
        row0_pad = buf[340:340+64]
        print(f"Row 0 pad (slot 64): {row0_pad[:8].hex()}")
        
        # Check if WP51 signature is there
        if row0_pad[:4] == b'WP51':
            print("✓ Found WP51 signature at expected location!")
            print(f"  Slot byte: {row0_pad[8]}")
        else:
            print("✗ No WP51 signature - data not written correctly")
            # Search for WP51 anywhere
            for i in range(0, len(buf), 64):
                if buf[i:i+4] == b'WP51':
                    print(f"  Found WP51 at offset {i}")
    
    print("\n=== Trace Complete ===")

if __name__ == "__main__":
    test_write_path()