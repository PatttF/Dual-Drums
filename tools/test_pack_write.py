#!/usr/bin/env python3
"""
Check if pack storage is actually writing data in the emulator.
"""

import sys
sys.path.insert(0, "tools")
import dual_drum
from emu_dual_exec import make_mu, attach_pack_api, run, SENTINEL, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_LR

def test_pack_write():
    """Test if pack storage actually writes data."""
    print("=== Pack Write Test ===")
    
    mu = make_mu(hw_shift=1)
    pack_files = attach_pack_api(mu, current_pack=1)
    
    # Check initial state
    print(f"Initial pack files: {list(pack_files.keys())}")
    
    # Trigger a save via DE_SD_OP op=1
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 84, UC_ARM_REG_R2: 111,
        UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    
    print("\n--- Saving slot 64 (Warps track 0) ---")
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 64,
        UC_ARM_REG_LR: SENTINEL | 1,
    })
    result = mu.reg_read(UC_ARM_REG_R0)
    print(f"Save result: {result}")
    
    # Check what was written
    print(f"\nPack files after save: {list(pack_files.keys())}")
    for key, buf in pack_files.items():
        print(f"  Bank {key}: {len(buf)} bytes")
        if len(buf) > 0:
            # Look for WP51 signature
            for i in range(0, min(len(buf), 4096), 64):
                chunk = buf[i:i+4]
                if chunk == b'WP51':
                    print(f"    Found 'WP51' at offset {i}")
                    # Show the record
                    rec = buf[i:i+64]
                    print(f"    Record: {rec[:8].hex()} ... slot={rec[8]}")
    
    # Check if pack_mask_w was updated
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 3, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 64,
        UC_ARM_REG_LR: SENTINEL | 1,
    })
    saved = mu.reg_read(UC_ARM_REG_R0)
    print(f"\nSlot 64 is_user_saved: {saved}")
    
    print("\n=== Test Complete ===")

if __name__ == "__main__":
    test_pack_write()