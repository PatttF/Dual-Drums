#!/usr/bin/env python3
"""
Diagnostic tool to check pack storage state and save operations.
Run this to understand why saves aren't working on real hardware.
"""

import sys
sys.path.insert(0, "tools")
import dual_drum
from emu_dual_exec import make_mu, attach_pack_api, run, SENTINEL, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_LR

def check_pack_state():
    """Check current pack state and test save/load operations."""
    print("=== Pack Storage Diagnostic ===")
    
    mu = make_mu(hw_shift=1)
    pack_files = attach_pack_api(mu, current_pack=1)
    
    # Check pack_current_id()
    CUR_PACK_PTR = 0x20006914
    pack_ptr = int.from_bytes(mu.mem_read(CUR_PACK_PTR, 4), "little")
    print(f"PACK_CUR_PACK_PTR (0x{CUR_PACK_PTR:08X}) = 0x{pack_ptr:08X}")
    
    if pack_ptr == 0:
        print("ERROR: Pack pointer is NULL - no active pack!")
        return
    
    pack_id = mu.mem_read(pack_ptr, 1)[0]
    print(f"Current pack ID: {pack_id}")
    
    if pack_id == 0 or pack_id >= 32:
        print(f"ERROR: Invalid pack ID {pack_id} - saves will fail!")
        return
    
    # Test DE_SD_OP op=0 (scan check)
    print("\n--- Testing DE_SD_OP op=0 (scan check) ---")
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 0,
        UC_ARM_REG_LR: SENTINEL | 1,
    })
    result = mu.reg_read(UC_ARM_REG_R0)
    print(f"Result: {result} (should be 1 if pack is valid)")
    
    # Test DE_SD_OP op=3 (is_user_saved) for slot 64
    print("\n--- Testing DE_SD_OP op=3 (is_user_saved) ---")
    for slot in [64, 65, 95]:
        run(mu, dual_drum.DE_SD_OP, SENTINEL, {
            UC_ARM_REG_R0: 3, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: slot,
            UC_ARM_REG_LR: SENTINEL | 1,
        })
        result = mu.reg_read(UC_ARM_REG_R0)
        print(f"Slot {slot} (track 0): saved={result}")
    
    # Test actual save operation
    print("\n--- Testing pack_save_slot (via DE_SD_OP op=1) ---")
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 84, UC_ARM_REG_R2: 111,
        UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 64,
        UC_ARM_REG_LR: SENTINEL | 1,
    })
    result = mu.reg_read(UC_ARM_REG_R0)
    print(f"Save slot 64 result: {result} (should be 0 for success)")
    
    # Check if pack was actually written
    wbank = pack_files.get((1, 0), bytearray())
    print(f"Pack bank (1,0) size: {len(wbank)} bytes")
    if len(wbank) >= 512 + 340 + 64:
        rec = bytes(wbank[512 + 340:512 + 404])
        print(f"Record at offset 852: {rec[:4]} (should be 'WP51')")
    
    # Check is_user_saved after save
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 3, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 64,
        UC_ARM_REG_LR: SENTINEL | 1,
    })
    result = mu.reg_read(UC_ARM_REG_R0)
    print(f"Slot 64 after save: saved={result} (should be 1)")
    
    print("\n=== Diagnostic Complete ===")

if __name__ == "__main__":
    check_pack_state()