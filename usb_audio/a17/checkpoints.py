"""Verify stock call sites for a capture checkpoint between main-loop tasks."""
from pathlib import Path
import hashlib
import struct

APP = 0x08010000
CALLS = {
    0x0801D5B4: 0x08020BB6,
    0x0801D5B8: 0x08020E94,
    0x0801D5BC: 0x0801F37C,
}
DSP_ACQUIRE = 0x0801D5D4
DSP_WORKER = 0x0801D5D8
DSP_RELEASE = 0x0801D5DC


def verify(stock):
    assert hashlib.sha256(stock).hexdigest() == (
        'b897e0f01c403974eafae32074876234f2da7ef834796a485993acf01423f8da'
    )
    for site, target in {**CALLS, DSP_ACQUIRE: 0x08021064, DSP_WORKER: 0x08021392}.items():
        hi, lo = struct.unpack_from('<HH', stock, site - APP)
        assert hi & 0xf800 == 0xf000 and lo & 0xf800 == 0xf800
        offset = ((hi & 0x7ff) << 12) | ((lo & 0x7ff) << 1)
        if offset & (1 << 22):
            offset -= 1 << 23
        assert site + 4 + offset == target
    assert max(CALLS) < DSP_ACQUIRE < DSP_WORKER < DSP_RELEASE
    # Main-loop release starts with LDREXB and loads the semaphore capacity.
    assert stock[DSP_RELEASE-APP:DSP_RELEASE-APP+8] == bytes.fromhex('dae84f0f9af80110')
    # The pointer includes a +12 byte offset from the stock global object.
    assert stock[0xd5ce:0xd5d4] == bytes.fromhex('02f10c0a5046')


if __name__ == '__main__':
    verify((Path(__file__).resolve().parent.parent/'probe'/'base.bin').read_bytes())
    print('Three main-loop call sites and stock DSP semaphore sequence verified')
