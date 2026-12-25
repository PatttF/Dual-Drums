/* Host-side test of the cmd 0x05 drum sample start/end path:
 * de_telemetry_rx -> de_sync_dsp pair emission. Addresses/counts asserted. */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

extern void de_init(void);
extern uint32_t de_sync_dsp(uint32_t *out_pairs, uint32_t max_pairs);
extern uint32_t de_telemetry_rx(const uint8_t *buf, uint32_t len);
extern uint32_t de_telemetry_poll(uint8_t *out_syx, uint32_t force);
extern uint32_t de_probe_dbg(uint32_t idx);
extern void     de_probe_set_result(uint32_t val);

static int failures = 0;
static int checks = 0;

static void check(uint32_t got, uint32_t want, const char *what)
{
    checks++;
    if (got != want) { failures++; printf("FAIL %s: got %u want %u\n", what, got, want); }
    else             printf("ok   %s (%u)\n", what, got);
}

static void expect_pair(const uint32_t *p, uint32_t i, uint32_t addr, uint32_t val, const char *what)
{
    checks++;
    if (p[2 * i] != addr || p[2 * i + 1] != val) {
        failures++;
        printf("FAIL %s pair %u: got (0x%06X, 0x%06X) want (0x%06X, 0x%06X)\n",
               what, i, p[2 * i], p[2 * i + 1], addr, val);
    } else {
        printf("ok   %s pair %u = (0x%06X, 0x%06X)\n", what, i, addr, val);
    }
}

int main(void)
{
    static uint32_t out[4096];
    uint32_t n;

    de_init();

    /* Boot stream: 927 pairs (256 sine + 257 tanh + 137 svf + 275 state + 2 magic) */
    n = de_sync_dsp(out, 4096);
    check(n, 927u, "boot flush pair count");
    check(out[0], 0x3D00u, "boot first addr (sine LUT)");
    check(out[2u * 925u], 0x3360u, "boot W_MAGIC addr");
    check(out[2u * 926u], 0x3500u, "boot LXR_MAGIC addr");

    /* After boot: idle (warps/lxr dirt consumed by the boot tail) */
    check(de_sync_dsp(out, 40), 0u, "post-boot idle sync");

    /* T1: cmd 0x05 drum0 slot0 val64 -> param repoint + 2 mailbox pairs */
    const uint8_t t1[] = {0xF0, 0x7D, 0x57, 0x4C, 0x05, 0x00, 0x00, 64, 0xF7};
    check(de_telemetry_rx(t1, 9), 1u, "T1 rx accepted");
    n = de_sync_dsp(out, 40);
    check(n, 3u, "T1 pair count");
    expect_pair(out, 0, 0xA3u, 0u, "T1 param word0 -> mailbox idx");
    expect_pair(out, 1, 0x1D8Du, 64u, "T1 mailbox w0 = start");
    expect_pair(out, 2, 0x1D8Eu, 127u, "T1 mailbox w1 (never set = 127 no-trim default)");

    /* T2: idle again */
    check(de_sync_dsp(out, 40), 0u, "T2 idle after flush");

    /* T3: slot1 on an already-applied drum -> only 2 mailbox pairs */
    const uint8_t t3[] = {0xF0, 0x7D, 0x57, 0x4C, 0x05, 0x00, 0x01, 32, 0xF7};
    check(de_telemetry_rx(t3, 9), 1u, "T3 rx accepted");
    n = de_sync_dsp(out, 40);
    check(n, 2u, "T3 pair count (no re-repoint)");
    expect_pair(out, 0, 0x1D8Du, 64u, "T3 mailbox w0 unchanged");
    expect_pair(out, 1, 0x1D8Eu, 32u, "T3 mailbox w1 = end");

    /* T4: drums 1-3 set at once. ANY dirty event re-streams ALL set drums
     * (idempotent re-writes; drum 0 first). max_pairs=4 fits only drum 0's
     * 2-pair re-stream -> drums 1-3 deferred, dirty stays set for retry. */
    const uint8_t t4[] = {0xF0, 0x7D, 0x57, 0x4C, 0x05, 0x01, 0x00, 127, 0xF7};
    const uint8_t t4b[] = {0xF0, 0x7D, 0x57, 0x4C, 0x05, 0x02, 0x00, 127, 0xF7};
    const uint8_t t4c[] = {0xF0, 0x7D, 0x57, 0x4C, 0x05, 0x03, 0x00, 127, 0xF7};
    de_telemetry_rx(t4, 9); de_telemetry_rx(t4b, 9); de_telemetry_rx(t4c, 9);
    n = de_sync_dsp(out, 4);
    check(n, 2u, "T4 partial: room for drum 0 re-stream only");
    expect_pair(out, 0, 0x1D8Du, 64u, "T4 drum 0 w0 re-streamed");
    expect_pair(out, 1, 0x1D8Eu, 32u, "T4 drum 0 w1 re-streamed");
    n = de_sync_dsp(out, 40);
    check(n, 11u, "T4 retry flushes all four drums");
    expect_pair(out, 0, 0x1D8Du, 64u, "T4 drum 0 w0");
    expect_pair(out, 1, 0x1D8Eu, 32u, "T4 drum 0 w1");
    expect_pair(out, 2, 0xADu, 1u, "T4 param drum1 (0xA3+10)");
    expect_pair(out, 3, 0x1D91u, 127u, "T4 mailbox w0 drum1");
    expect_pair(out, 4, 0x1D92u, 127u, "T4 mailbox w1 drum1 (untouched = default)");
    expect_pair(out, 5, 0xB7u, 2u, "T4 param drum2 (0xA3+20)");
    expect_pair(out, 6, 0x1D95u, 127u, "T4 mailbox w0 drum2");
    expect_pair(out, 7, 0x1D96u, 127u, "T4 mailbox w1 drum2 (untouched = default)");
    expect_pair(out, 8, 0xC1u, 3u, "T4 param drum3 (0xA3+30)");
    expect_pair(out, 9, 0x1D99u, 127u, "T4 mailbox w0 drum3");
    expect_pair(out, 10, 0x1D9Au, 127u, "T4 mailbox w1 drum3 (untouched = default)");
    check(de_sync_dsp(out, 40), 0u, "T4 idle after retry");

    /* T5: field masking - drum 5 -> 1, slot 2 -> 0, val 200 -> 72.
     * Re-streams all four applied drums: 4 x 2 pairs = 8. */
    const uint8_t t5[] = {0xF0, 0x7D, 0x57, 0x4C, 0x05, 0x05, 0x02, 200, 0xF7};
    de_telemetry_rx(t5, 9);
    n = de_sync_dsp(out, 40);
    check(n, 8u, "T5 pair count (all four drums re-streamed)");
    expect_pair(out, 0, 0x1D8Du, 64u, "T5 drum 0 w0");
    expect_pair(out, 1, 0x1D8Eu, 32u, "T5 drum 0 w1");
    expect_pair(out, 2, 0x1D91u, 72u, "T5 drum1 w0 masked 200&0x7F=72");
    expect_pair(out, 3, 0x1D92u, 127u, "T5 drum1 w1 untouched (default)");
    expect_pair(out, 4, 0x1D95u, 127u, "T5 drum 2 w0");
    expect_pair(out, 5, 0x1D96u, 127u, "T5 drum 2 w1");
    expect_pair(out, 6, 0x1D99u, 127u, "T5 drum 3 w0");
    expect_pair(out, 7, 0x1D9Au, 127u, "T5 drum 3 w1");

    /* T6: truncated cmd 0x05 (len 8) must not dirty anything */
    const uint8_t t6[] = {0xF0, 0x7D, 0x57, 0x4C, 0x05, 0x00, 0x00, 99};
    de_telemetry_rx(t6, 8);
    check(de_sync_dsp(out, 40), 0u, "T6 truncated msg is a no-op");

    /* T7: bad header rejected */
    const uint8_t t7[] = {0xF0, 0x7D, 0x57, 0x4D, 0x05, 0x00, 0x00, 64, 0xF7};
    check(de_telemetry_rx(t7, 9), 0u, "T7 bad header rejected");

    /* T8: probe write (cmd 0x06): staged, then emitted as the FIRST pair of
     * the next sync — ahead of a pending SE flush in the same tick. All four
     * applied drums re-stream after it (9 pairs total). */
    const uint8_t t8se[] = {0xF0, 0x7D, 0x57, 0x4C, 0x05, 0x00, 0x00, 10, 0xF7};
    const uint8_t t8w[]  = {0xF0, 0x7D, 0x57, 0x4C, 0x06, 0x1D, 0x90, 0xAB, 0xCD, 0xEF, 0xF7};
    de_telemetry_rx(t8se, 9);
    check(de_telemetry_rx(t8w, 11), 1u, "T8 rx 0x06 accepted");
    check(de_probe_dbg(0), 1u, "T8 write pending staged");
    check(de_probe_dbg(2), 0x1D90u, "T8 write addr staged");
    check(de_probe_dbg(3), 0xABCDEFu, "T8 write val staged");
    n = de_sync_dsp(out, 40);
    check(n, 9u, "T8 pair count (probe + all four drums re-streamed)");
    expect_pair(out, 0, 0x1D90u, 0xABCDEFu, "T8 probe write emitted first");
    expect_pair(out, 1, 0x1D8Du, 10u, "T8 drum0 w0");
    expect_pair(out, 2, 0x1D8Eu, 32u, "T8 drum0 w1");
    expect_pair(out, 3, 0x1D91u, 72u, "T8 drum1 w0");
    expect_pair(out, 8, 0x1D9Au, 127u, "T8 drum3 w1");
    check(de_probe_dbg(0), 0u, "T8 write pending cleared");
    check(de_sync_dsp(out, 40), 0u, "T8 idle after flush");

    /* T9: probe read (cmd 0x08): staging only — the readback executes in
     * de_sync_dsp under #ifndef HOST_TEST, so on host the pending flag
     * stays set and sync emits nothing. */
    const uint8_t t9[] = {0xF0, 0x7D, 0x57, 0x4C, 0x08, 0x1D, 0x8D, 0xF7};
    check(de_telemetry_rx(t9, 8), 1u, "T9 rx 0x08 accepted");
    check(de_probe_dbg(1), 1u, "T9 read pending staged");
    check(de_probe_dbg(4), 0x1D8Du, "T9 read addr staged");
    check(de_sync_dsp(out, 40), 0u, "T9 host sync emits nothing for a read");
    check(de_probe_dbg(1), 1u, "T9 read pending stays set (hw-only execution)");
    /* truncated 0x08 (len 7) and 0x06 (len 10) must not stage anything */
    const uint8_t t9b[] = {0xF0, 0x7D, 0x57, 0x4C, 0x08, 0x1D, 0x8D};
    de_telemetry_rx(t9b, 7);
    check(de_probe_dbg(4), 0x1D8Du, "T9 truncated 0x08 does not restage");
    const uint8_t t9c[] = {0xF0, 0x7D, 0x57, 0x4C, 0x06, 0x11, 0x22, 0x33, 0x44, 0x55};
    de_telemetry_rx(t9c, 10);
    check(de_probe_dbg(0), 0u, "T9 truncated 0x06 does not stage a write");
    check(de_probe_dbg(2), 0x1D90u, "T9 truncated 0x06 keeps old addr");

    /* T10: readback publication — a staged result is published over the
     * SE-echo bytes (pkt[24]/pkt[32]) by the next poll, then consumed. */
    uint8_t pkt[34];
    de_probe_set_result(0x1234u);
    n = de_telemetry_poll(pkt, 1u);
    check(n, 34u, "T10 poll sent packet");
    check(pkt[0], 0xF0u, "T10 packet header");
    check(pkt[24], 0x34u, "T10 readback lo byte in pkt[24]");
    check(pkt[32], 0x12u, "T10 readback mid byte in pkt[32]");
    check(pkt[33], 0xF7u, "T10 packet tail");
    n = de_telemetry_poll(pkt, 0u);
    check(n, 34u, "T10 next poll sends the revert packet");
    check(pkt[24], 0u, "T10 pkt[24] back to normal telemetry byte");
    n = de_telemetry_poll(pkt, 0u);
    check(n, 0u, "T10 idle after consume (no repeat send)");

    printf("\n%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}