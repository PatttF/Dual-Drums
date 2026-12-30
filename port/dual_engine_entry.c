/* SPDX-License-Identifier: GPL-3.0-only
 * Bare-metal jump-table entry & native DSP56300 mailbox sync for Circuit Tracks dual synth engine (0x0805E000).
 *
 * Fixed Thumb-2 branch vectors at ENGINE_BASE:
 *   +0x00: void     de_init(void)
 *   +0x04: void     de_note_event(uint32_t track, uint32_t note, uint32_t vel)
 *   +0x08: uint8_t  de_knob(uint32_t track, int32_t page, uint32_t voice, uint32_t knob, int32_t delta, uint32_t shift)
 *   +0x0C: uint32_t de_render_block32(uint8_t *out_be24)   [legacy stub returning 0]
 *   +0x10: void     de_load_preset(uint32_t track, uint32_t preset_idx)
 *   +0x14: uint32_t de_sync_dsp(uint32_t *out_pairs, uint32_t max_pairs)
 *   +0x18: uint32_t de_midi_cc(uint32_t track, uint32_t cc, uint32_t val, uint32_t aux)
 *   +0x1C: void     de_project_save(uint8_t *tail1000)
 *   +0x20: void     de_project_load(const uint8_t *tail1000)
 *   +0x24: uint32_t de_sd_preset_op(uint32_t op, uint32_t track, uint32_t slot)
 *   +0x28: uint32_t de_sd_storage_exec(uint32_t *req_payload)
 *   +0x2C: uint32_t de_telemetry_poll(uint8_t *out_syx, uint32_t force)
 *   +0x30: uint32_t de_telemetry_rx(const uint8_t *buf, uint32_t len)
 *   +0x34: uint32_t de_pack_components(uint32_t op, const void *ctx)
 *   +0x38: uint32_t de_auto_event(uint32_t op, uint32_t track, uint32_t arg2, uint32_t arg3)
 *   +0x3C: uint32_t de_rsmp_event(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3)
 */
#include <stddef.h>
#include <stdint.h>

void     warps_init(void);
void     warps_note_on(uint8_t note, uint8_t vel);
void     warps_note_off(uint8_t note);
uint8_t  warps_knob(int8_t page, uint8_t knob, int32_t delta, uint8_t shift);
void     warps_load_preset(uint32_t idx);
uint32_t warps_midi_cc(uint8_t cc, uint8_t val, int8_t cur_page);
void     warps_fill_dsp_state(uint32_t *dst58);
void     warps_update_lfo_state(uint32_t *dst58);
uint32_t warps_has_active_lfo(void);
uint32_t warps_lut_sine_q23(uint32_t i);
uint32_t warps_lut_tanh_q23(uint32_t i);
uint32_t warps_lut_svf_g_q19(uint32_t i);
void     warps_get_state(uint8_t *out52);
void     warps_set_state(const uint8_t *in52);
void     warps_set_preset_idx(uint8_t idx);
void     warps_reset_perf_state(void);
uint8_t  warps_get_preset_idx(void);
uint8_t  warps_get_ext_src(void);
uint8_t  warps_get_ext_mode(void);
uint8_t  warps_get_knob_raw(int8_t page, uint8_t knob, uint8_t shift);
void     warps_set_knob_raw(int8_t page, uint8_t knob, uint8_t val, uint8_t shift);
void     warps_set_mixer_muted(uint8_t muted);

void     lxr_init(void);
void     lxr_note_event(uint8_t note, uint8_t vel);
uint8_t  lxr_knob(int8_t page, uint8_t voice, uint8_t knob, int32_t delta, uint8_t shift);
void     lxr_load_kit(uint8_t idx);
uint32_t lxr_midi_cc(uint8_t cc, uint8_t val, int8_t cur_page, uint8_t cur_voice);
void     lxr_fill_dsp_state(uint32_t *dst217);
uint32_t lxr_has_active_mod(void);
uint8_t  lxr_get_kit_idx(void);
uint32_t lxr_serialize_project(uint8_t *dst, uint32_t max_len, uint8_t *scratch);
void     lxr_deserialize_project(const uint8_t *src, uint32_t len);
uint32_t lxr_serialize_full_kit(uint8_t *dst);
void     lxr_deserialize_full_kit(const uint8_t *src, uint8_t slot);
void     lxr_set_kit_slot(uint8_t slot);
uint8_t  lxr_get_knob_raw(int8_t page, uint8_t voice, uint8_t knob);
void     lxr_set_knob_raw(int8_t page, uint8_t voice, uint8_t knob, uint8_t raw_val, uint8_t shift);

#define WARPS_STATE_WORDS  58u
#define LXR_STATE_WORDS    217u
#define TOTAL_STATE_WORDS  (WARPS_STATE_WORDS + LXR_STATE_WORDS) /* 275 */

#define BOOT_LUT_SINE_END  256u
#define BOOT_LUT_TANH_END  (BOOT_LUT_SINE_END + 257u)            /* 513 */
#define BOOT_LUT_SVF_END   (BOOT_LUT_TANH_END + 137u)            /* 650 */
#define BOOT_STATE_END     (BOOT_LUT_SVF_END  + TOTAL_STATE_WORDS) /* 925 */
#define BOOT_DONE          (BOOT_STATE_END    + 1u)              /* 926 */

static uint32_t dsp_cur[TOTAL_STATE_WORDS];
static uint32_t dsp_shadow[TOTAL_STATE_WORDS];
static uint32_t dsp_boot_idx;
static uint32_t dsp_rr_cursor;
static uint32_t sync_last_ms;
static uint8_t  warps_dirty;
static uint8_t  lxr_dirty;
static uint16_t lxr_mute_shadow;
static uint8_t  pending_tx;
static uint8_t  sync_has_tick;

/* Per-drum sample start/end (hardware K3/K5 & web SysEx cmd 0x05).
 * Streams normalized Q23 [start, end] pairs into dedicated Core 0 X-RAM
 * mailbox X:$3730..$3737 (read by drum_se_hook at P:$20D7), leaving stock
 * X:$00A3 sample indices and X:$1D8D pack sample tables 100% untouched. */
#define DRUM_SE_DSP_BASE 0x3730u
static uint32_t drum_se_raw[4][2]; /* Q23 mailbox values: [drum][0=start, 1=end] */
static uint8_t  drum_se_ui[4][2];  /* UI 0..127 echo, streamed back in telemetry */
static uint8_t  drum_se_set;       /* bit i: drum i should be flushed to Core 0 */
static uint8_t  drum_se_dirty;     /* raw changed since last flush to Core 0 */

/* Per-track motion-sequencing automation lane binding (S1 & S2, 8 stock lanes each).
 * Byte encoding: bits 0..2 = (page + 2) & 7, bits 3..6 = voice & 0x0F (S2), bit 7 = shift.
 * Default 0x02 = Page 0, Voice 0, unshifted. Zero-initialized in .bss and populated by
 * auto_map_reset() in de_init()/de_project_load() so .data stays 0. */
static uint8_t  auto_map[2][8];

static void auto_map_reset(void)
{
    uint32_t t, k;
    for (t = 0u; t < 2u; t++)
        for (k = 0u; k < 8u; k++)
            auto_map[t][k] = 0x02u;
}

static uint32_t drum_se_to_q23(uint32_t slot, uint32_t ui)
{
    uint32_t u = ui & 0x7Fu;
    if (slot == 0u)
        return u << 16; /* 0 -> 0, 64 -> 0x400000, 127 -> 0x7F0000 */
    return (u >= 127u) ? 0x7FFFFFu : ((u + 1u) << 16); /* 127 -> full 0x7FFFFF */
}

/* Probe (web SysEx cmd 0x06/0x08): direct X-space read/write against Core 0,
 * used to calibrate drum mailbox semantics on hardware. All zero-init (.bss).
 * cmd 0x06 stages a raw write; de_sync_dsp emits it as the first pair of the
 * tick. cmd 0x08 stages a read; de_sync_dsp executes it at the top of the tick
 * (same svc context as the watchdog's own DSP_READ_X) and de_telemetry_poll
 * publishes the low/mid result bytes via pkt[24]/pkt[32]. */
#define DSP_READ_X_ADDR 0x08029345u /* stock dsp_read_x(core, addr16) Thumb entry -> word24 << 8 (verified in stock disasm: callers lsrs #8) */
static uint32_t probe_write_addr;
static uint32_t probe_write_val;
static uint8_t  probe_write_pending;
static uint32_t probe_read_addr;
static uint8_t  probe_read_pending;
static uint32_t probe_result;       /* last readback word (low/mid bytes published) */
static uint8_t  probe_result_valid;
static uint8_t  telem_force;        /* defined with the telemetry state below */

/* ---- On-Device Master Audio Resampler (SD .wav + Per-Track/Per-Pad Y-SDRAM) ----
 * Re-partitioned .rsmpbuf (0x2004B580..0x2004DFF8, 0x2A78 B):
 *   0x2004B580..0x2004B5BF (  64 B): DRUM_PAD_META (drum_pad_meta_t)
 *   0x2004B5C0..0x2004B5FF (  64 B): spare alignment pad
 *   0x2004B600..0x2004BCFF (1792 B): DRUM_PAD_PAR[4][64][7] (vol,pitch,decay,dist,eq,start,end)
 *   0x2004BD00..0x2004BD1F (  32 B): RSMP_TAP (shared with usb_audio/a16/)
 *   0x2004BD20..0x2004DD1F (8192 B): RSMP_RING[4096] (power-of-2, 85.3 ms @ 48 kHz mono)
 *   0x2004DD20..0x2004DFF7 ( 728 B): RSMP_POOL[52][14] (24b LE [addr,len], orig [p,d,s,e], 16b sid, norm_q4, rsvd)
 * Kept strictly < 0x2004E000 so emulator test scratch RAM and USB Audio (0x2004E700) stay untouched. */
#define DRUM_OV_DSP_BASE       0x36ECu
#define RSMP_POOL_MAX          52u
#define RSMP_PROJ_MAX          32u
#define RSMP_RING_SAMPLES      4096u
#define RSMP_REC_CHUNK_SAMPLES 2048u
#define RSMP_REC_CHUNK_BYTES   4096u
#define RSMP_CHUNK_BYTES       2048u
#define RSMP_CHUNK_SAMPLES     1024u
#define RSMP_DMA_SUB_SAMPLES   256u
#define RSMP_MAX_SAMPLES    (48000u * 30u)
#define RSMP_MIN_SAMPLES    256u
#define RSMP_SDRAM_LIMIT    0x00E7FF00u
#define RSMP_SDRAM_FLOOR    0x00580000u
#define RSMP_TAP_MAGIC      0x52534D50u
#define RSMP_LED_REC_IDX    48u
#define RSMP_COL_OFF        0x00u
#define RSMP_COL_WHITE      0x01u
#define RSMP_COL_RED        0x05u
#define RSMP_COL_GREEN      0x17u
#define RSMP_COL_ORANGE     0x2Bu
#define RSMP_HOLD_MS        500u

enum {
    RSMP_IDLE      = 0,
    RSMP_COUNTIN   = 1,
    RSMP_RECORDING = 2,
    RSMP_UPLOADING = 3
};

enum {
    RSMP_DSP_NONE        = 0,
    RSMP_DSP_READ_BPM    = 1,
    RSMP_DSP_SCAN_SDRAM  = 2,
    RSMP_DSP_UL_CHUNK    = 4,
    RSMP_DSP_UL_FINISH   = 5
};

enum {
    RSMP_REC_IDLE      = 0,
    RSMP_REC_OPENING   = 1,
    RSMP_REC_ACTIVE    = 2,
    RSMP_REC_WAITCAP   = 3,
    RSMP_REC_DRAIN     = 4,
    RSMP_REC_FIN       = 5,
    RSMP_REC_OPENRD    = 6,
    RSMP_REC_NEED_OPEN = 7
};

enum {
    RSMP_UL_IDLE     = 0,
    RSMP_UL_READ     = 1,
    RSMP_UL_READ_W   = 2,
    RSMP_UL_DMA_W    = 3,
    RSMP_UL_CLOSE_W  = 4,
    RSMP_UL_FINISH   = 5,
    RSMP_UL_DMA_NEXT = 6,
    RSMP_UL_OPENRD_W = 7
};

typedef struct {
    uint32_t mod[4][2];
    uint8_t  cur_slot[4];
    uint8_t  seeded[4];
    uint8_t  sync_guard;
    uint8_t  pad[23];
} drum_pad_meta_t;

typedef struct {
    uint32_t magic;
    volatile uint32_t req;
    volatile uint32_t active;
    volatile uint32_t wr_idx;
    volatile uint32_t rd_idx;
    volatile uint32_t overruns;
    uint32_t cap_slot;
    uint32_t cap_armed;
} rsmp_tap_t;

_Static_assert(sizeof(drum_pad_meta_t) == 64u, "drum_pad_meta_t must be 64 bytes");

#ifndef HOST_TEST
#define DRUM_PAD_META ((drum_pad_meta_t *)0x2004B580u)
#define DRUM_PAD_PAR  ((uint8_t (*)[64][7])0x2004B600u)
#define RSMP_TAP      ((rsmp_tap_t *)0x2004BD00u)
#define RSMP_RING     ((int16_t *)0x2004BD20u)
#define RSMP_POOL     ((uint8_t (*)[14])0x2004DD20u)
/* Reserve the full 0x2004B580..0x2004DFF8 span in .rsmpbuf for linker bounds checks. */
static uint8_t rsmp_buf_guard[0x2A78u] __attribute__((section(".rsmpbuf"), used, aligned(4)));
#else
static uint8_t         drum_pad_par_host[4][64][7];
static drum_pad_meta_t drum_pad_meta_host;
static int16_t         rsmp_ring_host[RSMP_RING_SAMPLES];
static uint8_t         rsmp_pool_host[RSMP_POOL_MAX][14];
static rsmp_tap_t      rsmp_tap_host;
#define DRUM_PAD_PAR  drum_pad_par_host
#define DRUM_PAD_META (&drum_pad_meta_host)
#define RSMP_RING     rsmp_ring_host
#define RSMP_POOL     rsmp_pool_host
#define RSMP_TAP      (&rsmp_tap_host)
#endif

static uint8_t  rsmp_slot_idx[4][64];   /* 0 = stock pack sample, 1..RSMP_POOL_MAX = pool entry */
static uint8_t  rsmp_proj_list[RSMP_PROJ_MAX][4]; /* per-project [tag=(d<<6)|s, sid_lo, sid_hi, norm_q4] */
static uint8_t  rsmp_proj_cnt;
static uint8_t  rsmp_load_idx;
static uint8_t  rsmp_load_pending;
static uint8_t  rsmp_load_active;
static uint16_t rsmp_next_id;
static uint16_t rsmp_active_sid;
static uint8_t  rsmp_active_norm_q4;
static uint32_t rsmp_dsp_cur[4][2];     /* shadow of Core 0 X:$36EC..$36F3 [addr, len] */
static uint8_t  rsmp_ov_dirty;          /* bitmask of drum tracks (0..3) needing mailbox sync */
static uint8_t  rsmp_par_push_mask;     /* bitmask of drum tracks needing stock Pitch/Decay/SE push */
static uint8_t  rsmp_rec_orig_par[4];   /* [pitch, decay, start, end] snapshot at count-in start */
static uint32_t rsmp_sdram_base;
static uint32_t rsmp_sdram_cursor;
static uint32_t rsmp_max_samples;
static uint32_t rsmp_hold_start_ms;
static uint32_t rsmp_ci_start_ms;
static uint32_t rsmp_rec_samples;
static uint32_t rsmp_ul_sdram_addr;
static uint32_t rsmp_ul_bytes_rem;
static uint32_t rsmp_ul_chunk_bytes;
static uint32_t rsmp_flash_end_ms;
static uint32_t rsmp_clr_swal;
static uint16_t rsmp_beat_ms;
static uint8_t  rsmp_state;
static uint8_t  rsmp_ul_sub;
static uint8_t  rsmp_hold_active;
static uint8_t  rsmp_hold_swallow_rel;
static uint8_t  rsmp_hold_drum;
static uint8_t  rsmp_passthrough;
static uint8_t  rsmp_stop_req;
static uint8_t  rsmp_stop_wait;
static uint8_t  rsmp_target_slot;
static uint8_t  rsmp_target_drum;
static uint8_t  rsmp_fil_open;
static uint8_t  rsmp_pack_seen;
static uint8_t  rsmp_flash_kind;   /* 0=none, 1=ok green, 2=err red, 3=clear white */
static uint8_t  rsmp_flash_pad;
static uint8_t  rsmp_bulk_active;
static uint32_t rsmp_sd_req[18];
static uint32_t rsmp_sd_pending_take;
static uint32_t rsmp_stop_ms;
static uint32_t rsmp_ul_pos;
static uint32_t rsmp_ul_dma_bytes;
static uint32_t rsmp_ul_sub_off;
static uint32_t rsmp_ul_chunk_samples;
static uint32_t rsmp_ul_dma_addr;
static uint32_t rsmp_ul_dma_off;
static uint32_t rsmp_ul_sub_take;
static int16_t  rsmp_ul_prev[2];
static int16_t  rsmp_ul_guard_prev[2];
static uint8_t  rsmp_ul_guard_pending;
static uint8_t  rsmp_ul_err;
static uint32_t rsmp_rec_peak;
static uint32_t rsmp_norm_q8;
static uint32_t rsmp_ul_read_pos;
static int32_t  rsmp_dc_x;
static int32_t  rsmp_dc_y;
static uint8_t  rsmp_scan_idx;
static uint8_t  rsmp_rec_sub;
static uint8_t  rsmp_sd_op;
static uint8_t  rsmp_need_close;
static volatile uint8_t  rsmp_sd_busy;
static volatile uint8_t  rsmp_sd_done;
static volatile uint32_t rsmp_sd_rc;
static volatile uint8_t  rsmp_dsp_cmd;
static volatile uint8_t  rsmp_dsp_next_cmd;

static void rsmp_ov_clear_all(uint32_t mark_dirty, uint32_t restore_par);
static void rsmp_sync_drum_dsp(uint32_t d);
static void rsmp_flush_pad_params(uint32_t d);
static uint8_t pack_current_id(void);

static void rsmp_reset_all(void)
{
    rsmp_tap_t *tap = RSMP_TAP;
    tap->req = 0u;
    tap->active = 0u;
    tap->wr_idx = 0u;
    tap->rd_idx = 0u;
    tap->overruns = 0u;
    tap->cap_slot = 0u;
    tap->cap_armed = 0u;
    tap->magic = RSMP_TAP_MAGIC;
    rsmp_state = RSMP_IDLE;
    rsmp_rec_sub = RSMP_REC_IDLE;
    rsmp_ul_sub = RSMP_UL_IDLE;
    rsmp_load_active = 0u;
    rsmp_hold_active = 0u;
    rsmp_hold_swallow_rel = 0u;
    rsmp_passthrough = 0u;
    rsmp_stop_req = 0u;
    rsmp_stop_wait = 0u;
    rsmp_par_push_mask = 0u;
    rsmp_dsp_cmd = RSMP_DSP_NONE;
    rsmp_dsp_next_cmd = RSMP_DSP_NONE;
    rsmp_bulk_active = 0u;
    rsmp_fil_open = 0u;
    rsmp_beat_ms = 500u;
    rsmp_clr_swal = 0u;
    rsmp_sd_pending_take = 0u;
    rsmp_stop_ms = 0u;
    rsmp_ul_pos = 0u;
    rsmp_ul_dma_bytes = 0u;
    rsmp_ul_sub_off = 0u;
    rsmp_ul_chunk_samples = 0u;
    rsmp_ul_dma_addr = 0u;
    rsmp_ul_dma_off = 0u;
    rsmp_ul_sub_take = 0u;
    rsmp_ul_prev[0] = 0;
    rsmp_ul_prev[1] = 0;
    rsmp_ul_guard_prev[0] = 0;
    rsmp_ul_guard_prev[1] = 0;
    rsmp_ul_guard_pending = 0u;
    rsmp_ul_err = 0u;
    rsmp_rec_peak = 0u;
    rsmp_norm_q8 = 256u;
    rsmp_ul_read_pos = 0u;
    rsmp_dc_x = 0;
    rsmp_dc_y = 0;
    rsmp_scan_idx = 0u;
    rsmp_sd_op = 0u;
    rsmp_need_close = 0u;
    rsmp_sd_busy = 0u;
    rsmp_sd_done = 0u;
    rsmp_sd_rc = 0u;
}

#ifndef HOST_TEST
/* Circuit Tracks Mixer view's track-0 mute byte (Synth 1). */
#define MIX_VIEW_ADDR 0x200447D4u
#define PARAM_GET ((fn_param_get_t)0x0803542Du)
typedef const uint8_t *(*fn_param_get_t)(void *store, uint32_t index);
static uint8_t mixer_mute_seen;
static uint8_t mixer_mute_synced;

#define PFX_DSP_CTRL_X   0x3700u
#define PFX_RAM_HELD     0x20046032u
#define PFX_RAM_LATCH    0x20046033u
#define PFX_RAM_TIME     0x20046034u
static uint32_t pfx_shadow;
static uint8_t  dub_throw_active;
static uint8_t  dub_throw_idx;
static const uint16_t STOCK_DLY_SEND_X[8] = {
    0x00E7u, 0x00E8u, 0x00ACu, 0x00B6u, 0x00C0u, 0x00CAu, 0x00E9u, 0x00EAu
};
static uint8_t stock_param_get(uint32_t grp, uint32_t idx);
#define STOCK_S1_MODE (*((volatile const uint8_t *)0x20046035u) != 0u)

static uint32_t compute_pfx_ctrl(uint8_t held, uint8_t latch, uint8_t last_time)
{
    uint32_t active = (uint32_t)(held | latch) & 0x7Fu;
    uint32_t tmask = active & 0x0Fu;
    uint32_t tmode = 0u;
    if ((tmask & 0x03u) == 0x03u) {
        tmode = 3u; /* 1/32 Hyper-Roll chord (Pads 25 + 26) */
    } else if (tmask != 0u) {
        if (last_time >= 1u && last_time <= 4u && (tmask & (1u << (last_time - 1u)))) {
            tmode = (last_time <= 2u) ? (uint32_t)last_time : (uint32_t)(last_time + 1u);
        } else if (tmask & 0x08u) {
            tmode = 5u;
        } else if (tmask & 0x04u) {
            tmode = 4u;
        } else if (tmask & 0x02u) {
            tmode = 2u;
        } else {
            tmode = 1u;
        }
    }
    return (tmode & 0x07u) | (active & 0x70u) | (active << 8);
}

static void sync_warps_mixer_mute(void)
{
    uint32_t table = *((volatile const uint32_t *)(uintptr_t)(MIX_VIEW_ADDR + 0x68u));
    uint32_t store = table ? *((volatile const uint32_t *)(uintptr_t)table) : 0u;
    const uint8_t *value = store ? PARAM_GET((void *)(uintptr_t)store, 0u) : NULL;
    uint8_t muted = value ? (*value != 0u) : 0u;

    if (!mixer_mute_synced || muted != mixer_mute_seen) {
        mixer_mute_seen = muted;
        mixer_mute_synced = 1u;
        warps_set_mixer_muted(muted);
        warps_dirty = 1u;
    }
}
#else
#define STOCK_S1_MODE (0)
#endif

#ifndef HOST_TEST
__attribute__((section(".entry"), naked, used))
void _dual_engine_vectors(void)
{
    __asm__ volatile(
        ".syntax unified\n\t"
        "b.w de_init\n\t"
        "b.w de_note_event\n\t"
        "b.w de_knob\n\t"
        "b.w de_render_block32\n\t"
        "b.w de_load_preset\n\t"
        "b.w de_sync_dsp\n\t"
        "b.w de_midi_cc\n\t"
        "b.w de_project_save\n\t"
        "b.w de_project_load\n\t"
        "b.w de_sd_preset_op\n\t"
        "b.w de_sd_storage_exec\n\t"
        "b.w de_telemetry_poll\n\t"
        "b.w de_telemetry_rx\n\t"
        "b.w de_pack_components\n\t"
        "b.w de_auto_event\n\t"
        "b.w de_rsmp_event\n\t"
    );
}

__attribute__((used))
void *memset(void *dst, int c, size_t n)
{
    uint8_t *d = (uint8_t *)dst;
    uint8_t v = (uint8_t)c;
    if ((((uintptr_t)d & 3u) == 0u) && n >= 4u) {
        uint32_t w = (uint32_t)v * 0x01010101u;
        uint32_t *dw = (uint32_t *)d;
        while (n >= 4u) {
            *dw++ = w;
            n -= 4u;
        }
        d = (uint8_t *)dw;
    }
    while (n--) *d++ = v;
    return dst;
}

__attribute__((used))
void *memcpy(void *dst, const void *src, size_t n)
{
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    if (((((uintptr_t)d | (uintptr_t)s) & 3u) == 0u) && n >= 4u) {
        uint32_t *dw = (uint32_t *)d;
        const uint32_t *sw = (const uint32_t *)s;
        while (n >= 4u) {
            *dw++ = *sw++;
            n -= 4u;
        }
        d = (uint8_t *)dw;
        s = (const uint8_t *)sw;
    }
    while (n--) *d++ = *s++;
    return dst;
}
#endif

#ifndef HOST_TEST
extern uint8_t __bss_start[];
extern uint8_t __bss_end[];
#endif

static uint32_t dsp_addr_of(uint32_t idx)
{
    if (idx < 31u) {
        return 0x3361u + idx; /* W_ALGO .. W_MUTE */
    }
    if (idx < 34u) {
        return 0x3340u + (idx - 31u); /* W_DOP_POS, W_DRUM_TAP_R1, W_RSVD0 */
    }
    if (idx < WARPS_STATE_WORDS) {
        uint32_t u = idx - 34u;
        uint32_t v = u / 6u;
        uint32_t off = u - v * 6u;
        /* Skip +2 (WV_SEEN, owned by DSP) */
        return 0x3380u + 32u * v + (off >= 2u ? off + 1u : off);
    }
    if (idx == WARPS_STATE_WORDS) {
        return 0x3501u; /* LXR_VOLUME */
    }
    {
        uint32_t u = idx - (WARPS_STATE_WORDS + 1u);
        uint32_t v = u / 36u;
        uint32_t off = u - v * 36u;
        /* Skip +1 (LV_SEEN, owned by DSP) */
        return 0x3520u + 56u * v + (off >= 1u ? off + 1u : off);
    }
}

static int lxr_slot_params_clean(uint32_t base)
{
    uint32_t off;
    for (off = 1u; off < 36u; off++) {
        if ((dsp_cur[base + off] & 0xFFFFFFu) != dsp_shadow[base + off])
            return 0;
    }
    return 1;
}

void lxr_mark_all_dirty(void);
extern uint16_t lxr_mute_mask;
#define BSS_SENTINEL 0x57353135u
static uint8_t web_trk_ovr;
static uint8_t prev_hw_trk;
static uint32_t bss_sentinel;
static uint32_t sd_scan_ms;
static uint8_t sd_scan_tried;

static void drum_pad_reset_all(void);

__attribute__((used))
void de_init(void)
{
    uint32_t i;
#ifndef HOST_TEST
    memset(__bss_start, 0, (size_t)(__bss_end - __bss_start));
#endif
    dsp_boot_idx = 0u;
    dsp_rr_cursor = 0u;
    sync_last_ms = 0u;
    warps_dirty = 1u;
    lxr_dirty = 1u;
    pending_tx = 0u;
    sync_has_tick = 0u;
    memset(drum_se_raw, 0, sizeof(drum_se_raw));
    memset(drum_se_ui, 0, sizeof(drum_se_ui));
    /* "No trim" defaults: start = 0, end = full (127 UI / raw). The end slot
     * must default here so the telemetry echo matches the page's boot state
     * and an untouched end slot streams its full value once a drum becomes
     * user-set (otherwise touching Start alone would stream End = 0). */
    for (i = 0u; i < 4u; i++) {
        drum_se_ui[i][0]  = 0u;
        drum_se_ui[i][1]  = 127u;
        drum_se_raw[i][0] = 0u;
        drum_se_raw[i][1] = 0x7FFFFFu;
    }
    drum_se_set = 0u;
    drum_se_dirty = 0u;
    auto_map_reset();
#ifndef HOST_TEST
    pfx_shadow = 0xFFFFFFFFu;
    dub_throw_active = 0u;
    dub_throw_idx = 8u;
#endif
    warps_init();
    lxr_init();
    web_trk_ovr = 0xFFu;
    prev_hw_trk = 0xFFu;
    sd_scan_ms = 0u;
    sd_scan_tried = 0u;
    rsmp_sdram_base = 0u;
    rsmp_sdram_cursor = 0u;
    rsmp_max_samples = 0u;
    rsmp_pack_seen = 0u;
    rsmp_flash_kind = 0u;
    rsmp_par_push_mask = 0u;
    rsmp_proj_cnt = 0u;
    rsmp_load_idx = 0u;
    rsmp_load_pending = 0u;
    rsmp_load_active = 0u;
    rsmp_next_id = 0u;
    rsmp_active_sid = 0u;
    rsmp_active_norm_q4 = 0u;
    memset(rsmp_proj_list, 0, sizeof(rsmp_proj_list));
    memset(DRUM_PAD_META, 0, sizeof(drum_pad_meta_t));
    rsmp_ov_clear_all(0u, 0u);
    drum_pad_reset_all();
    rsmp_reset_all();
    bss_sentinel = BSS_SENTINEL;
}

static inline void ensure_bss_init(void)
{
    if (bss_sentinel != BSS_SENTINEL)
        de_init();
}

__attribute__((used))
void de_note_event(uint32_t track, uint32_t note, uint32_t vel)
{
    ensure_bss_init();
    if (STOCK_S1_MODE && track == 0u) return;
    if (track == 0u) {
        if (vel > 0u) warps_note_on((uint8_t)note, (uint8_t)vel);
        else warps_note_off((uint8_t)note);
        warps_dirty = 1u;
    } else if (track == 1u) {
        lxr_note_event((uint8_t)note, (uint8_t)vel);
        lxr_dirty = 1u;
    }
}

static uint8_t stock_param_get(uint32_t grp, uint32_t idx);
static void    stock_param_set(uint32_t grp, uint32_t idx, uint32_t val);
static uint8_t stock_drum_get(uint32_t idx);

/* Per-pad, per-track defaults: [vol, pitch, decay, dist, eq, start, end]. */
static const uint8_t DRUM_PAD_DEF[7] = { 100u, 64u, 64u, 0u, 64u, 0u, 127u };

static void drum_pad_reset_all(void)
{
    uint32_t d, s, k;
    drum_pad_meta_t *meta = DRUM_PAD_META;
    for (d = 0u; d < 4u; d++) {
        meta->mod[d][0] = 0u;
        meta->mod[d][1] = 0u;
        meta->cur_slot[d] = 0xFFu;
        meta->seeded[d] = 0u;
        for (s = 0u; s < 64u; s++) {
            for (k = 0u; k < 7u; k++)
                DRUM_PAD_PAR[d][s][k] = DRUM_PAD_DEF[k];
        }
    }
    meta->sync_guard = 0u;
}

static inline uint32_t drum_pad_is_mod(uint32_t d, uint32_t s)
{
    return (DRUM_PAD_META->mod[d][s >> 5] >> (s & 31u)) & 1u;
}

static inline void drum_pad_set_mod(uint32_t d, uint32_t s)
{
    DRUM_PAD_META->mod[d][s >> 5] |= 1u << (s & 31u);
}

static void drum_pad_ensure_seeded(uint32_t d, uint32_t slot)
{
    drum_pad_meta_t *meta = DRUM_PAD_META;
    d &= 3u;
    slot &= 63u;
    if (meta->seeded[d] != 0u) return;
    meta->seeded[d] = 1u;
    if (!drum_pad_is_mod(d, slot)) {
        uint32_t live = 0u;
#ifndef HOST_TEST
        live = (*(volatile const uint32_t *)0x200069B0u != 0u) ? 1u : 0u;
#else
        live = 1u;
#endif
        if (live) {
            uint32_t k;
            for (k = 0u; k < 5u; k++)
                DRUM_PAD_PAR[d][slot][k] = stock_drum_get(7u * d + 1u + k) & 127u;
            DRUM_PAD_PAR[d][slot][5] = drum_se_ui[d][0] & 127u;
            DRUM_PAD_PAR[d][slot][6] = drum_se_ui[d][1] & 127u;
        }
        meta->cur_slot[d] = (uint8_t)slot;
    } else {
        /* Restored from WL51 DP chunk: force drum_pad_switch to push values to stock & DSP */
        meta->cur_slot[d] = 0xFFu;
    }
}

static void drum_pad_switch(uint32_t d, uint32_t new_slot)
{
    drum_pad_meta_t *meta = DRUM_PAD_META;
    uint32_t k;
    const uint8_t *p;
    d &= 3u;
    new_slot &= 63u;
    if (meta->sync_guard != 0u) return;
    drum_pad_ensure_seeded(d, new_slot);
    if (meta->cur_slot[d] == (uint8_t)new_slot) return;
    meta->cur_slot[d] = (uint8_t)new_slot;
    rsmp_ov_dirty |= (uint8_t)(1u << d);
    meta->sync_guard = 1u;
    p = DRUM_PAD_PAR[d][new_slot];
    for (k = 0u; k < 5u; k++) {
        uint32_t idx = 7u * d + 1u + k;
        if ((stock_drum_get(idx) & 127u) != p[k])
            stock_param_set(0x10u, idx, p[k]);
    }
    if (drum_se_ui[d][0] != p[5] || drum_se_ui[d][1] != p[6]) {
        drum_se_ui[d][0]  = p[5] & 127u;
        drum_se_ui[d][1]  = p[6] & 127u;
        drum_se_raw[d][0] = drum_se_to_q23(0u, drum_se_ui[d][0]);
        drum_se_raw[d][1] = drum_se_to_q23(1u, drum_se_ui[d][1]);
        drum_se_set |= (uint8_t)(1u << d);
        drum_se_dirty = 1u;
    }
    telem_force = 1u;
    meta->sync_guard = 0u;
}

static void drum_pad_record_edit(uint32_t d, uint32_t field, uint32_t val)
{
    drum_pad_meta_t *meta = DRUM_PAD_META;
    uint32_t slot;
    d &= 3u;
    if (meta->sync_guard != 0u || field >= 7u) return;
    slot = (uint32_t)stock_drum_get(7u * d) & 63u;
    drum_pad_ensure_seeded(d, slot);
    if (meta->cur_slot[d] != (uint8_t)slot)
        drum_pad_switch(d, slot);
    DRUM_PAD_PAR[d][slot][field] = (uint8_t)(val & 127u);
    drum_pad_set_mod(d, slot);
}

__attribute__((used))
uint8_t de_knob(uint32_t track, int32_t page, uint32_t voice, uint32_t knob, int32_t delta, uint32_t shift)
{
    ensure_bss_init();
    if (STOCK_S1_MODE && track == 0u) return 0u;
    if (track == 0u) {
        if (delta != 0) warps_dirty = 1u;
        return warps_knob((int8_t)page, (uint8_t)knob, delta, (uint8_t)shift);
    }
    if (track == 1u) {
        if (delta != 0) lxr_dirty = 1u;
        return lxr_knob((int8_t)page, (uint8_t)voice, (uint8_t)knob, delta, (uint8_t)shift);
    }
    if (track >= 4u && track <= 7u) {
        uint32_t d = track - 4u;
        uint32_t pad_slot = (uint32_t)stock_drum_get(7u * d) & 63u;
        int32_t step = delta * (shift ? 1 : 2);
        drum_pad_switch(d, pad_slot);
        if (knob == 0u) {
            int32_t v = (int32_t)stock_drum_get(7u * d + 1u);
            if (delta != 0) {
                v += step;
                if (v < 0) v = 0;
                if (v > 127) v = 127;
                drum_pad_record_edit(d, 0u, (uint32_t)v);
                stock_param_set(0x10u, 7u * d + 1u, (uint32_t)v);
                telem_force = 1u;
            }
            return (uint8_t)v;
        }
        if (knob == 2u || knob == 4u) {
            uint32_t slot = (knob == 2u) ? 0u : 1u;
            int32_t v = (int32_t)drum_se_ui[d][slot];
            if (delta != 0) {
                v += step;
                if (v < 0) v = 0;
                if (v > 127) v = 127;
                drum_se_ui[d][slot]  = (uint8_t)v;
                drum_se_raw[d][slot] = drum_se_to_q23(slot, (uint32_t)v);
                drum_se_set |= (uint8_t)(1u << d);
                drum_se_dirty = 1u;
                drum_pad_record_edit(d, 5u + slot, (uint32_t)v);
                telem_force = 1u;
            }
            return drum_se_ui[d][slot];
        }
    }
    return 0;
}

__attribute__((used))
void de_load_preset(uint32_t track, uint32_t preset_idx)
{
    ensure_bss_init();
    if (STOCK_S1_MODE && track == 0u) return;
    if (track == 0u) {
        warps_load_preset(preset_idx);
        warps_dirty = 1u;
    } else if (track == 1u) {
        lxr_load_kit((uint8_t)preset_idx);
        lxr_dirty = 1u;
    }
}

__attribute__((used))
uint32_t de_render_block32(uint8_t *out_be24)
{
    (void)out_be24;
    return 0u;
}

__attribute__((used))
uint32_t de_auto_event(uint32_t op, uint32_t track, uint32_t arg2, uint32_t arg3)
{
    ensure_bss_init();
    if (op == 4u) {
        /* Drum sample select / Sample Flip: track=drum(0..3), arg2=new_slot(0..63) */
        drum_pad_switch(track & 3u, arg2 & 63u);
        return 0u;
    }
    if (op == 5u) {
        /* Live Drum stock knob/CC edit: track=drum(0..3), arg2=field(0..4), arg3=val7 */
        drum_pad_record_edit(track & 3u, arg2, arg3 & 127u);
        return 0u;
    }
    if (op == 6u) {
        /* Pre-trigger zero-latency Drum sync before stock 0x08051B54 voice trigger */
        uint32_t d = track & 3u;
        uint32_t slot = (uint32_t)stock_drum_get(7u * d) & 63u;
        if (rsmp_par_push_mask & (1u << d))
            rsmp_flush_pad_params(d);
        drum_pad_switch(d, slot);
        rsmp_sync_drum_dsp(d);
#ifndef HOST_TEST
        if (!(*(volatile const uint8_t *)0x2004600Eu) &&
            !(*(volatile const uint8_t *)0x20046012u) &&
            (drum_se_set & (1u << d))) {
            typedef void (*fn_wx_t)(uint32_t core, uint32_t val_shl8, uint32_t addr);
            *(volatile uint16_t *)0x20003D00u = 0xFFFFu;
            ((fn_wx_t)0x080292F9u)(0u, (drum_se_raw[d][0] & 0xFFFFFFu) << 8, DRUM_SE_DSP_BASE + 2u * d);
            ((fn_wx_t)0x080292F9u)(0u, (drum_se_raw[d][1] & 0xFFFFFFu) << 8, DRUM_SE_DSP_BASE + 2u * d + 1u);
        }
#endif
        return 0u;
    }
    if (op == 7u) {
        /* UI/LED Drum pad focus sync */
        uint32_t d = track & 3u;
        uint32_t slot = (uint32_t)stock_drum_get(7u * d) & 63u;
        drum_pad_switch(d, slot);
        return 0u;
    }
    if (track > 1u || (STOCK_S1_MODE && track == 0u)) return 0u;
    if (op == 0u) {
        /* Record: bind lane to active (page, voice, shift) and return raw 7-bit engine value */
        uint32_t knob  = arg2 & 7u;
        uint32_t voice = (track == 1u) ? ((arg2 >> 8) & 0x0Fu) : 0u;
        uint32_t shift = (arg2 >> 16) & 1u;
        int32_t  pg    = (int32_t)arg3;
        int32_t  min_p = (track == 0u) ? -1 : -2;
        if (pg < min_p) pg = min_p;
        if (pg > 2)     pg = 2;
        auto_map[track][knob] = (uint8_t)(((uint32_t)(pg + 2) & 7u) | (voice << 3) | (shift << 7));
        if (track == 0u)
            return (uint32_t)(warps_get_knob_raw((int8_t)pg, (uint8_t)knob, (uint8_t)shift) & 0x7Fu);
        return (uint32_t)(lxr_get_knob_raw((int8_t)pg, (uint8_t)voice, (uint8_t)knob) & 0x7Fu);
    }
    if (op == 1u) {
        /* Clear: reset lane binding to Page 0, Voice 0, unshifted */
        uint32_t knob = arg2 & 7u;
        auto_map[track][knob] = 0x02u;
        return 0u;
    }
    if (op == 2u) {
        /* Sequencer automation playback (channel 2 of stock router core) */
        uint32_t knob  = arg2 & 7u;
        uint8_t  val7  = (uint8_t)(arg3 & 0x7Fu);
        uint8_t  m     = auto_map[track][knob];
        int32_t  pg    = (int32_t)(m & 7u) - 2;
        int32_t  min_p = (track == 0u) ? -1 : -2;
        uint8_t  voice = (track == 1u) ? (uint8_t)((m >> 3) & 0x0Fu) : 0u;
        uint8_t  shift = (uint8_t)((m >> 7) & 1u);
        if (pg < min_p) pg = min_p;
        if (pg > 2)     pg = 2;
        if (track == 0u) {
            warps_set_knob_raw((int8_t)pg, (uint8_t)knob, val7, shift);
            warps_dirty = 1u;
        } else {
            lxr_set_knob_raw((int8_t)pg, voice, (uint8_t)knob, val7, shift);
            lxr_dirty = 1u;
        }
        return 1u;
    }
    return 0u;
}

__attribute__((used))
uint32_t de_midi_cc(uint32_t track, uint32_t cc, uint32_t val, uint32_t aux)
{
    uint32_t r = 0u;
    ensure_bss_init();
    if (STOCK_S1_MODE && track == 0u) return 0u;
    if (track == 0u) {
        r = warps_midi_cc((uint8_t)cc, (uint8_t)val, (int8_t)(aux & 0xFFu));
        if (r != 0u) warps_dirty = 1u;
    } else if (track == 1u) {
        r = lxr_midi_cc((uint8_t)cc, (uint8_t)val, (int8_t)((aux >> 8) & 0xFFu), (uint8_t)(aux & 0x0Fu));
        if (r != 0u) lxr_dirty = 1u;
    }
    return r;
}

/* Fills up to max_pairs of (addr_with_yspace, val24) into out_pairs[2*i, 2*i+1].
 * bit 15 of addr targets Core 0 Y-RAM (LUT_SVF_G at Y:$3930..$39B8). */
__attribute__((used))
uint32_t de_sync_dsp(uint32_t *out_pairs, uint32_t max_pairs)
{
    uint32_t n = 0u, i, s, vidx;
    uint32_t tick_changed = 0u, do_w, do_l;

    if (max_pairs == 0u) return 0u;
    ensure_bss_init();

#ifndef HOST_TEST
    /* Probe readback (web SysEx cmd 0x08): runs at the top of the tick —
     * same svc context as the watchdog's own DSP_READ_X calls — so the
     * result reflects Core 0 state before this tick's pairs are streamed.
     * de_telemetry_poll publishes the low/mid result bytes via pkt[24]/[32]
     * and telem_force guarantees the packet actually goes out. */
    if (probe_read_pending) {
        probe_read_pending = 0u;
        {
            uint32_t (*read_x)(uint32_t, uint32_t) =
                (uint32_t (*)(uint32_t, uint32_t))(uintptr_t)DSP_READ_X_ADDR;
            /* dsp_read_x returns the 24-bit Core 0 word MSB-aligned (bits [31:8],
             * low byte unused) — same layout the write path expects (the hook
             * pre-shifts val<<8 for DSP_WRITE_X). Verified against stock callers:
             * 0x08021814 and 0x080290FA both do lsrs #8 on the result, and the
             * busy-poll loops compare against 0x80000000 (bit 31 only reachable
             * in the MSB-aligned layout). >> 8 recovers the bare word. */
            probe_result = (read_x(0u, probe_read_addr) >> 8) & 0xFFFFFFu;
        }
        probe_result_valid = 1u;
        telem_force = 1u;
    }
#endif

#ifndef HOST_TEST
    /* If c_bulk_leave reset O_RING_INIT (0x20046011) to 0 after a sample-pack upload or
     * DSP Mode-1 -> Mode-0 reload, re-stream LUTs, mailbox state, and magic words from 0. */
    if (*((volatile const uint8_t *)0x20046011u) == 0u && dsp_boot_idx == BOOT_DONE) {
        dsp_boot_idx = 0u;
        pfx_shadow = 0xFFFFFFFFu;
        dub_throw_active = 0u;
        dub_throw_idx = 8u;
        lxr_mark_all_dirty();
        /* Core 0 reload cleared X:$3730..$3737 and X:$36EC..$36F3: re-stream every user-set drum. */
        drum_se_dirty = drum_se_set ? 1u : 0u;
        memset(rsmp_dsp_cur, 0, sizeof(rsmp_dsp_cur));
        rsmp_ov_dirty = 0x0Fu;
    }
#endif

    while (dsp_boot_idx < BOOT_DONE && n < max_pairs) {
        if (dsp_boot_idx < BOOT_LUT_SINE_END) {
            uint32_t k = dsp_boot_idx++;
            out_pairs[2u * n]      = 0x3D00u + k;
            out_pairs[2u * n + 1u] = warps_lut_sine_q23(k) & 0xFFFFFFu;
            n++;
        } else if (dsp_boot_idx < BOOT_LUT_TANH_END) {
            uint32_t k = (dsp_boot_idx++) - BOOT_LUT_SINE_END;
            out_pairs[2u * n]      = 0x3E00u + k;
            out_pairs[2u * n + 1u] = warps_lut_tanh_q23(k) & 0xFFFFFFu;
            n++;
        } else if (dsp_boot_idx < BOOT_LUT_SVF_END) {
            uint32_t k = (dsp_boot_idx++) - BOOT_LUT_TANH_END;
            out_pairs[2u * n]      = 0x8000u | (0x3930u + k); /* Y:$3930..$39B8 */
            out_pairs[2u * n + 1u] = warps_lut_svf_g_q19(k) & 0xFFFFFFu;
            n++;
        } else if (dsp_boot_idx < BOOT_STATE_END) {
            uint32_t k = dsp_boot_idx - BOOT_LUT_SVF_END;
            if (k == 0u) {
                lxr_mark_all_dirty();
                if (STOCK_S1_MODE) {
                    lxr_fill_dsp_state(&dsp_cur[WARPS_STATE_WORDS]);
                    dsp_boot_idx = BOOT_LUT_SVF_END + WARPS_STATE_WORDS;
                    continue;
                }
                warps_fill_dsp_state(&dsp_cur[0]);
                lxr_fill_dsp_state(&dsp_cur[WARPS_STATE_WORDS]);
            }
            dsp_boot_idx++;
            dsp_shadow[k]          = dsp_cur[k] & 0xFFFFFFu;
            out_pairs[2u * n]      = dsp_addr_of(k);
            out_pairs[2u * n + 1u] = dsp_shadow[k];
            n++;
        } else {
            if (STOCK_S1_MODE) {
                out_pairs[2u * n]      = 0x3500u;
                out_pairs[2u * n + 1u] = 0xAA55AAu;
                n++;
            } else {
                /* Arm W_MAGIC (0x3360 = 0x55AA55) and LXR_MAGIC (0x3500 = 0xAA55AA) together */
                if (n + 2u > max_pairs) break;
                out_pairs[2u * n]      = 0x3360u;
                out_pairs[2u * n + 1u] = 0x55AA55u;
                n++;
                out_pairs[2u * n]      = 0x3500u;
                out_pairs[2u * n + 1u] = 0xAA55AAu;
                n++;
            }
            dsp_boot_idx = BOOT_DONE;
            warps_dirty = 0u;
            lxr_dirty = 0u;
            pending_tx = 0u;
        }
    }

    if (dsp_boot_idx < BOOT_DONE || n >= max_pairs)
        return n;

    /* Probe write (web SysEx cmd 0x06): highest priority — emit the staged
     * raw X-space write before every other pair this tick. */
    if (probe_write_pending) {
        probe_write_pending = 0u;
        out_pairs[2u * n]      = probe_write_addr & 0xFFFFFFu;
        out_pairs[2u * n + 1u] = probe_write_val & 0xFFFFFFu;
        n++;
    }

#ifndef HOST_TEST
    {
        uint32_t cur_ms = *((volatile const uint32_t *)0x2000081Cu);
        if (cur_ms != 0u) {
            if (!sync_has_tick || cur_ms != sync_last_ms) {
                sync_has_tick = 1u;
                sync_last_ms = cur_ms;
                tick_changed = 1u;
            }
        }
    }
#else
    tick_changed = 1u;
#endif

    #ifndef HOST_TEST
    if (!STOCK_S1_MODE) sync_warps_mixer_mute();
    {
        uint8_t held  = *((volatile const uint8_t *)(uintptr_t)PFX_RAM_HELD);
        uint8_t latch = *((volatile const uint8_t *)(uintptr_t)PFX_RAM_LATCH);
        uint8_t ptime = *((volatile const uint8_t *)(uintptr_t)PFX_RAM_TIME);
        uint32_t ctrl = compute_pfx_ctrl(held, latch, ptime);
        if (STOCK_S1_MODE) {
            uint8_t throw_on = ((ctrl & 0x40u) != 0u) ? 1u : 0u;
            ctrl &= ~0x4040u;
            if (throw_on != dub_throw_active) {
                dub_throw_active = throw_on;
                dub_throw_idx = 0u;
            }
            while (dub_throw_idx < 8u && n < max_pairs) {
                uint32_t i_tx = dub_throw_idx++;
                uint32_t base_v = stock_param_get(0x20u, 0x0Bu + i_tx);
                uint32_t send_v = dub_throw_active ? (base_v > 108u ? base_v : 108u) : base_v;
                out_pairs[2u * n]      = (uint32_t)STOCK_DLY_SEND_X[i_tx];
                out_pairs[2u * n + 1u] = (send_v & 127u) << 14;
                n++;
            }
        }
        if (ctrl != pfx_shadow && n < max_pairs) {
            pfx_shadow = ctrl;
            out_pairs[2u * n]      = PFX_DSP_CTRL_X;
            out_pairs[2u * n + 1u] = ctrl;
            n++;
        }
    }
    {
        /* Shift+pad drum mute mask (RAM_STATE 0x20046036): push LV_VOL gate
         * on change so muted drums go silent (and unmuted ones resume). */
        uint16_t mm = (uint16_t)*((volatile const uint16_t *)0x20046036u);
        if (mm != lxr_mute_shadow) {
            lxr_mute_shadow = mm;
            lxr_mute_mask   = mm;
            lxr_dirty       = 1u;
            lxr_mark_all_dirty();
        }
    }
    #endif

    /* Per-drum sample start/end (hardware K3/K5 & web SysEx cmd 0x05):
     * stream normalized Q23 [start, end] pairs to X:$3730..$3737, read by
     * drum_se_hook at P:$20D7. Stock X:$00A3 and X:$1D8D stay untouched. */
    if (drum_se_dirty) {
        drum_se_dirty = 0u;
        for (i = 0u; i < 4u; i++) {
            if (!(drum_se_set & (1u << i))) continue;
            if (n + 2u > max_pairs) {
                drum_se_dirty = 1u; /* out of room: retry next sync tick */
                break;
            }
            out_pairs[2u * n]      = DRUM_SE_DSP_BASE + 2u * i;      /* start_q23 */
            out_pairs[2u * n + 1u] = drum_se_raw[i][0] & 0xFFFFFFu;
            n++;
            out_pairs[2u * n]      = DRUM_SE_DSP_BASE + 2u * i + 1u; /* end_q23 */
            out_pairs[2u * n + 1u] = drum_se_raw[i][1] & 0xFFFFFFu;
            n++;
        }
    }

    do_w = (!STOCK_S1_MODE && (warps_dirty || (tick_changed && warps_has_active_lfo()))) ? 1u : 0u;
    do_l = (lxr_dirty || (tick_changed && lxr_has_active_mod())) ? 1u : 0u;
    if (!do_w && !do_l && !pending_tx)
        return n;

    if (do_w) {
        if (warps_dirty) {
            warps_fill_dsp_state(&dsp_cur[0]);
            warps_dirty = 0u;
        } else {
            warps_update_lfo_state(&dsp_cur[0]);
        }
    }
    if (do_l) {
        lxr_fill_dsp_state(&dsp_cur[WARPS_STATE_WORDS]);
        lxr_dirty = 0u;
    }

    /* Pass A1: Shortest-first, zero-split atomic LXR slot flush — smallest dirty slot first so warm/choked
     * hits land immediately; cold stolen slots defer intact to the next tick instead of mutating mid-tail. */
    if ((dsp_cur[WARPS_STATE_WORDS] & 0xFFFFFFu) != dsp_shadow[WARPS_STATE_WORDS] && n < max_pairs) {
        uint32_t v = dsp_cur[WARPS_STATE_WORDS] & 0xFFFFFFu;
        dsp_shadow[WARPS_STATE_WORDS] = v;
        out_pairs[2u * n]             = dsp_addr_of(WARPS_STATE_WORDS);
        out_pairs[2u * n + 1u]        = v;
        n++;
    }
    {
        uint32_t iter;
        uint8_t proc_mask = 0u, defer_mask = 0u;
        for (iter = 0u; iter < 6u && n < max_pairs; iter++) {
            uint32_t best_s = 6u, best_need = 0xFFFFFFFFu;
            for (s = 0u; s < 6u; s++) {
                uint32_t base, trig, need = 1u, off;
                if ((proc_mask | defer_mask) & (1u << s)) continue;
                base = (WARPS_STATE_WORDS + 1u) + 36u * s;
                trig = dsp_cur[base] & 0xFFFFFFu;
                if (trig == dsp_shadow[base]) continue;
                for (off = 1u; off < 36u; off++) {
                    if ((dsp_cur[base + off] & 0xFFFFFFu) != dsp_shadow[base + off]) need++;
                }
                if (need < best_need) {
                    best_need = need;
                    best_s = s;
                }
            }
            if (best_s >= 6u) break;
            {
                uint32_t base = (WARPS_STATE_WORDS + 1u) + 36u * best_s;
                uint32_t trig = dsp_cur[base] & 0xFFFFFFu;
                uint32_t off;
                if (n + best_need <= max_pairs) {
                    proc_mask |= (uint8_t)(1u << best_s);
                    for (off = 1u; off < 36u; off++) {
                        uint32_t v = dsp_cur[base + off] & 0xFFFFFFu;
                        if (v != dsp_shadow[base + off]) {
                            dsp_shadow[base + off] = v;
                            out_pairs[2u * n]      = dsp_addr_of(base + off);
                            out_pairs[2u * n + 1u] = v;
                            n++;
                        }
                    }
                    dsp_shadow[base]       = trig;
                    out_pairs[2u * n]      = dsp_addr_of(base);
                    out_pairs[2u * n + 1u] = trig;
                    n++;
                } else if (n == 0u) {
                    defer_mask |= (uint8_t)(1u << best_s);
                    for (off = 1u; off < 36u && n < max_pairs; off++) {
                        uint32_t v = dsp_cur[base + off] & 0xFFFFFFu;
                        if (v != dsp_shadow[base + off]) {
                            dsp_shadow[base + off] = v;
                            out_pairs[2u * n]      = dsp_addr_of(base + off);
                            out_pairs[2u * n + 1u] = v;
                            n++;
                        }
                    }
                    break;
                } else {
                    defer_mask |= (uint8_t)(1u << best_s);
                    break;
                }
            }
        }
    }

    /* Pass A2: Warps atomic voice flush (off=1..5 before off=0 WV_TRIG) */
    for (vidx = 0u; !STOCK_S1_MODE && vidx < 4u && n < max_pairs; vidx++) {
        uint32_t base = 34u + 6u * vidx;
        uint32_t trig = dsp_cur[base] & 0xFFFFFFu;
        if (trig != dsp_shadow[base]) {
            uint32_t off;
            int clean = 1;
            for (off = 1u; off < 6u && n < max_pairs; off++) {
                uint32_t v = dsp_cur[base + off] & 0xFFFFFFu;
                if (v != dsp_shadow[base + off]) {
                    dsp_shadow[base + off] = v;
                    out_pairs[2u * n]      = dsp_addr_of(base + off);
                    out_pairs[2u * n + 1u] = v;
                    n++;
                }
            }
            for (off = 1u; off < 6u; off++) {
                if ((dsp_cur[base + off] & 0xFFFFFFu) != dsp_shadow[base + off]) clean = 0;
            }
            if (clean && n < max_pairs) {
                dsp_shadow[base]       = trig;
                out_pairs[2u * n]      = dsp_addr_of(base);
                out_pairs[2u * n + 1u] = trig;
                n++;
            }
        }
    }

    /* Pass A3: Remaining high-priority non-trig voice params (skip slots with deferred LV_TRIG) */
    for (vidx = 0u; !STOCK_S1_MODE && vidx < 4u && n < max_pairs; vidx++) {
        uint32_t base = 34u + 6u * vidx;
        uint32_t off;
        for (off = 1u; off < 6u && n < max_pairs; off++) {
            uint32_t idx = base + off;
            uint32_t v = dsp_cur[idx] & 0xFFFFFFu;
            if (v != dsp_shadow[idx]) {
                dsp_shadow[idx]        = v;
                out_pairs[2u * n]      = dsp_addr_of(idx);
                out_pairs[2u * n + 1u] = v;
                n++;
            }
        }
    }
    for (s = 0u; s < 6u && n < max_pairs; s++) {
        uint32_t base = (WARPS_STATE_WORDS + 1u) + 36u * s;
        uint32_t off;
        if ((dsp_cur[base] & 0xFFFFFFu) != dsp_shadow[base]) continue;
        for (off = 1u; off <= 3u && n < max_pairs; off++) {
            uint32_t idx = base + off;
            uint32_t v = dsp_cur[idx] & 0xFFFFFFu;
            if (v != dsp_shadow[idx]) {
                dsp_shadow[idx]        = v;
                out_pairs[2u * n]      = dsp_addr_of(idx);
                out_pairs[2u * n + 1u] = v;
                n++;
            }
        }
        for (off = 29u; off < 36u && n < max_pairs; off++) {
            uint32_t idx = base + off;
            uint32_t v = dsp_cur[idx] & 0xFFFFFFu;
            if (v != dsp_shadow[idx]) {
                dsp_shadow[idx]        = v;
                out_pairs[2u * n]      = dsp_addr_of(idx);
                out_pairs[2u * n + 1u] = v;
                n++;
            }
        }
    }

    /* Pass B: Round-robin scan across all 275 parameters (skip deferred cold LXR slots) */
    if (dsp_rr_cursor >= TOTAL_STATE_WORDS) dsp_rr_cursor = 0u;
    for (i = 0u; i < TOTAL_STATE_WORDS && n < max_pairs; i++) {
        uint32_t idx = dsp_rr_cursor + i;
        uint32_t v;
        if (idx >= TOTAL_STATE_WORDS) idx -= TOTAL_STATE_WORDS;
        if (STOCK_S1_MODE && idx < WARPS_STATE_WORDS) continue;
        v = dsp_cur[idx] & 0xFFFFFFu;
        if (v == dsp_shadow[idx]) continue;
        if (idx >= WARPS_STATE_WORDS + 1u) {
            uint32_t slot = (idx - (WARPS_STATE_WORDS + 1u)) / 36u;
            uint32_t sbase = (WARPS_STATE_WORDS + 1u) + 36u * slot;
            if ((idx - sbase) == 0u) {
                if (!lxr_slot_params_clean(idx)) continue;
            } else if ((dsp_cur[sbase] & 0xFFFFFFu) != dsp_shadow[sbase]) {
                continue;
            }
        }
        dsp_shadow[idx]        = v;
        out_pairs[2u * n]      = dsp_addr_of(idx);
        out_pairs[2u * n + 1u] = v;
        n++;
    }
    dsp_rr_cursor = (dsp_rr_cursor + 17u) % TOTAL_STATE_WORDS;
    pending_tx = (n >= max_pairs) ? 1u : 0u;
    for (s = 0u; s < 6u && !pending_tx; s++) {
        uint32_t base = (WARPS_STATE_WORDS + 1u) + 36u * s;
        if ((dsp_cur[base] & 0xFFFFFFu) != dsp_shadow[base])
            pending_tx = 1u;
    }
    return n;
}

/* ---- Shared CRC16-CCITT Helper ---- */
static uint16_t crc16_ccitt(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFu;
    uint32_t i, b;
    for (i = 0u; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (b = 0u; b < 8u; b++)
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
    return crc;
}

static uint8_t sd_rec[1280] __attribute__((aligned(4)));

/* ---- Per-Project Session Tail Persistence (1,000 B at [session + 0x27024]) ---- */
__attribute__((used))
void de_project_save(uint8_t *tail1000)
{
    uint32_t lxr_len, total_len;
    uint16_t crc;
    ensure_bss_init();
    if (!tail1000) return;

    warps_get_state(tail1000 + 8u);
    tail1000[59] = (lxr_get_kit_idx() >= 128u) ? 1u : 0u;
    lxr_len = lxr_serialize_project(tail1000 + 60u, 1000u - 60u - 28u, sd_rec);
    total_len = 52u + lxr_len;
    if (60u + lxr_len + 10u <= 1000u) {
        uint32_t d;
        uint8_t *ds = tail1000 + 60u + lxr_len;
        ds[0] = 'D';
        ds[1] = 'S';
        for (d = 0u; d < 4u; d++) {
            ds[2u + 2u * d] = drum_se_ui[d][0] & 0x7Fu;
            ds[3u + 2u * d] = drum_se_ui[d][1] & 0x7Fu;
        }
        total_len += 10u;
        if (60u + lxr_len + 10u + 18u <= 1000u) {
            uint8_t *am = ds + 10u;
            am[0] = 'A';
            am[1] = 'M';
            for (d = 0u; d < 8u; d++) {
                am[2u + d]       = auto_map[0][d];
                am[2u + 8u + d]  = auto_map[1][d];
            }
            total_len += 18u;
            /* Sparse per-pad Drum 1-4 parameters ('D','P',count,0x55 footer),
             * reserving space for optional per-project resampled pad list ('R','S',cnt,0xAA). */
            {
                uint32_t rs_cnt = (rsmp_proj_cnt <= RSMP_PROJ_MAX) ? (uint32_t)rsmp_proj_cnt : RSMP_PROJ_MAX;
                uint32_t rs_need = (rs_cnt > 0u) ? (rs_cnt * 4u + 4u) : 0u;
                uint32_t rem = (8u + total_len < 1000u) ? (1000u - (8u + total_len)) : 0u;
                uint32_t dp_rem = (rem > rs_need) ? (rem - rs_need) : 0u;
                uint8_t *dp = am + 18u;
                uint32_t count = 0u, s, k;
                for (d = 0u; d < 4u && dp_rem >= 12u && count < 64u; d++) {
                    for (s = 0u; s < 64u && dp_rem >= 12u && count < 64u; s++) {
                        if (!drum_pad_is_mod(d, s)) continue;
                        dp[0] = (uint8_t)((d << 6) | s);
                        for (k = 0u; k < 7u; k++)
                            dp[1u + k] = DRUM_PAD_PAR[d][s][k] & 127u;
                        dp += 8u;
                        dp_rem -= 8u;
                        count++;
                    }
                }
                if (count > 0u && dp_rem >= 4u) {
                    dp[0] = 'D';
                    dp[1] = 'P';
                    dp[2] = (uint8_t)count;
                    dp[3] = 0x55u;
                    total_len += count * 8u + 4u;
                }
                if (rs_cnt > 0u && (8u + total_len + rs_need) <= 1000u) {
                    uint8_t *rs = tail1000 + 8u + total_len;
                    for (k = 0u; k < rs_cnt; k++) {
                        rs[k * 4u + 0u] = rsmp_proj_list[k][0];
                        rs[k * 4u + 1u] = rsmp_proj_list[k][1];
                        rs[k * 4u + 2u] = rsmp_proj_list[k][2];
                        rs[k * 4u + 3u] = rsmp_proj_list[k][3];
                    }
                    rs[rs_cnt * 4u + 0u] = 'R';
                    rs[rs_cnt * 4u + 1u] = 'S';
                    rs[rs_cnt * 4u + 2u] = (uint8_t)rs_cnt;
                    rs[rs_cnt * 4u + 3u] = 0xAAu;
                    total_len += rs_need;
                }
            }
        }
    }
    crc = crc16_ccitt(tail1000 + 8u, total_len);
    tail1000[0] = 'W';
    tail1000[1] = 'L';
    tail1000[2] = '5';
    tail1000[3] = '1';
    tail1000[4] = (uint8_t)(total_len & 0xFFu);
    tail1000[5] = (uint8_t)((total_len >> 8) & 0xFFu);
    tail1000[6] = (uint8_t)(crc & 0xFFu);
    tail1000[7] = (uint8_t)((crc >> 8) & 0xFFu);
}

static uint8_t last_synth_trk;
static uint32_t sd_mask_w[5];
static uint32_t sd_mask_l[5];
static uint32_t pack_mask_w[5];
static uint32_t pack_mask_l[5];
static uint8_t sd_scanned;
static uint8_t sd_present;
static uint32_t sd_fil[0x1028u / 4u];
/* sd_rec moved above de_project_save for shared scratch */
static uint8_t pack_bank[4096] __attribute__((section(".packbank"), aligned(4)));
static uint8_t pack_keep[8u * 172u] __attribute__((section(".packkeep"), aligned(4)));
static uint8_t pack_scanned;
static uint8_t pack_scanned_id;
static uint8_t pack_keep_valid;
static uint8_t pack_keep_id;
static uint8_t pack_keep_bank;

#define PACK_KIND_PATCH 3u
#define PACK_PATCH_SIZE 340u
#define PACK_PATCH_STRIDE 512u
#define PACK_PATCH_BANK_SIZE (8u * PACK_PATCH_STRIDE)
#define PACK_PAD_OFFSET PACK_PATCH_SIZE
#define PACK_PAD_SIZE (PACK_PATCH_STRIDE - PACK_PATCH_SIZE)
#define PACK_WARPS_FIRST 96u
#define PACK_LXR_FIRST 85u
#define PACK_WARPS_BANKS 8u                   /* 96 + 8*8 = 160 user slots (Pages 3-4) */
#define PACK_LXR_BANK_FIRST 4u
#define PACK_LXR_BANKS 11u
#define PACK_CUR_PACK_PTR 0x20006914u
#define PACK_INIT_PATCH 0x080584F0u

typedef struct {
    uint32_t kind;
    uint32_t bank;
    uint32_t pack;
} pack_item_t;

typedef uint32_t (*fn_pack_size_t)(pack_item_t *item);
/* The exported PACK_READ/PACK_WRITE wrappers (0x0803CBF0/0x0803CC16) forward
 * their first stack argument through as the dispatcher's sync marker, so
 * they only work for the mod's blocking save/load path with a NULL marker;
 * a nonzero marker just enqueues and returns 0 without writing the done
 * count. To keep the blocking contract explicit, call the pack dispatcher
 * (0x0803CA52) directly with marker=0, which takes the blocking
 * WORKER_POST_sync branch and returns the operation's real rc.
 * Dispatcher ABI (verified against stock 1.2.1 build 4486 disassembly):
 *   r0 = op (6=read, 7=write), r1 = item, r2 = &{p1,p2,p3}, r3 = marker
 *   (0 = synchronous), [sp] = event ctx (buf+0x40), [sp+4] = done-count out
 *   (buf+0x44, read only).
 * Read rc: 0 = full length read, 2 = success, 4 = length mismatch, 5 = fail.
 * Write rc: 2 = success, 3 = length mismatch, 5 = fail. */
typedef uint32_t (*fn_pack_dispatch_t)(uint32_t op, pack_item_t *item,
                                       const uint32_t *args, uint32_t marker,
                                       void *evctx, void *done);

#ifndef HOST_TEST
#define PACK_SIZE ((fn_pack_size_t)0x0803CB6Bu)
#define PACK_DISPATCH ((fn_pack_dispatch_t)0x0803CA53u)
#else
static uint32_t pack_host_dispatch(uint32_t op, pack_item_t *item,
                                   const uint32_t *args, uint32_t marker,
                                   void *evctx, void *done)
{
    (void)item; (void)marker; (void)evctx;
    if (op == 6u) {
        if (done) *(uint32_t *)done = args[2u];
        return 0u;
    }
    return op == 7u ? 2u : 5u;
}
#define PACK_SIZE(item) (0u)
#define PACK_DISPATCH pack_host_dispatch
#endif

__attribute__((used))
void de_project_load(const uint8_t *tail1000)
{
    uint32_t d;
    ensure_bss_init();
    for (d = 0u; d < 4u; d++) {
        drum_se_ui[d][0]  = 0u;
        drum_se_ui[d][1]  = 127u;
        drum_se_raw[d][0] = 0u;
        drum_se_raw[d][1] = 0x7FFFFFu;
    }
    drum_se_set = 0x0Fu;
    drum_se_dirty = 1u;
    drum_pad_reset_all();
    RSMP_TAP->req = 0u;
    if (rsmp_fil_open != 0u) rsmp_need_close = 1u;
    if (!rsmp_bulk_active) {
        rsmp_dsp_cmd = RSMP_DSP_NONE;
        rsmp_dsp_next_cmd = RSMP_DSP_NONE;
    }
    rsmp_state = RSMP_IDLE;
    rsmp_rec_sub = RSMP_REC_IDLE;
    rsmp_ul_sub = RSMP_UL_IDLE;
    rsmp_load_active = 0u;
    rsmp_hold_active = 0u;
    rsmp_stop_req = 0u;
    rsmp_ov_clear_all(1u, 0u);
    rsmp_sdram_cursor = rsmp_sdram_base;
    rsmp_proj_cnt = 0u;
    rsmp_load_idx = 0u;
    rsmp_load_pending = 0u;
    rsmp_pack_seen = pack_current_id();
    rsmp_par_push_mask = 0u;
    auto_map_reset();
    if (!STOCK_S1_MODE) warps_reset_perf_state();
    if (tail1000 && tail1000[0] == 'W' && tail1000[1] == 'L' && tail1000[2] == '5' && tail1000[3] == '1') {
        uint32_t total_len = (uint32_t)tail1000[4] | ((uint32_t)tail1000[5] << 8);
        uint16_t want_crc  = (uint16_t)tail1000[6] | ((uint16_t)tail1000[7] << 8);
        if (total_len >= 56u && total_len <= 992u && crc16_ccitt(tail1000 + 8u, total_len) == want_crc) {
            uint32_t end_len = total_len;
            uint32_t lxr_len = end_len - 52u;
            if (lxr_len >= 4u) {
                const uint8_t *rsf = tail1000 + 8u + end_len - 4u;
                if (rsf[0] == 'R' && rsf[1] == 'S' && rsf[3] == 0xAAu) {
                    uint32_t rcnt = rsf[2];
                    uint32_t sz = rcnt * 4u + 4u;
                    if (rcnt > 0u && rcnt <= RSMP_PROJ_MAX && sz <= lxr_len) {
                        const uint8_t *rp = rsf - rcnt * 4u;
                        uint32_t i;
                        for (i = 0u; i < rcnt; i++) {
                            uint16_t sid = (uint16_t)rp[1u] | ((uint16_t)rp[2u] << 8);
                            if (sid != 0u && rsmp_proj_cnt < RSMP_PROJ_MAX) {
                                uint8_t *dst = rsmp_proj_list[rsmp_proj_cnt++];
                                dst[0] = rp[0];
                                dst[1] = rp[1];
                                dst[2] = rp[2];
                                dst[3] = rp[3];
                            }
                            rp += 4u;
                        }
                        if (rsmp_proj_cnt > 0u) {
                            rsmp_load_idx = 0u;
                            rsmp_load_pending = 1u;
                        }
                        end_len -= sz;
                        lxr_len -= sz;
                    }
                }
            }
            if (lxr_len >= 4u) {
                const uint8_t *dpf = tail1000 + 8u + end_len - 4u;
                if (dpf[0] == 'D' && dpf[1] == 'P' && dpf[3] == 0x55u) {
                    uint32_t cnt = dpf[2];
                    uint32_t sz = cnt * 8u + 4u;
                    if (cnt > 0u && cnt <= 64u && sz <= lxr_len) {
                        const uint8_t *dp = dpf - cnt * 8u;
                        uint32_t i, k;
                        for (i = 0u; i < cnt; i++) {
                            uint32_t tag = dp[0];
                            uint32_t dd = (tag >> 6) & 3u;
                            uint32_t ss = tag & 63u;
                            for (k = 0u; k < 7u; k++)
                                DRUM_PAD_PAR[dd][ss][k] = dp[1u + k] & 127u;
                            drum_pad_set_mod(dd, ss);
                            dp += 8u;
                        }
                        end_len -= sz;
                        lxr_len -= sz;
                    }
                }
            }
            if (lxr_len >= 18u) {
                const uint8_t *am = tail1000 + 8u + end_len - 18u;
                if (am[0] == 'A' && am[1] == 'M') {
                    for (d = 0u; d < 8u; d++) {
                        auto_map[0][d] = am[2u + d];
                        auto_map[1][d] = am[2u + 8u + d];
                    }
                    end_len -= 18u;
                    lxr_len -= 18u;
                }
            }
            if (lxr_len >= 10u) {
                const uint8_t *ds = tail1000 + 60u + lxr_len - 10u;
                if (ds[0] == 'D' && ds[1] == 'S') {
                    for (d = 0u; d < 4u; d++) {
                        uint8_t s0 = ds[2u + 2u * d] & 0x7Fu;
                        uint8_t s1 = ds[3u + 2u * d] & 0x7Fu;
                        drum_se_ui[d][0]  = s0;
                        drum_se_ui[d][1]  = s1;
                        drum_se_raw[d][0] = drum_se_to_q23(0u, s0);
                        drum_se_raw[d][1] = drum_se_to_q23(1u, s1);
                    }
                    lxr_len -= 10u;
                }
            }
            if (!STOCK_S1_MODE) {
                warps_set_state(tail1000 + 8u);
                warps_dirty = 1u;
            }
            lxr_deserialize_project(tail1000 + 60u, lxr_len);
            if (tail1000[59] & 1u) {
                uint8_t s = (uint8_t)(lxr_get_kit_idx() | 0x80u);
                if (s < 160u) lxr_set_kit_slot(s);
            }
            lxr_dirty = 1u;
            for (d = 0u; d < 4u; d++)
                drum_pad_switch(d, (uint32_t)stock_drum_get(7u * d) & 63u);
            telem_force = 1u;
            return;
        }
    }
    if (!STOCK_S1_MODE) {
        warps_load_preset(0u);
        warps_dirty = 1u;
    }
    lxr_load_kit(0u);
    lxr_dirty = 1u;
    for (d = 0u; d < 4u; d++)
        drum_pad_switch(d, (uint32_t)stock_drum_get(7u * d) & 63u);
    telem_force = 1u;
}

/* ---- Legacy sidecar preset reader (new saves use native pack patch padding) ---- */
static const char SD_WARPS_PATH[] = "1:/CT_WARPS.BIN";
static const char SD_LXR_PATH[]   = "1:/CT_LXR.BIN";

typedef int (*fn_f_open_t)(void *fp, const char *path, uint8_t mode);
typedef int (*fn_f_read_t)(void *fp, void *buf, uint32_t btr, uint32_t *br);
typedef int (*fn_f_write_t)(void *fp, const void *buf, uint32_t btw, uint32_t *bw);
typedef int (*fn_f_close_t)(void *fp);
typedef int (*fn_f_lseek_t)(void *fp, uint32_t ofs);
typedef uint32_t (*fn_worker_post_t)(void *worker, void *req);

#ifndef HOST_TEST
#define F_OPEN  ((fn_f_open_t)0x08019AE5u)
#define F_READ  ((fn_f_read_t)0x08019CC7u)
#define F_WRITE ((fn_f_write_t)0x08019E51u)
#define F_CLOSE ((fn_f_close_t)0x0801A09Bu)
#define F_LSEEK ((fn_f_lseek_t)0x0801A12Du)
#define STORAGE_WORKER (*(void * volatile *)0x20006794u)
#define WORKER_POST       ((fn_worker_post_t)0x08022A47u)
#define WORKER_POST_ASYNC ((fn_worker_post_t)0x08022A5Du)
#else
#define F_OPEN(fp, p, m)     (4)
#define F_READ(fp, b, n, r)  (*(r) = 0u, 1)
#define F_WRITE(fp, b, n, w) (*(w) = 0u, 1)
#define F_CLOSE(fp)          (0)
#define F_LSEEK(fp, o)       (0)
#define STORAGE_WORKER       ((void *)0)
#define WORKER_POST(w, r)       (1u)
#define WORKER_POST_ASYNC(w, r) (1u)
#endif

static int rec_valid(const uint8_t *buf, char c0, char c1, uint32_t expected_len)
{
    uint32_t len;
    uint16_t crc;
    if (buf[0] != (uint8_t)c0 || buf[1] != (uint8_t)c1 || buf[2] != '5' || buf[3] != '1')
        return 0;
    len = (uint32_t)buf[4] | ((uint32_t)buf[5] << 8);
    if (len != expected_len)
        return 0;
    crc = (uint16_t)buf[6] | ((uint16_t)buf[7] << 8);
    return crc16_ccitt(buf + 8u, len) == crc;
}

static uint8_t pack_current_id(void)
{
#ifndef HOST_TEST
    uint32_t p = *((volatile const uint32_t *)(uintptr_t)PACK_CUR_PACK_PTR);
    return p ? *((volatile const uint8_t *)(uintptr_t)p) : 0u;
#else
    return 0u;
#endif
}

static int pack_api_read(pack_item_t *item, uint32_t offset, void *buf, uint32_t len)
{
    const uint32_t args[3] = { offset, (uint32_t)(uintptr_t)buf, len };
    uint32_t done = 0u;
    /* Synchronous dispatcher call; success codes are 0 (full length read)
     * and 2 (handled); 4 = length mismatch, 5 = failure. The done count is
     * written back through the second stack-argument slot. */
    uint32_t rc = PACK_DISPATCH(6u, item, args, 0u, NULL, &done);
    return rc == 0u || rc == 2u;
}

static int pack_api_write(pack_item_t *item, uint32_t offset, const void *buf, uint32_t len)
{
    const uint32_t args[3] = { offset, (uint32_t)(uintptr_t)buf, len };
    /* The write op never writes a done count; success is reported as rc==2
     * (3 = length mismatch, 5 = failure). Accept 0 defensively. */
    uint32_t rc = PACK_DISPATCH(7u, item, args, 0u, NULL, NULL);
    return rc == 0u || rc == 2u;
}

static int pack_read_bank(uint8_t pack_id, uint8_t bank, uint32_t *size_out)
{
    pack_item_t item;
    uint32_t size, n;
    if (pack_id == 0u || pack_id >= 32u || bank >= 16u) return 0;
    item.kind = PACK_KIND_PATCH;
    item.bank = bank;
    item.pack = pack_id;
    size = PACK_SIZE(&item);
    memset(pack_bank, 0xFF, sizeof(pack_bank));
    n = size > PACK_PATCH_BANK_SIZE ? PACK_PATCH_BANK_SIZE : size;
    if (n != 0u && !pack_api_read(&item, 0u, pack_bank, n)) return 0;
    if (size_out) *size_out = size;
    return 1;
}

static void pack_fill_missing_patches(uint32_t old_size)
{
#ifndef HOST_TEST
    const uint8_t *initial = (const uint8_t *)(uintptr_t)PACK_INIT_PATCH;
    uint32_t i;
    for (i = 0u; i < 8u; i++) {
        uint32_t row = i * PACK_PATCH_STRIDE;
        uint32_t have = old_size > row ? old_size - row : 0u;
        if (have >= PACK_PATCH_SIZE) continue;
        if (have == 0u) {
            memcpy(pack_bank + row, initial, PACK_PATCH_SIZE);
        } else {
            memcpy(pack_bank + row + have, initial + have, PACK_PATCH_SIZE - have);
        }
    }
#else
    (void)old_size;
#endif
}

static int pack_write_bank(uint8_t pack_id, uint8_t bank, uint32_t old_size)
{
    pack_item_t item;
    uint32_t row;
    if (pack_id == 0u || pack_id >= 32u || bank >= 16u) return 0;
    item.kind = PACK_KIND_PATCH;
    item.bank = bank;
    item.pack = pack_id;
    pack_fill_missing_patches(old_size);
    for (row = 0u; row < 8u; row++) {
        uint32_t offset = row * PACK_PATCH_STRIDE;
        if (!pack_api_write(&item, offset, pack_bank + offset, PACK_PATCH_STRIDE))
            return 0;
    }
    return 1;
}

static void pack_set_present(uint32_t *mask, uint32_t slot)
{
    mask[slot >> 5] |= 1u << (slot & 31u);
}

static int pack_slot_present(const uint32_t *mask, uint32_t slot)
{
    return (mask[slot >> 5] >> (slot & 31u)) & 1u;
}

static void pack_scan_current(void)
{
    uint8_t pack_id = pack_current_id();
    uint32_t bank, size;
    memset(pack_mask_w, 0, sizeof(pack_mask_w));
    memset(pack_mask_l, 0, sizeof(pack_mask_l));
    pack_scanned_id = pack_id;
    pack_scanned = 1u;
    if (pack_id == 0u || pack_id >= 32u) return;

    /* Banks 4-11 belong to Warps (slots 96-155) and to LXR kits 85-92 at the
     * same time: the host caps packs at 16 banks, so check both patterns in
     * the overlap zone. LXR spans banks 4-14. */
    for (bank = 0u; bank <= PACK_LXR_BANK_FIRST + PACK_LXR_BANKS - 1u; bank++) {
        uint32_t row;
        if (!pack_read_bank(pack_id, (uint8_t)bank, &size) || size == 0u) continue;
        if (!STOCK_S1_MODE && bank < PACK_WARPS_BANKS) {
            for (row = 0u; row < 8u; row++) {
                uint32_t slot = PACK_WARPS_FIRST + bank * 8u + row;
                const uint8_t *record = pack_bank + row * PACK_PATCH_STRIDE + PACK_PAD_OFFSET;
                if (rec_valid(record, 'W', 'P', 52u) && record[8] == (uint8_t)slot)
                    pack_set_present(pack_mask_w, slot);
            }
        }
        if (bank >= PACK_LXR_BANK_FIRST) {
            uint32_t slot = PACK_LXR_FIRST + bank - PACK_LXR_BANK_FIRST;
            memset(sd_rec, 0xFF, sizeof(sd_rec));
            for (row = 0u; row < 7u; row++)
                memcpy(sd_rec + row * PACK_PAD_SIZE,
                       pack_bank + row * PACK_PATCH_STRIDE + PACK_PAD_OFFSET,
                       PACK_PAD_SIZE);
            if (rec_valid(sd_rec, 'L', 'X', 1192u) && sd_rec[8] == (uint8_t)slot)
                pack_set_present(pack_mask_l, slot);
        }
    }
}

/* Forward declarations */
static uint32_t post_storage_op(uint32_t subcmd, uint32_t slot);

static void pack_ensure_scanned(void)
{
    uint8_t pack_id = pack_current_id();
    if (!pack_scanned || pack_scanned_id != pack_id)
        pack_scan_current();
}

/* Host packs cap at 16 banks: Warps owns 0-11, LXR kits 85-92 share 4-11.
 * Refuse a save whose bank already holds the other engine's record instead
 * of overwriting it silently. */
static int pack_bank_collides(uint8_t bank, uint8_t saving_lxr)
{
    uint32_t row;
    if (bank < PACK_LXR_BANK_FIRST || bank >= PACK_WARPS_BANKS) return 0;
    if (!saving_lxr) {
        const uint8_t *pad0 = pack_bank + PACK_PAD_OFFSET;
        return (pad0[0] == 'L' && pad0[1] == 'X' && pad0[2] == '5' && pad0[3] == '1') ? 1 : 0;
    }
    for (row = 0u; row < 7u; row++) {
        const uint8_t *pad = pack_bank + row * PACK_PATCH_STRIDE + PACK_PAD_OFFSET;
        if (rec_valid(pad, 'W', 'P', 52u)) return 1;
    }
    return 0;
}

static int pack_save_slot(uint32_t track, uint32_t slot)
{
    uint8_t pack_id = pack_current_id();
    uint8_t bank;
    uint32_t size;
    uint16_t crc;

    if (rsmp_fil_open != 0u) return 1;

    /* If no active pack, route save through storage worker task */
    if (pack_id == 0u || pack_id >= 32u) {
        uint32_t subcmd = (track == 0u) ? 1u : 3u;  /* 1=WARPS save, 3=LXR save */
        uint32_t post_rc = post_storage_op(subcmd, slot);
        return post_rc == 0u ? 0 : 1;  /* 0=post success, treat as save success */
    }

    if (track == 0u) {
        uint32_t row;
        if (slot < PACK_WARPS_FIRST || slot >= PACK_WARPS_FIRST + PACK_WARPS_BANKS * 8u) return 1;
        bank = (uint8_t)((slot - PACK_WARPS_FIRST) >> 3);
        row = (slot - PACK_WARPS_FIRST) & 7u;
        if (!pack_read_bank(pack_id, bank, &size)) {
            /* Existing bank failed to read — abort to avoid wiping stock patches. */
            return 2;
        }
        if (pack_bank_collides(bank, 0u))
            return (post_storage_op(1u, slot) == 0u) ? 0 : 5;
        warps_get_state(sd_rec + 8u);
        sd_rec[8] = (uint8_t)slot;
        crc = crc16_ccitt(sd_rec + 8u, 52u);
        sd_rec[0] = 'W'; sd_rec[1] = 'P'; sd_rec[2] = '5'; sd_rec[3] = '1';
        sd_rec[4] = 52u; sd_rec[5] = 0u;
        sd_rec[6] = (uint8_t)crc; sd_rec[7] = (uint8_t)(crc >> 8);
        memcpy(pack_bank + row * PACK_PATCH_STRIDE + PACK_PAD_OFFSET, sd_rec, 64u);
        if (!pack_write_bank(pack_id, bank, size)) return 3;
        pack_set_present(pack_mask_w, slot);
        return 0;
    }

    if (slot < PACK_LXR_FIRST || slot >= 160u) return 1;
    if (slot >= PACK_LXR_FIRST + PACK_LXR_BANKS)
        return (post_storage_op(3u, slot) == 0u) ? 0 : 1;
    bank = (uint8_t)(PACK_LXR_BANK_FIRST + slot - PACK_LXR_FIRST);
    if (!pack_read_bank(pack_id, bank, &size)) {
        /* Existing bank failed to read — abort to avoid wiping stock patches. */
        return 2;
    }
    if (pack_bank_collides(bank, 1u))
        return (post_storage_op(3u, slot) == 0u) ? 0 : 5;
    memset(sd_rec, 0xFF, sizeof(sd_rec));
    {
        uint32_t klen = lxr_serialize_full_kit(sd_rec + 8u);
        uint32_t row;
        if (klen != 1192u) return 4;
        sd_rec[8] = (uint8_t)slot;
        crc = crc16_ccitt(sd_rec + 8u, klen);
        sd_rec[0] = 'L'; sd_rec[1] = 'X'; sd_rec[2] = '5'; sd_rec[3] = '1';
        sd_rec[4] = (uint8_t)klen; sd_rec[5] = (uint8_t)(klen >> 8);
        sd_rec[6] = (uint8_t)crc; sd_rec[7] = (uint8_t)(crc >> 8);
        for (row = 0u; row < 7u; row++)
            memcpy(pack_bank + row * PACK_PATCH_STRIDE + PACK_PAD_OFFSET,
                   sd_rec + row * PACK_PAD_SIZE, PACK_PAD_SIZE);
    }
    if (!pack_write_bank(pack_id, bank, size)) return 3;
    pack_set_present(pack_mask_l, slot);
    return 0;
}

static int pack_load_slot(uint32_t track, uint32_t slot)
{
    uint8_t pack_id = pack_current_id();
    uint32_t size, row;
    if (track == 0u) {
        uint32_t index;
        if (slot < PACK_WARPS_FIRST || slot >= PACK_WARPS_FIRST + PACK_WARPS_BANKS * 8u) return 1;
        index = slot - PACK_WARPS_FIRST;
        if (!pack_read_bank(pack_id, (uint8_t)(index >> 3), &size) || size == 0u) return 2;
        memcpy(sd_rec, pack_bank + (index & 7u) * PACK_PATCH_STRIDE + PACK_PAD_OFFSET, 64u);
        if (!rec_valid(sd_rec, 'W', 'P', 52u) || sd_rec[8] != (uint8_t)slot) return 4;
        warps_set_state(sd_rec + 8u);
        warps_set_preset_idx((uint8_t)slot);
        warps_dirty = 1u;
        telem_force = 1u;
        return 0;
    }

    if (slot < PACK_LXR_FIRST || slot >= PACK_LXR_FIRST + PACK_LXR_BANKS) return 1;
    if (!pack_read_bank(pack_id, (uint8_t)(PACK_LXR_BANK_FIRST + slot - PACK_LXR_FIRST), &size) || size == 0u) return 2;
    memset(sd_rec, 0xFF, sizeof(sd_rec));
    for (row = 0u; row < 7u; row++)
        memcpy(sd_rec + row * PACK_PAD_SIZE,
               pack_bank + row * PACK_PATCH_STRIDE + PACK_PAD_OFFSET,
               PACK_PAD_SIZE);
    if (!rec_valid(sd_rec, 'L', 'X', 1192u) || sd_rec[8] != (uint8_t)slot) return 4;
    lxr_deserialize_full_kit(sd_rec + 8u, (uint8_t)slot);
    lxr_dirty = 1u;
    telem_force = 1u;
    return 0;
}

/* v5.2.116: delete one user slot from the active pack by zeroing its record
 * in the bank and rewriting the bank. The 0xFF pad fails rec_valid, so a
 * later pack_scan_current() will not resurrect the slot. */
static int pack_delete_slot(uint32_t track, uint32_t slot)
{
    uint8_t pack_id = pack_current_id();
    uint32_t size, row;
    if (pack_id == 0u || pack_id >= 32u) return 1;
    if (track == 0u) {
        uint32_t index = slot - PACK_WARPS_FIRST;
        uint8_t bank = (uint8_t)(index >> 3);
        uint8_t *pad;
        if (slot < PACK_WARPS_FIRST || index >= PACK_WARPS_BANKS * 8u) return 1;
        if (!pack_read_bank(pack_id, bank, &size)) return 1;
        pad = pack_bank + (index & 7u) * PACK_PATCH_STRIDE + PACK_PAD_OFFSET;
        if (rec_valid(pad, 'W', 'P', 52u) && pad[8] == (uint8_t)slot) {
            memset(pad, 0xFFu, PACK_PAD_SIZE);
            if (!pack_write_bank(pack_id, bank, size)) return 3;
        }
        pack_mask_w[slot >> 5] &= ~(1u << (slot & 31u));
        return 0;
    }
    if (slot < PACK_LXR_FIRST || slot >= PACK_LXR_FIRST + PACK_LXR_BANKS) return 1;
    {
        uint8_t bank = (uint8_t)(PACK_LXR_BANK_FIRST + slot - PACK_LXR_FIRST);
        if (!pack_read_bank(pack_id, bank, &size)) return 1;
        memset(sd_rec, 0xFF, sizeof(sd_rec));
        for (row = 0u; row < 7u; row++)
            memcpy(sd_rec + row * PACK_PAD_SIZE,
                   pack_bank + row * PACK_PATCH_STRIDE + PACK_PAD_OFFSET,
                   PACK_PAD_SIZE);
        if (rec_valid(sd_rec, 'L', 'X', 1192u) && sd_rec[8] == (uint8_t)slot) {
            for (row = 0u; row < 7u; row++)
                memset(pack_bank + row * PACK_PATCH_STRIDE + PACK_PAD_OFFSET, 0xFFu, PACK_PAD_SIZE);
            if (!pack_write_bank(pack_id, bank, size)) return 3;
        }
        pack_mask_l[slot >> 5] &= ~(1u << (slot & 31u));
        return 0;
    }
}

static int pack_bytes_all_ff(const uint8_t *buf, uint32_t len)
{
    uint32_t i;
    for (i = 0u; i < len; i++) if (buf[i] != 0xFFu) return 0;
    return 1;
}

static void pack_capture_padding(uint8_t pack_id, uint8_t bank)
{
    uint32_t size, row;
    pack_keep_valid = 0u;
    if (!pack_read_bank(pack_id, bank, &size) || size == 0u) return;
    for (row = 0u; row < 8u; row++) {
        const uint8_t *pad = pack_bank + row * PACK_PATCH_STRIDE + PACK_PAD_OFFSET;
        memcpy(pack_keep + row * PACK_PAD_SIZE, pad, PACK_PAD_SIZE);
        if (!pack_bytes_all_ff(pad, PACK_PAD_SIZE)) pack_keep_valid = 1u;
    }
    pack_keep_id = pack_id;
    pack_keep_bank = bank;
}

static int pack_restore_padding(uint8_t pack_id, uint8_t bank)
{
    uint32_t size, row;
    int changed = 0;
    if (!pack_keep_valid || pack_keep_id != pack_id || pack_keep_bank != bank) return 0;
    if (!pack_read_bank(pack_id, bank, &size)) return 0;
    for (row = 0u; row < 8u; row++) {
        uint8_t *pad = pack_bank + row * PACK_PATCH_STRIDE + PACK_PAD_OFFSET;
        const uint8_t *saved = pack_keep + row * PACK_PAD_SIZE;
        if (pack_bytes_all_ff(pad, PACK_PAD_SIZE) && !pack_bytes_all_ff(saved, PACK_PAD_SIZE)) {
            memcpy(pad, saved, PACK_PAD_SIZE);
            changed = 1;
        }
    }
    if (changed && !pack_write_bank(pack_id, bank, size)) return 0;
    pack_keep_valid = 0u;
    return changed;
}

__attribute__((used))
uint32_t de_pack_components(uint32_t op, const void *ctx)
{
    const uint8_t *p = (const uint8_t *)ctx;
    uint8_t pack_id, bank;
    ensure_bss_init();
    if (!p) return 1u;
    if (op == 0u || op == 2u) {
        const pack_item_t *item = (const pack_item_t *)ctx;
        if (item->kind != PACK_KIND_PATCH || item->bank >= 16u) return 0u;
        pack_id = (uint8_t)item->pack;
        bank = (uint8_t)item->bank;
        if (pack_id == 0u || pack_id >= 32u) return 0u;
        if (op == 0u) {
            pack_capture_padding(pack_id, bank);
            if (!pack_keep_valid) {
                pack_keep_id = pack_id;
                pack_keep_bank = bank;
            }
            return pack_keep_valid;
        }
        pack_scanned = 0u;
        return pack_restore_padding(pack_id, bank) ? 0u : 1u;
    }
    if (op == 1u) {
        /* The Components end-message stores kind/pack/bank at +0x1C..+0x1E. */
        if (p[0x1Cu] != 4u) return 0u;
        pack_id = p[0x1Du];
        bank = p[0x1Eu];
        if (bank >= 16u || pack_id == 0u || pack_id >= 32u) return 0u;
        pack_scanned = 0u;
        return pack_restore_padding(pack_id, bank) ? 0u : 1u;
    }
    return 1u;
}

static void sd_scan_locked(void)
{
    uint32_t nio = 0u, s;
    int res;

    memset(sd_mask_w, 0, sizeof(sd_mask_w));
    memset(sd_mask_l, 0, sizeof(sd_mask_l));
    sd_present = 0u;
    memset(sd_fil, 0, sizeof(sd_fil));
    res = F_OPEN(sd_fil, SD_WARPS_PATH, 0x01u);
    if (res == 0 || res == 4) sd_present = 1u;
    if (res == 0) {
        for (s = 0u; s < 160u; s++) {         /* v5.2.43: expanded from 96 to 160 */
            nio = 0u;
            if (F_READ(sd_fil, sd_rec, 64u, &nio) != 0 || nio < 64u) break;
            if (rec_valid(sd_rec, 'W', 'P', 52u))
                sd_mask_w[s >> 5] |= 1u << (s & 31u);
        }
        F_CLOSE(sd_fil);
    }
    memset(sd_fil, 0, sizeof(sd_fil));
    res = F_OPEN(sd_fil, SD_LXR_PATH, 0x01u);
    if (res == 0 || res == 4) sd_present = 1u;
    if (res == 0) {
        for (s = 0u; s < 160u; s++) {         /* v5.2.43: expanded from 96 to 160 */
            nio = 0u;
            if (F_READ(sd_fil, sd_rec, 1280u, &nio) != 0 || nio < 1280u) break;
            if (rec_valid(sd_rec, 'L', 'X', 1192u))
                sd_mask_l[s >> 5] |= 1u << (s & 31u);
        }
        F_CLOSE(sd_fil);
    }
    if (sd_present != 0u)
        sd_scanned = 1u;
}

static const char RSMP_SEQ_PATH[] = "1:/RSMP.SEQ";

static void rsmp_format_sid_path(char *out, uint16_t sid)
{
    static const char HEX[] = "0123456789ABCDEF";
    out[0] = '1'; out[1] = ':'; out[2] = '/'; out[3] = 'S';
    out[4] = HEX[(sid >> 12) & 0xFu];
    out[5] = HEX[(sid >> 8) & 0xFu];
    out[6] = HEX[(sid >> 4) & 0xFu];
    out[7] = HEX[sid & 0xFu];
    out[8] = '.'; out[9] = 'W'; out[10] = 'A'; out[11] = 'V';
    out[12] = '\0';
}

static uint32_t rsmp_read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void rsmp_write_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void rsmp_build_wav_header(uint8_t *hdr44, uint32_t data_bytes)
{
    hdr44[0] = 'R'; hdr44[1] = 'I'; hdr44[2] = 'F'; hdr44[3] = 'F';
    rsmp_write_u32_le(hdr44 + 4u, data_bytes + 36u);
    hdr44[8]  = 'W'; hdr44[9]  = 'A'; hdr44[10] = 'V'; hdr44[11] = 'E';
    hdr44[12] = 'f'; hdr44[13] = 'm'; hdr44[14] = 't'; hdr44[15] = ' ';
    rsmp_write_u32_le(hdr44 + 16u, 16u);      /* PCM fmt chunk size */
    hdr44[20] = 1u; hdr44[21] = 0u;           /* PCM format = 1 */
    hdr44[22] = 1u; hdr44[23] = 0u;           /* mono = 1 ch */
    rsmp_write_u32_le(hdr44 + 24u, 48000u);   /* sample rate */
    rsmp_write_u32_le(hdr44 + 28u, 96000u);   /* byte rate = 48000 * 1 * 2 */
    hdr44[32] = 2u; hdr44[33] = 0u;           /* block align */
    hdr44[34] = 16u; hdr44[35] = 0u;          /* bits per sample */
    hdr44[36] = 'd'; hdr44[37] = 'a'; hdr44[38] = 't'; hdr44[39] = 'a';
    rsmp_write_u32_le(hdr44 + 40u, data_bytes);
}

__attribute__((used))
uint32_t de_sd_storage_exec(uint32_t *req_payload)
{
    uint32_t subcmd = req_payload[0];
    uint32_t slot   = req_payload[1];
    uint32_t nio = 0u;
    int res;

    ensure_bss_init();
    if (subcmd >= 10u && subcmd <= 15u) {
        char path[16];
        uint8_t hdr[44];
        uint32_t rc = 1u;
        if (subcmd == 10u) {
            uint32_t tries;
            uint16_t cand;
            if (rsmp_fil_open != 0u) { F_CLOSE(sd_fil); rsmp_fil_open = 0u; }
            if (rsmp_next_id == 0u) {
                uint8_t sbuf[8];
                memset(sd_fil, 0, sizeof(sd_fil));
                if (F_OPEN(sd_fil, RSMP_SEQ_PATH, 0x01u) == 0) {
                    nio = 0u;
                    if (F_READ(sd_fil, sbuf, 8u, &nio) == 0 && nio == 8u &&
                        sbuf[0] == 'R' && sbuf[1] == 'S' && sbuf[2] == 'I' && sbuf[3] == 'D') {
                        uint16_t id  = (uint16_t)sbuf[4] | ((uint16_t)sbuf[5] << 8);
                        uint16_t inv = (uint16_t)sbuf[6] | ((uint16_t)sbuf[7] << 8);
                        if (id != 0u && (uint16_t)(id ^ inv) == 0xFFFFu)
                            rsmp_next_id = id;
                    }
                    F_CLOSE(sd_fil);
                }
                if (rsmp_next_id == 0u) rsmp_next_id = 1u;
            }
            res = 2;
            cand = rsmp_next_id;
            for (tries = 0u; tries < 512u; tries++) {
                rsmp_format_sid_path(path, cand);
                memset(sd_fil, 0, sizeof(sd_fil));
                res = F_OPEN(sd_fil, path, 0x06u); /* FA_WRITE | FA_CREATE_NEW */
                if (res == 0) {
                    rsmp_active_sid = cand;
                    rsmp_next_id = (cand == 0xFFFFu) ? 1u : (uint16_t)(cand + 1u);
                    break;
                }
                if (res != 8) break; /* FR_EXIST = 8 */
                cand = (cand == 0xFFFFu) ? 1u : (uint16_t)(cand + 1u);
            }
            if (res != 0) {
                rc = 2u;
            } else {
                rsmp_build_wav_header(hdr, 0u);
                nio = 0u;
                res = F_WRITE(sd_fil, hdr, 44u, &nio);
                if (res != 0 || nio != 44u) {
                    F_CLOSE(sd_fil);
                    rc = 3u;
                } else {
                    rsmp_fil_open = 1u;
                    rsmp_rec_peak = 0u;
                    rc = 0u;
                }
            }
        } else if (subcmd == 11u) {
            uint32_t ofs = req_payload[1] & (RSMP_RING_SAMPLES - 1u);
            uint32_t len = req_payload[2];
            if (!rsmp_fil_open || len == 0u || len > RSMP_REC_CHUNK_BYTES || ofs + (len >> 1) > RSMP_RING_SAMPLES) {
                rc = 2u;
            } else {
                uint32_t ns = len >> 1;
                uint32_t i;
                for (i = 0u; i < ns; i++) {
                    int32_t v = (int32_t)RSMP_RING[ofs + i];
                    uint32_t av = (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
                    if (av > rsmp_rec_peak) rsmp_rec_peak = av;
                }
                nio = 0u;
                res = F_WRITE(sd_fil, &RSMP_RING[ofs], len, &nio);
                rc = (res == 0 && nio == len) ? 0u : 3u;
            }
        } else if (subcmd == 12u) {
            uint32_t total_samples = req_payload[1];
            int cres;
            if (!rsmp_fil_open) {
                rc = 2u;
            } else {
                res = F_LSEEK(sd_fil, 0u);
                if (res == 0) {
                    rsmp_build_wav_header(hdr, total_samples << 1);
                    nio = 0u;
                    res = F_WRITE(sd_fil, hdr, 44u, &nio);
                }
                cres = F_CLOSE(sd_fil);
                rsmp_fil_open = 0u;
                rc = (res == 0 && nio == 44u && cres == 0) ? 0u : 3u;
                if (rc == 0u && rsmp_next_id != 0u) {
                    uint8_t sbuf[8];
                    uint16_t inv = (uint16_t)~rsmp_next_id;
                    sbuf[0] = 'R'; sbuf[1] = 'S'; sbuf[2] = 'I'; sbuf[3] = 'D';
                    sbuf[4] = (uint8_t)(rsmp_next_id & 0xFFu);
                    sbuf[5] = (uint8_t)((rsmp_next_id >> 8) & 0xFFu);
                    sbuf[6] = (uint8_t)(inv & 0xFFu);
                    sbuf[7] = (uint8_t)((inv >> 8) & 0xFFu);
                    memset(sd_fil, 0, sizeof(sd_fil));
                    if (F_OPEN(sd_fil, RSMP_SEQ_PATH, 0x0Au) == 0) {
                        nio = 0u;
                        (void)F_WRITE(sd_fil, sbuf, 8u, &nio);
                        (void)F_CLOSE(sd_fil);
                    }
                }
            }
        } else if (subcmd == 13u) {
            uint16_t sid = (uint16_t)(slot & 0xFFFFu);
            if (rsmp_fil_open != 0u) { F_CLOSE(sd_fil); rsmp_fil_open = 0u; }
            if (sid == 0u) {
                rc = 2u;
            } else {
                rsmp_format_sid_path(path, sid);
                memset(sd_fil, 0, sizeof(sd_fil));
                res = F_OPEN(sd_fil, path, 0x01u); /* FA_READ */
                if (res != 0) {
                    rc = 2u;
                } else {
                    nio = 0u;
                    res = F_READ(sd_fil, hdr, 44u, &nio);
                    if (res != 0 || nio != 44u ||
                        hdr[0] != 'R' || hdr[1] != 'I' || hdr[2] != 'F' || hdr[3] != 'F' ||
                        hdr[8] != 'W' || hdr[9] != 'A' || hdr[10] != 'V' || hdr[11] != 'E' ||
                        hdr[12] != 'f' || hdr[13] != 'm' || hdr[14] != 't' || hdr[15] != ' ' ||
                        hdr[20] != 1u || hdr[21] != 0u ||
                        hdr[22] != 1u || hdr[23] != 0u ||
                        hdr[34] != 16u || hdr[35] != 0u ||
                        hdr[36] != 'd' || hdr[37] != 'a' || hdr[38] != 't' || hdr[39] != 'a') {
                        F_CLOSE(sd_fil);
                        rc = 3u;
                    } else {
                        uint32_t ns = rsmp_read_u32_le(hdr + 40u) >> 1;
                        if (ns > RSMP_MAX_SAMPLES) ns = RSMP_MAX_SAMPLES;
                        if (rsmp_max_samples > 0u && ns > rsmp_max_samples) ns = rsmp_max_samples;
                        if (ns < RSMP_MIN_SAMPLES) {
                            F_CLOSE(sd_fil);
                            rc = 3u;
                        } else {
                            rsmp_rec_samples = ns;
                            rsmp_fil_open = 1u;
                            rc = 0u;
                        }
                    }
                }
            }
        } else if (subcmd == 14u) {
            uint32_t want = req_payload[2];
            uint8_t *dst = (uint8_t *)&RSMP_RING[2]; /* Leave [0..1] for P:$0173 -2 word prefix */
            uint32_t i;
            if (!rsmp_fil_open || want == 0u || want > RSMP_CHUNK_BYTES) {
                rc = 2u;
            } else {
                nio = 0u;
                res = F_READ(sd_fil, dst, want, &nio);
                if (res != 0) {
                    rsmp_ul_chunk_bytes = 0u;
                    rc = 3u;
                } else {
                    uint32_t ns;
                    uint32_t total = rsmp_rec_samples;
                    nio &= ~1u;
                    ns = nio >> 1;
                    for (i = 0u; i < ns; i++) {
                        int32_t x = (int16_t)((uint16_t)dst[2u * i] | ((uint16_t)dst[2u * i + 1u] << 8));
                        int32_t diff = (x - rsmp_dc_x) << 9;
                        int32_t decay = (rsmp_dc_y >= 0) ? (rsmp_dc_y >> 9) : -((-rsmp_dc_y) >> 9);
                        int32_t s;
                        uint32_t idx = rsmp_ul_read_pos + i;
                        uint16_t u;
                        rsmp_dc_x = x;
                        rsmp_dc_y = diff + rsmp_dc_y - decay;
                        s = (rsmp_dc_y + 256) >> 9;
                        s = (s * (int32_t)rsmp_norm_q8 + 128) >> 8;
                        if (idx < 64u) {
                            s = (s * (int32_t)idx) >> 6;
                        } else if (total > 128u && idx >= total - 128u) {
                            int32_t rem = (int32_t)(total - 1u - idx);
                            if (rem < 0) rem = 0;
                            s = (s * rem) >> 7;
                        }
                        if (s > 32767) s = 32767;
                        else if (s < -32767) s = -32767;
                        u = (uint16_t)(int16_t)s;
                        dst[2u * i] = (uint8_t)(u >> 8);
                        dst[2u * i + 1u] = (uint8_t)(u & 0xFFu);
                    }
                    rsmp_ul_read_pos += ns;
                    rsmp_ul_chunk_bytes = nio;
                    rc = (nio > 0u) ? 0u : 4u;
                }
            }
        } else if (subcmd == 15u) {
            if (rsmp_fil_open != 0u) {
                F_CLOSE(sd_fil);
                rsmp_fil_open = 0u;
            }
            rc = 0u;
        }
        rsmp_sd_rc = rc;
#ifndef HOST_TEST
        __asm__ volatile("dmb" ::: "memory");
#endif
        rsmp_sd_done = 1u;
        return rc;
    }
    if (rsmp_fil_open != 0u) return 1u;
    if (subcmd == 0u) {
        /* SCAN both standalone bank files for saved slot bitmaps */
        sd_scan_locked();
        return sd_present ? 0u : 1u;
    }

    if (slot >= 160u) return 1u;             /* v5.2.43: expanded from 96 to 160 */

    if (subcmd == 1u || subcmd == 3u) {
        /* SAVE WARPS (64 B) or LXR (1280 B) slot with EOF 0xFF gap-fill */
        uint32_t is_lxr = (subcmd == 3u) ? 1u : 0u;
        uint32_t rec_sz = is_lxr ? 1280u : 64u;
        const char *path = is_lxr ? SD_LXR_PATH : SD_WARPS_PATH;
        uint32_t cur_sz, ofs;
        int cres;

        if (!sd_scanned) sd_scan_locked();
        memset(sd_fil, 0, sizeof(sd_fil));
        res = F_OPEN(sd_fil, path, 0x13u);
        if (res != 0) return 2u;
        sd_present = 1u;
        sd_scanned = 1u;

        cur_sz = sd_fil[3]; /* FIL.fsize at offset +12 */
        ofs = slot * rec_sz;
        if (ofs > cur_sz) {
            res = F_LSEEK(sd_fil, cur_sz);
            if (res == 0) {
                memset(sd_rec, 0xFF, 1280u);
                while (cur_sz < ofs && res == 0) {
                    uint32_t chunk = ofs - cur_sz;
                    if (chunk > 1280u) chunk = 1280u;
                    nio = 0u;
                    res = F_WRITE(sd_fil, sd_rec, chunk, &nio);
                    if (res != 0 || nio != chunk) {
                        if (res == 0) res = 3;
                        break;
                    }
                    cur_sz += chunk;
                }
            }
        } else {
            res = F_LSEEK(sd_fil, ofs);
        }

        memset(sd_rec, 0xFF, rec_sz);
        if (!is_lxr) {
            uint16_t crc;
            warps_get_state(sd_rec + 8u);
            sd_rec[8] = (uint8_t)slot;
            crc = crc16_ccitt(sd_rec + 8u, 52u);
            sd_rec[0] = 'W'; sd_rec[1] = 'P'; sd_rec[2] = '5'; sd_rec[3] = '1';
            sd_rec[4] = 52u; sd_rec[5] = 0u;
            sd_rec[6] = (uint8_t)(crc & 0xFFu); sd_rec[7] = (uint8_t)(crc >> 8);
        } else {
            uint32_t klen;
            uint16_t crc;
            klen = lxr_serialize_full_kit(sd_rec + 8u); /* 1192 B */
            sd_rec[8] = (uint8_t)slot;
            crc = crc16_ccitt(sd_rec + 8u, klen);
            sd_rec[0] = 'L'; sd_rec[1] = 'X'; sd_rec[2] = '5'; sd_rec[3] = '1';
            sd_rec[4] = (uint8_t)(klen & 0xFFu); sd_rec[5] = (uint8_t)(klen >> 8);
            sd_rec[6] = (uint8_t)(crc & 0xFFu); sd_rec[7] = (uint8_t)(crc >> 8);
        }

        nio = 0u;
        if (res == 0) res = F_WRITE(sd_fil, sd_rec, rec_sz, &nio);
        cres = F_CLOSE(sd_fil);
        if (res == 0) res = cres;
        if (res == 0 && nio == rec_sz) {
            if (is_lxr) sd_mask_l[slot >> 5] |= 1u << (slot & 31u);
            else        sd_mask_w[slot >> 5] |= 1u << (slot & 31u);
            return 0u;
        }
        return 3u;
    }

    if (subcmd == 2u || subcmd == 4u) {
        /* LOAD WARPS (64 B) or LXR (1280 B) slot */
        uint32_t is_lxr = (subcmd == 4u) ? 1u : 0u;
        uint32_t rec_sz = is_lxr ? 1280u : 64u;
        const char *path = is_lxr ? SD_LXR_PATH : SD_WARPS_PATH;
        uint32_t *mask = is_lxr ? sd_mask_l : sd_mask_w;
        memset(sd_fil, 0, sizeof(sd_fil));
        res = F_OPEN(sd_fil, path, 0x01u);
        if (res == 4) {
            mask[slot >> 5] &= ~(1u << (slot & 31u));
            return 2u;
        }
        if (res != 0) return 2u;
        res = F_LSEEK(sd_fil, slot * rec_sz);
        nio = 0u;
        if (res == 0) res = F_READ(sd_fil, sd_rec, rec_sz, &nio);
        F_CLOSE(sd_fil);
        if (res == 0 && nio == rec_sz && rec_valid(sd_rec, is_lxr ? 'L' : 'W', is_lxr ? 'X' : 'P', is_lxr ? 1192u : 52u))
            return 0u;
        if (res == 0)
            mask[slot >> 5] &= ~(1u << (slot & 31u));
        return 4u;
    }

    if (subcmd == 5u || subcmd == 6u) {
        /* v5.2.116 DELETE: zero the WARPS (5) or LXR (6) slot record in the
         * sidecar file, gap-filling with 0xFF first if the file is shorter.
         * A 0xFF record fails rec_valid, so the next scan cannot resurrect it. */
        uint32_t is_lxr = (subcmd == 6u) ? 1u : 0u;
        uint32_t rec_sz = is_lxr ? 1280u : 64u;
        const char *path = is_lxr ? SD_LXR_PATH : SD_WARPS_PATH;
        uint32_t *mask = is_lxr ? sd_mask_l : sd_mask_w;
        uint32_t cur_sz, ofs;
        int cres;

        if (!sd_scanned) sd_scan_locked();
        memset(sd_fil, 0, sizeof(sd_fil));
        res = F_OPEN(sd_fil, path, 0x13u);
        if (res != 0) return 2u;
        cur_sz = sd_fil[3]; /* FIL.fsize at offset +12 */
        ofs = slot * rec_sz;
        if (ofs > cur_sz) {
            res = F_LSEEK(sd_fil, cur_sz);
            if (res == 0) {
                memset(sd_rec, 0xFF, 1280u);
                while (cur_sz < ofs && res == 0) {
                    uint32_t chunk = ofs - cur_sz;
                    if (chunk > 1280u) chunk = 1280u;
                    nio = 0u;
                    res = F_WRITE(sd_fil, sd_rec, chunk, &nio);
                    if (res != 0 || nio != chunk) {
                        if (res == 0) res = 3;
                        break;
                    }
                    cur_sz += chunk;
                }
            }
        } else {
            res = F_LSEEK(sd_fil, ofs);
        }

        memset(sd_rec, 0xFF, rec_sz);
        nio = 0u;
        if (res == 0) res = F_WRITE(sd_fil, sd_rec, rec_sz, &nio);
        cres = F_CLOSE(sd_fil);
        if (res == 0) res = cres;
        if (res == 0 && nio == rec_sz) {
            mask[slot >> 5] &= ~(1u << (slot & 31u));
            return 0u;
        }
        return 3u;
    }
    return 1u;
}

static uint32_t post_storage_op3(uint32_t subcmd, uint32_t arg1, uint32_t arg2)
{
    uint32_t req[18];
    void *worker;
    memset(req, 0, sizeof(req));
    req[0] = 0x57u;
    req[1] = subcmd;
    req[2] = arg1;
    req[3] = arg2;
    worker = STORAGE_WORKER;
    if (!worker) return 1u;
    return WORKER_POST(worker, req);
}

static uint32_t post_storage_op(uint32_t subcmd, uint32_t slot)
{
    return post_storage_op3(subcmd, slot, 0u);
}

__attribute__((used))
uint32_t de_sd_preset_op(uint32_t op, uint32_t track, uint32_t slot)
{
    ensure_bss_init();
    if (rsmp_fil_open != 0u && op != 0u && op != 3u) return 1u;
    if (op == 0u) {
        pack_ensure_scanned();
        if (!sd_scanned) {
#ifndef HOST_TEST
            uint32_t cur_ms = *((volatile const uint32_t *)0x2000081Cu);
            if (!sd_scan_tried || (uint32_t)(cur_ms - sd_scan_ms) >= 2048u) {
                sd_scan_tried = 1u;
                sd_scan_ms = cur_ms;
                post_storage_op(0u, 0u);
            }
#else
            post_storage_op(0u, 0u);
#endif
        }
        return sd_present || (pack_scanned_id != 0u && pack_scanned_id < 32u);
    }
    if (op == 3u) {
        if (STOCK_S1_MODE && track == 0u) return 0u;
        if (track > 1u || slot >= 160u) return 0u;  /* v5.2.43: expanded from 96 to 160 */
        pack_ensure_scanned();
        const uint32_t *m = (track == 0u) ? sd_mask_w : sd_mask_l;
        const uint32_t *pm = (track == 0u) ? pack_mask_w : pack_mask_l;
        return pack_slot_present(m, slot) || pack_slot_present(pm, slot);
    }
    if (STOCK_S1_MODE && track == 0u) return 1u;
    if (track > 1u || slot >= 160u) return 1u;      /* v5.2.43: expanded from 96 to 160 */
    pack_ensure_scanned();
    if (op == 1u) {
        uint32_t rc = pack_save_slot(track, slot) ? 1u : 0u;
        if (rc == 0u) {
            if (track == 0u)
                warps_set_preset_idx((uint8_t)slot);
            else
                lxr_set_kit_slot((uint8_t)slot);
            telem_force = 1u;
        }
        return rc;
    }
    if (op == 2u) {
        uint32_t *pm = (track == 0u) ? pack_mask_w : pack_mask_l;
        uint32_t *m = (track == 0u) ? sd_mask_w : sd_mask_l;
        if (pack_slot_present(pm, slot)) {
            if (pack_load_slot(track, slot) == 0u) {
                if (track == 0u) warps_set_preset_idx((uint8_t)slot);
                else lxr_set_kit_slot((uint8_t)slot);
                return 0u;
            }
            pm[slot >> 5] &= ~(1u << (slot & 31u));
        }
        if (pack_slot_present(m, slot)) {
            if (post_storage_op(track == 0u ? 2u : 4u, slot) == 0u) {
                if (track == 0u) {
                    warps_set_state(sd_rec + 8u);
                    warps_set_preset_idx((uint8_t)slot);
                    warps_dirty = 1u;
                } else {
                    lxr_deserialize_full_kit(sd_rec + 8u, (uint8_t)slot);
                    lxr_dirty = 1u;
                }
                telem_force = 1u;
                return 0u;
            }
        }
        if (track == 0u && slot < 96u) {
            warps_load_preset(slot);
            warps_dirty = 1u;
            telem_force = 1u;
            return 0u;
        }
        if (track == 1u && slot < 85u) {
            lxr_load_kit((uint8_t)slot);
            lxr_dirty = 1u;
            telem_force = 1u;
            return 0u;
        }
        return 1u;
    }
    if (op == 4u) {
        /* v5.2.116: delete a user slot (Clear + preset pad). Factory ROM is
         * not deletable. Zero the active-pack bank record and the sidecar
         * file record (if any), clear both masks, and report success so the
         * UI can flash the slot. Idempotent: an already-empty slot returns 0. */
        if (track == 0u && slot < 96u) return 1u;
        if (track == 1u && slot < 85u) return 1u;
        {
            uint32_t failed = 0u;
            uint32_t posted = 0u;
            uint32_t pack_hit = 0u;
            uint32_t *pm = (track == 0u) ? pack_mask_w : pack_mask_l;
            uint32_t *m = (track == 0u) ? sd_mask_w : sd_mask_l;
            if (pack_slot_present(pm, slot)) {
                pack_hit = 1u;
                if (pack_delete_slot(track, slot) != 0u) failed = 1u;
            } else {
                pm[slot >> 5] &= ~(1u << (slot & 31u));
            }
            if (pack_slot_present(m, slot)) {
                if (post_storage_op(track == 0u ? 5u : 6u, slot) != 0u) failed = 1u;
                posted = 1u;
            } else if (!sd_scanned && !posted) {
                /* Mask untrustworthy (sidecar scan never ran): best effort. */
                post_storage_op(track == 0u ? 5u : 6u, slot);
                posted = 1u;
            }
            if (posted)
                m[slot >> 5] &= ~(1u << (slot & 31u));
            if (pack_hit || posted || failed) telem_force = 1u;
            return failed ? 1u : 0u;
        }
    }
    return 1u;
}

/* ---- Live USB-MIDI Telemetry (34-byte 7-bit SysEx: F0 7D 57 4C 41 01 ... F7) ---- */
static uint8_t  last_telem[34];
static uint8_t  telem_has_sent;
static uint32_t telem_last_ms;

static uint8_t stock_param_get(uint32_t grp, uint32_t idx)
{
#ifndef HOST_TEST
    volatile const uint32_t *cb = (volatile const uint32_t *)0x200069B0u;
    if (cb[0] != 0u && cb[1] != 0u) {
        typedef uint32_t (*fn_getter_t)(uint32_t grp, uint32_t p);
        return (uint8_t)(((fn_getter_t)0x08036193u)(grp, idx) & 127u);
    }
#else
    (void)grp; (void)idx;
#endif
    return 0u;
}

static void stock_param_set(uint32_t grp, uint32_t idx, uint32_t val)
{
#ifndef HOST_TEST
    volatile const uint32_t *cb = (volatile const uint32_t *)0x200069B0u;
    if (cb[0] != 0u && cb[1] != 0u) {
        typedef uint32_t (*fn_setter_t)(uint32_t obj, uint32_t grp, uint32_t p, uint32_t v);
        (void)((fn_setter_t)0x08029A1Du)(cb[1], grp, idx, val & 127u);
    }
#else
    (void)grp; (void)idx; (void)val;
#endif
}

static uint8_t stock_drum_get(uint32_t idx)
{
    return stock_param_get(0x10u, idx);
}

__attribute__((used))
uint32_t de_telemetry_poll(uint8_t *out_syx, uint32_t force)
{
    uint8_t pkt[34];
    uint32_t i, cur_ms = 0u, changed = 0u;
    uint8_t act_trk, s1_pg, s2_pg, s2_vc, s1_pre, s2_pre, ext_src, ext_mode, shift, psave_arm, hw_trk, qtrk, flags;

    ensure_bss_init();
    if (!out_syx) return 0u;

#ifndef HOST_TEST
    cur_ms = *((volatile const uint32_t *)0x2000081Cu);
    if (!force && !telem_force && cur_ms != 0u && telem_has_sent && (cur_ms - telem_last_ms) < 24u)
        return 0u;
    {
        volatile const uint8_t *rs = (volatile const uint8_t *)0x20046000u;
        volatile const uint8_t *ctrl = (volatile const uint8_t *)0x20040B10u;
        uint32_t cur_v = *(volatile const uint32_t *)(ctrl + 0x6Cu);
        uint32_t trk_v = *(volatile const uint32_t *)(ctrl + 0x2Cu);
        act_trk   = rs[0x0Du];
        s1_pg     = rs[0x04u];
        s2_pg     = rs[0x07u];
        s2_vc     = rs[0x08u];
        s1_pre    = rs[0x14u];
        s2_pre    = rs[0x15u];
        ext_src   = warps_get_ext_src();
        ext_mode  = warps_get_ext_mode();
        psave_arm = rs[0x28u];
        shift     = rs[0x30u];
        if (rs[0x31u]) { force = 1u; *((volatile uint8_t *)0x20046031u) = 0u; }
        if (cur_v != 0u) {
            if (cur_v == trk_v) {
                uint8_t sc = ctrl[0x152u];
                if (sc <= 8u)       hw_trk = 0u;
                else if (sc <= 17u) hw_trk = 1u;
                else if (sc <= 26u) hw_trk = 2u;
                else if (sc <= 35u) hw_trk = 3u;
                else if (sc <= 43u) hw_trk = 4u;
                else if (sc <= 51u) hw_trk = 5u;
                else if (sc <= 59u) hw_trk = 6u;
                else if (sc <= 67u) hw_trk = 7u;
                else                hw_trk = 0x7Fu;
            } else {
                hw_trk = 0x7Fu;
            }
        } else {
            hw_trk = (act_trk <= 7u) ? act_trk : 0x7Fu;
        }
    }
#else
    act_trk = 0u; s1_pg = 0u; s2_pg = 0u; s2_vc = 0u;
    s1_pre = warps_get_preset_idx(); s2_pre = lxr_get_kit_idx();
    ext_src = warps_get_ext_src(); ext_mode = warps_get_ext_mode();
    psave_arm = 0u; shift = 0u; hw_trk = 0u;
#endif

    if (prev_hw_trk != 0xFFu && hw_trk != prev_hw_trk)
        web_trk_ovr = 0xFFu;
    prev_hw_trk = hw_trk;

    if ((!STOCK_S1_MODE && web_trk_ovr == 0u) || web_trk_ovr == 1u || (web_trk_ovr >= 4u && web_trk_ovr <= 7u)) {
        qtrk = web_trk_ovr;
    } else if ((!STOCK_S1_MODE && hw_trk == 0u) || hw_trk == 1u || (hw_trk >= 4u && hw_trk <= 7u)) {
        qtrk = hw_trk;
        last_synth_trk = hw_trk;
    } else {
        qtrk = (last_synth_trk == 1u || (last_synth_trk >= 4u && last_synth_trk <= 7u)) ? last_synth_trk : (STOCK_S1_MODE ? 1u : 0u);
    }

    if (STOCK_S1_MODE) { ext_src = 0u; ext_mode = 0u; }
    flags = (sd_present ? 1u : 0u)
          | ((!STOCK_S1_MODE && s1_pre < 160u && (((sd_mask_w[s1_pre >> 5] | pack_mask_w[s1_pre >> 5]) >> (s1_pre & 31u)) & 1u)) ? 2u : 0u)
          | ((s2_pre < 160u && (((sd_mask_l[s2_pre >> 5] | pack_mask_l[s2_pre >> 5]) >> (s2_pre & 31u)) & 1u)) ? 4u : 0u)
          | ((uint8_t)((qtrk & 7u) << 3))
          | ((web_trk_ovr != 0xFFu) ? 64u : 0u);

    pkt[0]  = 0xF0u;
    pkt[1]  = 0x7Du;
    pkt[2]  = 'W';
    pkt[3]  = 'L';
    pkt[4]  = 'A';
    pkt[5]  = 0x01u;
    pkt[6]  = hw_trk & 0x7Fu;
    pkt[7]  = (uint8_t)(((int32_t)(int8_t)s1_pg + 2) & 7);
    pkt[8]  = (uint8_t)(((int32_t)(int8_t)s2_pg + 2) & 7);
    pkt[9]  = s2_vc & 15u;
    pkt[10] = s1_pre & 127u;
    pkt[11] = s2_pre & 127u;
    pkt[12] = ext_src & 15u;
    pkt[13] = (uint8_t)((ext_mode & 3u) | (STOCK_S1_MODE ? 0u : ((warps_get_knob_raw(0, 1u, 0u) & 15u) << 2)));
    pkt[14] = shift & 1u;
    pkt[15] = (uint8_t)((psave_arm & 1u)
                      | (((s1_pre >> 7) & 1u) << 1)
                      | (((s2_pre >> 7) & 1u) << 2));
    pkt[16] = flags & 127u;

    if (qtrk >= 4u && qtrk <= 7u) {
        uint32_t d = (uint32_t)(qtrk - 4u);
        uint32_t dp = d ^ 1u;
        for (i = 0u; i < 7u; i++) {
            pkt[17u + i] = stock_drum_get(7u * d + i);
            pkt[25u + i] = stock_drum_get(7u * dp + i);
        }
        pkt[24] = drum_se_ui[d][0]; /* sample start UI echo (drum d) */
        pkt[32] = drum_se_ui[d][1]; /* sample end UI echo (drum d) */
    } else {
        for (i = 0u; i < 8u; i++) {
            if (qtrk == 0u) {
                pkt[17u + i] = warps_get_knob_raw((int8_t)s1_pg, (uint8_t)i, 0u) & 127u;
                pkt[25u + i] = warps_get_knob_raw((int8_t)s1_pg, (uint8_t)i, 1u) & 127u;
            } else {
                uint8_t v = lxr_get_knob_raw((int8_t)s2_pg, s2_vc, (uint8_t)i) & 127u;
                pkt[17u + i] = v;
                pkt[25u + i] = v;
            }
        }
    }
    pkt[33] = 0xF7u;

    /* Probe readback (cmd 0x08): publish the low/mid result bytes over the
     * SE-echo slots. In drum view pkt[24]/pkt[32] are the SE echo bytes; in
     * other views they are knob-raw byte 7 — the transient overwrite is
     * acceptable for the probe build (the page parses readback only right
     * after sending cmd 0x08). */
    if (probe_result_valid) {
        probe_result_valid = 0u;
        pkt[24]  = (uint8_t)(probe_result & 0x7Fu);
        pkt[32]  = (uint8_t)((probe_result >> 7) & 0x7Fu);
        pkt[15] |= (uint8_t)(((probe_result >> 14) & 0x03u) << 3);
    }

    for (i = 0u; i < 34u; i++) {
        if (pkt[i] != last_telem[i]) { changed = 1u; break; }
    }
    if (!changed && !force && !telem_force && telem_has_sent)
        return 0u;

    memcpy(last_telem, pkt, 34u);
    memcpy(out_syx, pkt, 34u);
    telem_has_sent = 1u;
    telem_force = 0u;
    telem_last_ms = cur_ms;
    return 34u;
}

__attribute__((used))
uint32_t de_telemetry_rx(const uint8_t *buf, uint32_t len)
{
    uint8_t cmd;
    ensure_bss_init();
    if (!buf || len < 6u) return 0u;
    if (buf[0] != 0xF0u || buf[1] != 0x7Du || buf[2] != 'W' || buf[3] != 'L')
        return 0u;
    cmd = buf[4];
    if (cmd == 0x01u) {
        telem_force = 1u;
        return 1u;
    }
    if (cmd == 0x02u && len >= 12u) {
        uint8_t trk = buf[5], pg2 = buf[6], vc = buf[7], kb = buf[8], val = buf[9], sh = buf[10];
        if (!STOCK_S1_MODE && trk == 0u && kb < 8u && pg2 >= 1u && pg2 <= 4u) {
            warps_set_knob_raw((int8_t)((int32_t)pg2 - 2), kb, val, sh & 1u);
            warps_dirty = 1u;
            telem_force = 1u;
        } else if (trk == 1u && kb < 8u && pg2 <= 4u) {
            lxr_set_knob_raw((int8_t)((int32_t)pg2 - 2), vc & 15u, kb, val, sh & 1u);
            lxr_dirty = 1u;
            telem_force = 1u;
        }
        return 1u;
    }
    if (cmd == 0x03u && len >= 9u) {
        uint8_t trk = buf[5], pg2 = buf[6], vc = buf[7];
#ifndef HOST_TEST
        volatile uint8_t *rs = (volatile uint8_t *)0x20046000u;
        if (!STOCK_S1_MODE && trk == 0u && pg2 >= 1u && pg2 <= 4u) rs[0x04u] = (uint8_t)((int32_t)pg2 - 2);
        else if (trk == 1u && pg2 <= 4u) {
            rs[0x07u] = (uint8_t)((int32_t)pg2 - 2);
            rs[0x08u] = vc & 15u;
        }
#else
        (void)trk; (void)pg2; (void)vc;
#endif
        telem_force = 1u;
        return 1u;
    }
    if (cmd == 0x04u && len >= 7u) {
        uint8_t ovr = buf[5];
        if ((!STOCK_S1_MODE && ovr == 0u) || ovr == 1u || (ovr >= 4u && ovr <= 7u)) {
            web_trk_ovr = ovr;
            telem_force = 1u;
        } else if (ovr == 0x7Fu) {
            web_trk_ovr = 0xFFu;
            telem_force = 1u;
        }
        return 1u;
    }
    if (cmd == 0x05u && len >= 9u) {
        /* Per-drum sample start/end: [drum 0..3, slot 0=start/1=end, ui 0..127].
         * Shadow + dirty; de_sync_dsp streams normalized Q23 values to X:$3730..$3737. */
        uint32_t drum = buf[5] & 3u, slot = buf[6] & 1u, ui = buf[7] & 0x7Fu;
        drum_pad_record_edit(drum, 5u + slot, ui);
        drum_se_raw[drum][slot] = drum_se_to_q23(slot, ui);
        drum_se_ui[drum][slot]  = (uint8_t)ui;
        drum_se_set |= (uint8_t)(1u << drum);
        drum_se_dirty = 1u;
        telem_force = 1u;
        return 1u;
    }
    if (cmd == 0x06u && len >= 13u) {
        /* Probe: raw Core 0 write (7-bit MIDI-legal packing: 3x addr, 4x val).
         * Staged for de_sync_dsp, which emits it as the first pair of the
         * tick (before any SE/warps/lxr traffic). */
        probe_write_addr = (((uint32_t)buf[5] & 0x03u) << 14)
                         | (((uint32_t)buf[6] & 0x7Fu) << 7)
                         |  ((uint32_t)buf[7] & 0x7Fu);
        probe_write_val  = (((uint32_t)buf[8] & 0x07u) << 21)
                         | (((uint32_t)buf[9] & 0x7Fu) << 14)
                         | (((uint32_t)buf[10] & 0x7Fu) << 7)
                         |  ((uint32_t)buf[11] & 0x7Fu);
        probe_write_pending = 1u;
        return 1u;
    }
    if (cmd == 0x08u && len >= 9u) {
        /* Probe: Core 0 read (7-bit MIDI-legal packing: 3x addr). de_sync_dsp
         * executes the readback at the top of the next tick; de_telemetry_poll
         * publishes the 16-bit result via pkt[24], pkt[32], and pkt[15] bits 3..4. */
        probe_read_addr = (((uint32_t)buf[5] & 0x03u) << 14)
                        | (((uint32_t)buf[6] & 0x7Fu) << 7)
                        |  ((uint32_t)buf[7] & 0x7Fu);
        probe_read_pending = 1u;
        return 1u;
    }
    return 1u;
}

#ifdef HOST_TEST
/* Host-test-only accessor into the probe staging state (no ARM surface):
 * 0=write_pending, 1=read_pending, 2=write_addr, 3=write_val, 4=read_addr */
uint32_t de_probe_dbg(uint32_t idx)
{
    switch (idx) {
    case 0u: return (uint32_t)probe_write_pending;
    case 1u: return (uint32_t)probe_read_pending;
    case 2u: return probe_write_addr;
    case 3u: return probe_write_val;
    case 4u: return probe_read_addr;
    default: return 0xFFFFFFFFu;
    }
}

/* Host-test-only: stage a fake readback result so de_telemetry_poll's
 * publication path can be asserted without hardware. */
void de_probe_set_result(uint32_t val)
{
    probe_result = val;
    probe_result_valid = 1u;
    telem_force = 1u;
}
#endif

/* ---- On-Device Master Audio Resampler Runtime ---- */
#ifndef HOST_TEST
typedef uint32_t (*fn_rsmp_read_x_t)(uint32_t core, uint32_t addr);
typedef void     (*fn_rsmp_write_x_t)(uint32_t core, uint32_t val_shl8, uint32_t addr);
typedef void     (*fn_rsmp_bulk_addr_t)(uint32_t core, uint32_t addr_shr8);
typedef void     (*fn_rsmp_bulk_ctl_t)(uint32_t core);
typedef void     (*fn_rsmp_dma_w_t)(uint32_t core, const void *buf, uint32_t len);

#define RSMP_DSP_READ_X    ((fn_rsmp_read_x_t)0x08029345u)
#define RSMP_DSP_WRITE_X   ((fn_rsmp_write_x_t)0x080292F9u)
#define RSMP_DSP_BULK_ADDR ((fn_rsmp_bulk_addr_t)0x080294ADu)
#define RSMP_BULK_ENTER    ((fn_rsmp_bulk_ctl_t)0x080295E5u)
#define RSMP_BULK_LEAVE    ((fn_rsmp_bulk_ctl_t)0x08029627u)
#define RSMP_DMA_WRITE     ((fn_rsmp_dma_w_t)0x0802968Fu)
#define RSMP_ADDR_CACHE    (*(volatile uint16_t *)0x20003D00u)
#define RSMP_IN_BULK       (*(volatile uint8_t *)0x2004600Eu)
#define RSMP_HAL_TICK      (*(volatile const uint32_t *)0x2000081Cu)
#else
static uint32_t rsmp_host_tick;
static uint32_t rsmp_host_read_x(uint32_t core, uint32_t addr) { (void)core; return (addr == 0x802Cu) ? 0x80000000u : 0u; }
static void     rsmp_host_write_x(uint32_t core, uint32_t v, uint32_t addr) { (void)core; (void)v; (void)addr; }
static void     rsmp_host_bulk_addr(uint32_t core, uint32_t a) { (void)core; (void)a; }
static void     rsmp_host_bulk_ctl(uint32_t core) { (void)core; }
static void     rsmp_host_dma_w(uint32_t core, const void *b, uint32_t l) { (void)core; (void)b; (void)l; }
static uint16_t rsmp_host_acache;
static uint8_t  rsmp_host_in_bulk;
#define RSMP_DSP_READ_X    rsmp_host_read_x
#define RSMP_DSP_WRITE_X   rsmp_host_write_x
#define RSMP_DSP_BULK_ADDR rsmp_host_bulk_addr
#define RSMP_BULK_ENTER    rsmp_host_bulk_ctl
#define RSMP_BULK_LEAVE    rsmp_host_bulk_ctl
#define RSMP_DMA_WRITE     rsmp_host_dma_w
#define RSMP_ADDR_CACHE    rsmp_host_acache
#define RSMP_IN_BULK       rsmp_host_in_bulk
#define RSMP_HAL_TICK      rsmp_host_tick
#endif

static inline uint32_t rsmp_ov_get(uint32_t d, uint32_t slot, uint32_t *addr, uint32_t *len)
{
    uint8_t idx = rsmp_slot_idx[d & 3u][slot & 63u];
    if (idx == 0u || idx > RSMP_POOL_MAX) {
        if (addr) *addr = 0u;
        if (len) *len = 0u;
        return 0u;
    }
    const uint8_t *p = RSMP_POOL[idx - 1u];
    uint32_t a = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
    uint32_t l = (uint32_t)p[3] | ((uint32_t)p[4] << 8) | ((uint32_t)p[5] << 16);
    if (l == 0u) {
        if (addr) *addr = 0u;
        if (len) *len = 0u;
        return 0u;
    }
    if (addr) *addr = a;
    if (len) *len = l;
    return 1u;
}

static void rsmp_proj_upsert(uint32_t d, uint32_t slot, uint16_t sid, uint8_t norm_q4)
{
    uint8_t tag = (uint8_t)(((d & 3u) << 6) | (slot & 63u));
    uint32_t i;
    if (sid == 0u) return;
    for (i = 0u; i < rsmp_proj_cnt; i++) {
        if (rsmp_proj_list[i][0] == tag) {
            rsmp_proj_list[i][1] = (uint8_t)(sid & 0xFFu);
            rsmp_proj_list[i][2] = (uint8_t)((sid >> 8) & 0xFFu);
            rsmp_proj_list[i][3] = norm_q4;
            return;
        }
    }
    if (rsmp_proj_cnt < RSMP_PROJ_MAX) {
        uint8_t *dst = rsmp_proj_list[rsmp_proj_cnt++];
        dst[0] = tag;
        dst[1] = (uint8_t)(sid & 0xFFu);
        dst[2] = (uint8_t)((sid >> 8) & 0xFFu);
        dst[3] = norm_q4;
    }
}

static void rsmp_proj_remove(uint32_t d, uint32_t slot)
{
    uint8_t tag = (uint8_t)(((d & 3u) << 6) | (slot & 63u));
    uint32_t i, j;
    for (i = 0u; i < rsmp_proj_cnt; i++) {
        if (rsmp_proj_list[i][0] == tag) {
            for (j = i + 1u; j < rsmp_proj_cnt; j++) {
                rsmp_proj_list[j - 1u][0] = rsmp_proj_list[j][0];
                rsmp_proj_list[j - 1u][1] = rsmp_proj_list[j][1];
                rsmp_proj_list[j - 1u][2] = rsmp_proj_list[j][2];
                rsmp_proj_list[j - 1u][3] = rsmp_proj_list[j][3];
            }
            rsmp_proj_cnt--;
            return;
        }
    }
}

static uint32_t rsmp_ov_set(uint32_t d, uint32_t slot, uint32_t addr, uint32_t len,
                            const uint8_t orig_par4[4], uint16_t sid, uint8_t norm_q4,
                            uint32_t apply_neutral)
{
    uint32_t dd = d & 3u;
    uint32_t ss = slot & 63u;
    uint8_t idx = rsmp_slot_idx[dd][ss];
    uint32_t is_new = 0u;
    if (idx == 0u || idx > RSMP_POOL_MAX) {
        uint32_t i;
        for (i = 0u; i < RSMP_POOL_MAX; i++) {
            const uint8_t *q = RSMP_POOL[i];
            if ((q[3] | q[4] | q[5]) == 0u) {
                idx = (uint8_t)(i + 1u);
                break;
            }
        }
        if (idx == 0u) return 0u;
        rsmp_slot_idx[dd][ss] = idx;
        is_new = 1u;
    }
    {
        uint8_t *p = RSMP_POOL[idx - 1u];
        p[0]  = (uint8_t)(addr & 0xFFu); p[1] = (uint8_t)((addr >> 8) & 0xFFu); p[2] = (uint8_t)((addr >> 16) & 0xFFu);
        p[3]  = (uint8_t)(len & 0xFFu);  p[4] = (uint8_t)((len >> 8) & 0xFFu);  p[5] = (uint8_t)((len >> 16) & 0xFFu);
        if (is_new) {
            p[6] = orig_par4[0] & 127u; /* orig pitch */
            p[7] = orig_par4[1] & 127u; /* orig decay */
            p[8] = orig_par4[2] & 127u; /* orig start */
            p[9] = orig_par4[3] & 127u; /* orig end */
        }
        p[10] = (uint8_t)(sid & 0xFFu);
        p[11] = (uint8_t)((sid >> 8) & 0xFFu);
        p[12] = norm_q4;
        p[13] = 0u;
    }
    if (apply_neutral != 0u) {
        uint8_t *dp = DRUM_PAD_PAR[dd][ss];
        dp[1] = 64u;  /* neutral pitch (1:1 rate) */
        dp[2] = 127u; /* infinite sustain (X:$A5 = 0) so recorded samples play full length */
        dp[5] = 0u;   /* start = 0 */
        dp[6] = 127u; /* end = 127 */
        drum_pad_set_mod(dd, ss);
        rsmp_par_push_mask |= (uint8_t)(1u << dd);
    }
    rsmp_ov_dirty |= (uint8_t)(1u << dd);
    return 1u;
}

static void rsmp_ov_clear(uint32_t d, uint32_t slot, uint32_t restore_par)
{
    uint32_t dd = d & 3u;
    uint32_t ss = slot & 63u;
    uint8_t idx = rsmp_slot_idx[dd][ss];
    if (idx > 0u && idx <= RSMP_POOL_MAX) {
        uint8_t *p = RSMP_POOL[idx - 1u];
        if (restore_par) {
            uint8_t *dp = DRUM_PAD_PAR[dd][ss];
            dp[1] = p[6] & 127u;
            dp[2] = p[7] & 127u;
            dp[5] = p[8] & 127u;
            dp[6] = p[9] & 127u;
            drum_pad_set_mod(dd, ss);
            rsmp_par_push_mask |= (uint8_t)(1u << dd);
        }
        memset(p, 0, 14u);
    }
    rsmp_slot_idx[dd][ss] = 0u;
    rsmp_ov_dirty |= (uint8_t)(1u << dd);
}

static void rsmp_evict_overlapping(uint32_t keep_d, uint32_t keep_slot, uint32_t new_addr, uint32_t new_len)
{
    uint32_t new_end = new_addr + new_len + 256u;
    uint32_t od, os;
    for (od = 0u; od < 4u; od++) {
        for (os = 0u; os < 64u; os++) {
            uint32_t oa = 0u, ol = 0u;
            if (od == keep_d && os == keep_slot) continue;
            if (!rsmp_ov_get(od, os, &oa, &ol)) continue;
            if (oa < new_end && new_addr < (oa + ol + 256u)) {
                rsmp_ov_clear(od, os, 1u);
                rsmp_proj_remove(od, os);
            }
        }
    }
}

static void rsmp_ov_clear_all(uint32_t mark_dirty, uint32_t restore_par)
{
    if (restore_par != 0u) {
        uint32_t d, s;
        for (d = 0u; d < 4u; d++) {
            for (s = 0u; s < 64u; s++) {
                uint8_t idx = rsmp_slot_idx[d][s];
                const uint8_t *p;
                uint8_t *dp;
                if (idx == 0u || idx > RSMP_POOL_MAX) continue;
                p = RSMP_POOL[idx - 1u];
                if ((p[3] | p[4] | p[5]) == 0u) continue;
                dp = DRUM_PAD_PAR[d][s];
                dp[1] = p[6] & 127u;
                dp[2] = p[7] & 127u;
                dp[5] = p[8] & 127u;
                dp[6] = p[9] & 127u;
                drum_pad_set_mod(d, s);
                rsmp_par_push_mask |= (uint8_t)(1u << d);
            }
        }
    } else {
        rsmp_par_push_mask = 0u;
    }
    memset(rsmp_slot_idx, 0, sizeof(rsmp_slot_idx));
    memset(RSMP_POOL, 0, RSMP_POOL_MAX * 14u);
    if (mark_dirty) {
        rsmp_ov_dirty = 0x0Fu;
    } else {
        memset(rsmp_dsp_cur, 0, sizeof(rsmp_dsp_cur));
        rsmp_ov_dirty = 0u;
    }
}

static void rsmp_flush_pad_params(uint32_t d)
{
    uint32_t dd = d & 3u;
    drum_pad_meta_t *meta = DRUM_PAD_META;
    uint32_t slot;
    const uint8_t *p;
    if (meta->sync_guard != 0u) return;
    rsmp_par_push_mask &= (uint8_t)~(1u << dd);
    slot = (uint32_t)stock_drum_get(7u * dd) & 63u;
    drum_pad_ensure_seeded(dd, slot);
    meta->cur_slot[dd] = (uint8_t)slot;
    meta->sync_guard = 1u;
    p = DRUM_PAD_PAR[dd][slot];
    if ((stock_drum_get(7u * dd + 2u) & 127u) != p[1])
        stock_param_set(0x10u, 7u * dd + 2u, p[1]);
    if ((stock_drum_get(7u * dd + 3u) & 127u) != p[2])
        stock_param_set(0x10u, 7u * dd + 3u, p[2]);
    if (drum_se_ui[dd][0] != p[5] || drum_se_ui[dd][1] != p[6]) {
        drum_se_ui[dd][0]  = p[5] & 127u;
        drum_se_ui[dd][1]  = p[6] & 127u;
        drum_se_raw[dd][0] = drum_se_to_q23(0u, drum_se_ui[dd][0]);
        drum_se_raw[dd][1] = drum_se_to_q23(1u, drum_se_ui[dd][1]);
        drum_se_set |= (uint8_t)(1u << dd);
        drum_se_dirty = 1u;
    }
    meta->sync_guard = 0u;
    telem_force = 1u;
}

static void rsmp_sync_drum_dsp(uint32_t d)
{
    uint32_t dd = d & 3u;
    uint32_t slot = (uint32_t)stock_drum_get(7u * dd) & 63u;
    uint32_t addr = 0u, len = 0u;
    (void)rsmp_ov_get(dd, slot, &addr, &len);
    if (addr == rsmp_dsp_cur[dd][0] && len == rsmp_dsp_cur[dd][1]) {
        rsmp_ov_dirty &= (uint8_t)~(1u << dd);
        return;
    }
#ifndef HOST_TEST
    if (RSMP_IN_BULK || *(volatile const uint8_t *)0x20046012u != 0u) {
        rsmp_ov_dirty |= (uint8_t)(1u << dd);
        return;
    }
#else
    if (RSMP_IN_BULK) {
        rsmp_ov_dirty |= (uint8_t)(1u << dd);
        return;
    }
#endif
    RSMP_ADDR_CACHE = 0xFFFFu;
    RSMP_DSP_WRITE_X(0u, (addr & 0xFFFFFFu) << 8, DRUM_OV_DSP_BASE + 2u * dd);
    RSMP_DSP_WRITE_X(0u, (len & 0xFFFFFFu) << 8, DRUM_OV_DSP_BASE + 2u * dd + 1u);
    rsmp_dsp_cur[dd][0] = addr;
    rsmp_dsp_cur[dd][1] = len;
    rsmp_ov_dirty &= (uint8_t)~(1u << dd);
}

static uint32_t rsmp_sd_worker_idle(void)
{
    if (rsmp_sd_busy) return 0u;
#ifndef HOST_TEST
    {
        void *worker = STORAGE_WORKER;
        const volatile uint8_t *w;
        if (!worker) return 0u;
        w = (const volatile uint8_t *)worker;
        if (w[0x10u] != w[0x11u]) return 0u;
    }
#endif
    return 1u;
}

static uint32_t rsmp_sd_poll_done(uint32_t *out_rc)
{
    if (!rsmp_sd_busy || !rsmp_sd_done) return 0u;
#ifndef HOST_TEST
    {
        void *worker = STORAGE_WORKER;
        const volatile uint8_t *w;
        if (!worker) return 0u;
        w = (const volatile uint8_t *)worker;
        if (w[0x10u] != w[0x11u]) return 0u;
    }
    __asm__ volatile("dmb" ::: "memory");
#endif
    *out_rc = rsmp_sd_rc;
    rsmp_sd_busy = 0u;
    rsmp_sd_done = 0u;
    rsmp_sd_op = 0u;
    return 1u;
}

static uint32_t rsmp_sd_post_async(uint32_t subcmd, uint32_t arg1, uint32_t arg2)
{
    if (!rsmp_sd_worker_idle()) return 0u;
    memset(rsmp_sd_req, 0, sizeof(rsmp_sd_req));
    rsmp_sd_req[0] = 0x57u;
    rsmp_sd_req[1] = subcmd;
    rsmp_sd_req[2] = arg1;
    rsmp_sd_req[3] = arg2;
    rsmp_sd_op = (uint8_t)subcmd;
    rsmp_sd_done = 0u;
    rsmp_sd_busy = 1u;
#ifndef HOST_TEST
    {
        void *worker = STORAGE_WORKER;
        if (!worker) { rsmp_sd_busy = 0u; rsmp_sd_op = 0u; return 0u; }
        (void)WORKER_POST_ASYNC(worker, rsmp_sd_req);
    }
#else
    (void)de_sd_storage_exec(&rsmp_sd_req[1]);
#endif
    return 1u;
}

static void de_rsmp_dsp_tick(void)
{
    uint8_t cmd = rsmp_dsp_cmd;
    if (cmd == RSMP_DSP_NONE) {
        if (rsmp_ov_dirty != 0u && !RSMP_IN_BULK) {
            uint32_t d;
            for (d = 0u; d < 4u; d++) {
                if (rsmp_ov_dirty & (1u << d))
                    rsmp_sync_drum_dsp(d);
            }
        }
        return;
    }

    if (cmd == RSMP_DSP_READ_BPM) {
        uint32_t p = RSMP_DSP_READ_X(0u, 0x0016u) >> 8;
        uint32_t bms = (p * 3u) >> 13;
        if (bms < 200u || bms > 1500u) bms = 500u;
        rsmp_beat_ms = (uint16_t)bms;
        RSMP_ADDR_CACHE = 0xFFFFu;
    } else if (cmd == RSMP_DSP_SCAN_SDRAM) {
        if (rsmp_sdram_base == 0u) {
            uint32_t s = (uint32_t)rsmp_scan_idx;
            uint32_t end_s = s + 16u;
            uint32_t max_end = (s == 0u) ? RSMP_SDRAM_FLOOR : rsmp_sdram_cursor;
            if (end_s > 64u) end_s = 64u;
            for (; s < end_s; s++) {
                uint32_t base = 0x1D8Du + (s << 2);
                uint32_t st = RSMP_DSP_READ_X(0u, base) >> 8;
                uint32_t ln = RSMP_DSP_READ_X(0u, base + 1u) >> 8;
                uint32_t end = st + ln + 0x200u;
                if (end > max_end && end < RSMP_SDRAM_LIMIT)
                    max_end = end;
            }
            rsmp_sdram_cursor = max_end;
            rsmp_scan_idx = (uint8_t)end_s;
            RSMP_ADDR_CACHE = 0xFFFFu;
            if (end_s < 64u) {
                return; /* Continue incremental scan next tick */
            }
            rsmp_sdram_base = (max_end + 0x1FFu) & ~0xFFu;
            if (rsmp_sdram_base < RSMP_SDRAM_FLOOR) rsmp_sdram_base = RSMP_SDRAM_FLOOR;
            rsmp_sdram_cursor = rsmp_sdram_base;
            rsmp_scan_idx = 0u;
        }
        if (rsmp_sdram_cursor + (48000u * 5u) + 0x200u >= RSMP_SDRAM_LIMIT)
            rsmp_sdram_cursor = rsmp_sdram_base;
        if (rsmp_sdram_cursor < RSMP_SDRAM_LIMIT - 0x200u) {
            uint32_t avail = (RSMP_SDRAM_LIMIT - 0x200u) - rsmp_sdram_cursor;
            rsmp_max_samples = (avail > RSMP_MAX_SAMPLES) ? RSMP_MAX_SAMPLES : avail;
        } else {
            rsmp_max_samples = 0u;
        }
        RSMP_ADDR_CACHE = 0xFFFFu;
    } else if (cmd == RSMP_DSP_UL_CHUNK) {
        /* 100% atomic per-sub-chunk Mode-0 Y-SDRAM write (<= 516 B / 256 samples):
         * Core 0 enters and leaves 16-bit bulk mode strictly inside this single tick. */
        uint32_t chunk_addr = rsmp_ul_dma_addr & ~0xFFu;
        uint32_t dlen = rsmp_ul_dma_bytes & ~1u;
        uint32_t doff = rsmp_ul_dma_off;
        if (dlen > 0u && dlen <= 516u && (doff + (dlen >> 1)) <= RSMP_RING_SAMPLES) {
#ifndef HOST_TEST
            uint8_t saved_ring = *((volatile const uint8_t *)0x20046011u);
#endif
            rsmp_bulk_active = 1u;
            RSMP_IN_BULK = 1u;
            (void)RSMP_DSP_READ_X(0u, 0x802Cu); /* set x:$11 bit 15 = 1 (Y-SDRAM space) */
            RSMP_DSP_BULK_ADDR(0u, (chunk_addr << 8) >> 16);
            RSMP_BULK_ENTER(0u);
            RSMP_DMA_WRITE(0u, &RSMP_RING[doff], dlen);
            RSMP_BULK_LEAVE(0u);
#ifndef HOST_TEST
            *((volatile uint8_t *)0x20046011u) = saved_ring;
#endif
            RSMP_ADDR_CACHE = 0xFFFFu;
            RSMP_IN_BULK = 0u;
            rsmp_bulk_active = 0u;
        }
    } else if (cmd == RSMP_DSP_UL_FINISH) {
        uint32_t d = (uint32_t)rsmp_target_drum & 3u;
        uint32_t slot = (uint32_t)rsmp_target_slot & 63u;
        uint32_t addr = rsmp_ul_sdram_addr & ~0xFFu;
        uint32_t nsamp = rsmp_ul_pos;
        uint32_t next_addr = addr + nsamp + 0x100u;
        if (rsmp_load_active != 0u) {
            uint8_t orig_par[4];
            uint32_t apply_neutral;
            if (drum_pad_is_mod(d, slot)) {
                orig_par[0] = DRUM_PAD_DEF[1];
                orig_par[1] = DRUM_PAD_DEF[2];
                orig_par[2] = DRUM_PAD_DEF[5];
                orig_par[3] = DRUM_PAD_DEF[6];
                apply_neutral = 0u;
            } else {
                const uint8_t *dp = DRUM_PAD_PAR[d][slot];
                orig_par[0] = dp[1] & 127u;
                orig_par[1] = dp[2] & 127u;
                orig_par[2] = dp[5] & 127u;
                orig_par[3] = dp[6] & 127u;
                apply_neutral = 1u;
            }
            if (!rsmp_ov_set(d, slot, addr, nsamp, orig_par, rsmp_active_sid, rsmp_active_norm_q4, apply_neutral)) {
                rsmp_ul_err = 1u;
            } else {
                uint32_t od;
                rsmp_sdram_cursor = (next_addr + 0x1FFu) & ~0xFFu;
                if (rsmp_sdram_cursor >= RSMP_SDRAM_LIMIT - 0x200u)
                    rsmp_sdram_cursor = RSMP_SDRAM_LIMIT - 0x200u;
                rsmp_sync_drum_dsp(d);
                for (od = 0u; od < 4u; od++) {
                    if (rsmp_ov_dirty & (1u << od))
                        rsmp_sync_drum_dsp(od);
                }
            }
        } else {
            rsmp_evict_overlapping(d, slot, addr, nsamp);
            if (!rsmp_ov_set(d, slot, addr, nsamp, rsmp_rec_orig_par, rsmp_active_sid, rsmp_active_norm_q4, 1u)) {
                rsmp_ul_err = 1u;
            } else {
                uint32_t od;
                rsmp_proj_upsert(d, slot, rsmp_active_sid, rsmp_active_norm_q4);
                rsmp_sdram_cursor = (next_addr + 0x1FFu) & ~0xFFu;
                if (rsmp_sdram_cursor >= RSMP_SDRAM_LIMIT - 0x200u)
                    rsmp_sdram_cursor = rsmp_sdram_base;
                rsmp_sync_drum_dsp(d);
                for (od = 0u; od < 4u; od++) {
                    if (rsmp_ov_dirty & (1u << od))
                        rsmp_sync_drum_dsp(od);
                }
            }
        }
        RSMP_ADDR_CACHE = 0xFFFFu;
    }

    if (rsmp_dsp_next_cmd != RSMP_DSP_NONE) {
        rsmp_dsp_cmd = rsmp_dsp_next_cmd;
        rsmp_dsp_next_cmd = RSMP_DSP_NONE;
    } else {
        rsmp_dsp_cmd = RSMP_DSP_NONE;
    }
}

static void rsmp_set_flash(uint8_t kind, uint8_t pad, uint32_t ms)
{
    rsmp_flash_kind = kind;
    rsmp_flash_pad = pad;
    rsmp_flash_end_ms = RSMP_HAL_TICK + ms;
}

static void rsmp_sd_pump(void)
{
    uint32_t now = RSMP_HAL_TICK;
    rsmp_tap_t *tap = RSMP_TAP;
    uint32_t rc = 0u;

    if (rsmp_need_close) {
        if (rsmp_sd_busy && rsmp_sd_op == 15u) {
            if (rsmp_sd_poll_done(&rc)) rsmp_need_close = 0u;
        } else if (rsmp_sd_busy) {
            (void)rsmp_sd_poll_done(&rc);
        } else if (rsmp_sd_worker_idle()) {
            (void)rsmp_sd_post_async(15u, 0u, 0u);
        }
    }

    if (rsmp_state == RSMP_RECORDING) {
        if (rsmp_rec_sub == RSMP_REC_NEED_OPEN) {
            if (rsmp_stop_req) {
                rsmp_rec_sub = RSMP_REC_IDLE;
                rsmp_state = RSMP_IDLE;
            } else if (!rsmp_need_close &&
                       rsmp_sd_post_async(10u, (((uint32_t)rsmp_target_drum & 3u) << 6) | ((uint32_t)rsmp_target_slot & 63u), 0u)) {
                rsmp_rec_sub = RSMP_REC_OPENING;
            }
        } else if (rsmp_rec_sub == RSMP_REC_OPENING) {
            if (rsmp_sd_poll_done(&rc)) {
                if (rc != 0u) {
                    rsmp_rec_sub = RSMP_REC_IDLE;
                    rsmp_state = RSMP_IDLE;
                    rsmp_set_flash(2u, 0xFFu, 600u);
                } else if (rsmp_stop_req) {
                    rsmp_need_close = 1u;
                    rsmp_rec_sub = RSMP_REC_IDLE;
                    rsmp_state = RSMP_IDLE;
                } else {
                    tap->wr_idx = 0u;
                    tap->rd_idx = 0u;
                    tap->overruns = 0u;
                    tap->req = 1u;
                    rsmp_rec_samples = 0u;
                    rsmp_sd_pending_take = 0u;
                    rsmp_rec_sub = RSMP_REC_ACTIVE;
                }
            }
        } else if (rsmp_rec_sub == RSMP_REC_ACTIVE) {
            if (rsmp_sd_busy && rsmp_sd_poll_done(&rc)) {
                if (rc != 0u) {
                    tap->req = 0u;
                    rsmp_sd_pending_take = 0u;
                    rsmp_need_close = 1u;
                    rsmp_rec_sub = RSMP_REC_IDLE;
                    rsmp_state = RSMP_IDLE;
                    rsmp_set_flash(2u, 0xFFu, 600u);
                } else {
                    tap->rd_idx += rsmp_sd_pending_take;
                    rsmp_rec_samples += rsmp_sd_pending_take;
                    rsmp_sd_pending_take = 0u;
                }
            }
            if (rsmp_state == RSMP_RECORDING) {
                if (rsmp_stop_req || rsmp_rec_samples >= rsmp_max_samples) {
                    tap->req = 0u;
                    rsmp_stop_ms = now;
                    rsmp_rec_sub = RSMP_REC_WAITCAP;
                } else if (!rsmp_sd_busy) {
                    uint32_t rd = tap->rd_idx;
                    uint32_t wr = tap->wr_idx;
                    uint32_t avail = wr - rd;
                    if (avail >= RSMP_REC_CHUNK_SAMPLES) {
                        uint32_t ofs = rd & (RSMP_RING_SAMPLES - 1u);
                        uint32_t room = RSMP_RING_SAMPLES - ofs;
                        uint32_t take = (avail > RSMP_REC_CHUNK_SAMPLES) ? RSMP_REC_CHUNK_SAMPLES : avail;
                        if (take > room) take = room;
                        if (rsmp_rec_samples + take > rsmp_max_samples)
                            take = rsmp_max_samples - rsmp_rec_samples;
                        if (take > 0u) {
                            rsmp_sd_pending_take = take;
                            if (!rsmp_sd_post_async(11u, ofs, take << 1))
                                rsmp_sd_pending_take = 0u;
                        }
                    }
                }
            }
        } else if (rsmp_rec_sub == RSMP_REC_WAITCAP) {
            if (rsmp_sd_busy && rsmp_sd_poll_done(&rc)) {
                if (rc != 0u) {
                    rsmp_sd_pending_take = 0u;
                    rsmp_need_close = 1u;
                    rsmp_rec_sub = RSMP_REC_IDLE;
                    rsmp_state = RSMP_IDLE;
                    rsmp_set_flash(2u, 0xFFu, 600u);
                } else {
                    tap->rd_idx += rsmp_sd_pending_take;
                    rsmp_rec_samples += rsmp_sd_pending_take;
                    rsmp_sd_pending_take = 0u;
                }
            }
            if (rsmp_state == RSMP_RECORDING && !rsmp_sd_busy &&
                ((tap->active == 0u && tap->cap_armed == 0u) || (uint32_t)(now - rsmp_stop_ms) >= 200u)) {
                rsmp_rec_sub = RSMP_REC_DRAIN;
            }
        } else if (rsmp_rec_sub == RSMP_REC_DRAIN) {
            if (rsmp_sd_busy && rsmp_sd_poll_done(&rc)) {
                if (rc != 0u) {
                    rsmp_sd_pending_take = 0u;
                    rsmp_need_close = 1u;
                    rsmp_rec_sub = RSMP_REC_IDLE;
                    rsmp_state = RSMP_IDLE;
                    rsmp_set_flash(2u, 0xFFu, 600u);
                } else {
                    tap->rd_idx += rsmp_sd_pending_take;
                    rsmp_rec_samples += rsmp_sd_pending_take;
                    rsmp_sd_pending_take = 0u;
                }
            }
            if (rsmp_state == RSMP_RECORDING && !rsmp_sd_busy) {
                uint32_t rd = tap->rd_idx;
                uint32_t wr = tap->wr_idx;
                uint32_t avail = wr - rd;
                uint32_t rem_cap = (rsmp_max_samples > rsmp_rec_samples) ? (rsmp_max_samples - rsmp_rec_samples) : 0u;
                if (avail > 0u && rem_cap > 0u) {
                    uint32_t ofs = rd & (RSMP_RING_SAMPLES - 1u);
                    uint32_t room = RSMP_RING_SAMPLES - ofs;
                    uint32_t take = (avail > RSMP_REC_CHUNK_SAMPLES) ? RSMP_REC_CHUNK_SAMPLES : avail;
                    if (take > room) take = room;
                    if (take > rem_cap) take = rem_cap;
                    if (take > 0u) {
                        rsmp_sd_pending_take = take;
                        if (!rsmp_sd_post_async(11u, ofs, take << 1))
                            rsmp_sd_pending_take = 0u;
                    }
                } else if (rsmp_sd_post_async(12u, rsmp_rec_samples, 0u)) {
                    rsmp_rec_sub = RSMP_REC_FIN;
                }
            }
        } else if (rsmp_rec_sub == RSMP_REC_FIN) {
            if (rsmp_sd_poll_done(&rc)) {
                if (rc == 0u && rsmp_rec_samples >= RSMP_MIN_SAMPLES) {
                    if (rsmp_sd_post_async(13u, (uint32_t)rsmp_active_sid, 0u)) {
                        rsmp_rec_sub = RSMP_REC_OPENRD;
                    } else {
                        rsmp_rec_sub = RSMP_REC_IDLE;
                        rsmp_state = RSMP_IDLE;
                        rsmp_set_flash(2u, 0xFFu, 600u);
                    }
                } else {
                    rsmp_rec_sub = RSMP_REC_IDLE;
                    rsmp_state = RSMP_IDLE;
                    rsmp_set_flash(2u, 0xFFu, 600u);
                }
            }
        } else if (rsmp_rec_sub == RSMP_REC_OPENRD) {
            if (rsmp_sd_poll_done(&rc)) {
                if (rc == 0u) {
                    uint32_t g = 256u;
                    rsmp_ul_sdram_addr = rsmp_sdram_cursor & ~0xFFu;
                    rsmp_ul_pos = 0u;
                    rsmp_ul_bytes_rem = rsmp_rec_samples << 1;
                    rsmp_ul_dma_bytes = 0u;
                    rsmp_ul_chunk_bytes = 0u;
                    rsmp_ul_prev[0] = 0;
                    rsmp_ul_prev[1] = 0;
                    rsmp_ul_sub_off = 0u;
                    rsmp_ul_chunk_samples = 0u;
                    rsmp_ul_dma_addr = 0u;
                    rsmp_ul_dma_off = 0u;
                    rsmp_ul_sub_take = 0u;
                    rsmp_ul_guard_prev[0] = 0;
                    rsmp_ul_guard_prev[1] = 0;
                    rsmp_ul_guard_pending = 0u;
                    rsmp_ul_err = 0u;
                    if (rsmp_rec_peak >= 64u) {
                        g = (29000u << 8) / rsmp_rec_peak;
                        if (g < 256u) g = 256u;
                        else if (g > 2048u) g = 2048u;
                    }
                    rsmp_active_norm_q4 = (uint8_t)(g >> 4);
                    rsmp_norm_q8 = (uint32_t)rsmp_active_norm_q4 << 4;
                    rsmp_dc_x = 0;
                    rsmp_dc_y = 0;
                    rsmp_ul_read_pos = 0u;
                    rsmp_load_active = 0u;
                    rsmp_rec_sub = RSMP_REC_IDLE;
                    rsmp_ul_sub = RSMP_UL_READ;
                    rsmp_state = RSMP_UPLOADING;
                } else {
                    rsmp_rec_sub = RSMP_REC_IDLE;
                    rsmp_state = RSMP_IDLE;
                    rsmp_set_flash(2u, 0xFFu, 600u);
                }
            }
        }
    } else if (rsmp_state == RSMP_IDLE && rsmp_load_pending &&
               !rsmp_need_close && !rsmp_sd_busy && rsmp_dsp_cmd == RSMP_DSP_NONE && !rsmp_hold_active) {
        uint32_t core0_ready = 1u;
#ifndef HOST_TEST
        core0_ready = (*((volatile const uint8_t *)0x20046011u) != 0u &&
                       *((volatile const uint8_t *)0x20046012u) == 0u) ? 1u : 0u;
#endif
        if (core0_ready) {
            if (rsmp_load_idx >= rsmp_proj_cnt) {
                rsmp_load_pending = 0u;
            } else if (rsmp_sdram_base == 0u) {
                rsmp_scan_idx = 0u;
                rsmp_dsp_cmd = RSMP_DSP_SCAN_SDRAM;
            } else {
                uint32_t avail = (rsmp_sdram_cursor < RSMP_SDRAM_LIMIT - 0x200u)
                               ? ((RSMP_SDRAM_LIMIT - 0x200u) - rsmp_sdram_cursor) : 0u;
                rsmp_max_samples = (avail > RSMP_MAX_SAMPLES) ? RSMP_MAX_SAMPLES : avail;
                if (rsmp_max_samples < RSMP_MIN_SAMPLES) {
                    rsmp_load_pending = 0u;
                } else {
                    const uint8_t *ent = rsmp_proj_list[rsmp_load_idx];
                    uint8_t tag = ent[0];
                    uint16_t sid = (uint16_t)ent[1] | ((uint16_t)ent[2] << 8);
                    if (sid == 0u) {
                        rsmp_load_idx++;
                        if (rsmp_load_idx >= rsmp_proj_cnt) rsmp_load_pending = 0u;
                    } else {
                        rsmp_target_drum = (uint8_t)((tag >> 6) & 3u);
                        rsmp_target_slot = (uint8_t)(tag & 63u);
                        rsmp_active_sid = sid;
                        rsmp_active_norm_q4 = ent[3];
                        if (rsmp_sd_post_async(13u, (uint32_t)sid, 0u)) {
                            rsmp_load_active = 1u;
                            rsmp_ul_sub = RSMP_UL_OPENRD_W;
                            rsmp_state = RSMP_UPLOADING;
                        }
                    }
                }
            }
        }
    } else if (rsmp_state == RSMP_UPLOADING) {
        if (rsmp_ul_sub == RSMP_UL_OPENRD_W) {
            if (rsmp_sd_poll_done(&rc)) {
                if (rc == 0u) {
                    uint8_t nq4 = rsmp_active_norm_q4;
                    rsmp_ul_sdram_addr = rsmp_sdram_cursor & ~0xFFu;
                    rsmp_ul_pos = 0u;
                    rsmp_ul_bytes_rem = rsmp_rec_samples << 1;
                    rsmp_ul_dma_bytes = 0u;
                    rsmp_ul_chunk_bytes = 0u;
                    rsmp_ul_prev[0] = 0;
                    rsmp_ul_prev[1] = 0;
                    rsmp_ul_sub_off = 0u;
                    rsmp_ul_chunk_samples = 0u;
                    rsmp_ul_dma_addr = 0u;
                    rsmp_ul_dma_off = 0u;
                    rsmp_ul_sub_take = 0u;
                    rsmp_ul_guard_prev[0] = 0;
                    rsmp_ul_guard_prev[1] = 0;
                    rsmp_ul_guard_pending = 0u;
                    rsmp_ul_err = 0u;
                    rsmp_norm_q8 = (nq4 >= 16u && nq4 <= 128u) ? ((uint32_t)nq4 << 4) : 256u;
                    rsmp_dc_x = 0;
                    rsmp_dc_y = 0;
                    rsmp_ul_read_pos = 0u;
                    rsmp_ul_sub = RSMP_UL_READ;
                } else {
                    rsmp_load_idx++;
                    rsmp_load_active = 0u;
                    rsmp_ul_sub = RSMP_UL_IDLE;
                    rsmp_state = RSMP_IDLE;
                    if (rsmp_load_idx >= rsmp_proj_cnt) rsmp_load_pending = 0u;
                }
            }
        } else if (rsmp_ul_sub == RSMP_UL_READ) {
            if (rsmp_dsp_cmd == RSMP_DSP_NONE && !rsmp_sd_busy) {
                if (rsmp_ul_bytes_rem > 0u) {
                    uint32_t want = (rsmp_ul_bytes_rem > RSMP_CHUNK_BYTES) ? RSMP_CHUNK_BYTES : rsmp_ul_bytes_rem;
                    if (rsmp_sd_post_async(14u, 0u, want))
                        rsmp_ul_sub = RSMP_UL_READ_W;
                } else if (rsmp_sd_post_async(15u, 0u, 0u)) {
                    rsmp_ul_sub = RSMP_UL_CLOSE_W;
                }
            }
        } else if (rsmp_ul_sub == RSMP_UL_READ_W) {
            if (rsmp_sd_poll_done(&rc)) {
                if (rc != 0u || rsmp_ul_chunk_bytes == 0u) {
                    rsmp_ul_pos = 0u;
                    rsmp_ul_err = 1u;
                    if (rsmp_sd_post_async(15u, 0u, 0u)) {
                        rsmp_ul_sub = RSMP_UL_CLOSE_W;
                    } else {
                        rsmp_need_close = 1u;
                        rsmp_ul_sub = RSMP_UL_IDLE;
                        rsmp_state = RSMP_IDLE;
                        if (rsmp_load_active) {
                            rsmp_load_idx++;
                            rsmp_load_active = 0u;
                            if (rsmp_load_idx >= rsmp_proj_cnt) rsmp_load_pending = 0u;
                        } else {
                            rsmp_set_flash(2u, 0xFFu, 600u);
                        }
                    }
                } else {
                    uint32_t nw = rsmp_ul_chunk_bytes >> 1;
                    RSMP_RING[0] = rsmp_ul_prev[0];
                    RSMP_RING[1] = rsmp_ul_prev[1];
                    rsmp_ul_bytes_rem = (rsmp_ul_chunk_bytes <= rsmp_ul_bytes_rem)
                                      ? (rsmp_ul_bytes_rem - rsmp_ul_chunk_bytes) : 0u;
                    rsmp_ul_chunk_samples = nw;
                    rsmp_ul_sub_off = 0u;
                    if (rsmp_ul_bytes_rem > 0u && nw >= 2u) {
                        rsmp_ul_prev[0] = RSMP_RING[2u + nw - 2u];
                        rsmp_ul_prev[1] = RSMP_RING[2u + nw - 1u];
                    }
                    rsmp_ul_sub = RSMP_UL_DMA_NEXT;
                }
            }
        } else if (rsmp_ul_sub == RSMP_UL_DMA_NEXT) {
            if (rsmp_dsp_cmd == RSMP_DSP_NONE) {
                if (rsmp_ul_sub_off < rsmp_ul_chunk_samples) {
                    uint32_t rem_s = rsmp_ul_chunk_samples - rsmp_ul_sub_off;
                    uint32_t take = (rem_s > RSMP_DMA_SUB_SAMPLES) ? RSMP_DMA_SUB_SAMPLES : rem_s;
                    uint32_t send_s = take;
                    if (rsmp_ul_bytes_rem == 0u && take == rem_s) {
                        if (take < RSMP_DMA_SUB_SAMPLES) {
                            memset(&RSMP_RING[2u + rsmp_ul_sub_off + take], 0,
                                   (RSMP_DMA_SUB_SAMPLES - take) << 1);
                            send_s = RSMP_DMA_SUB_SAMPLES;
                        }
                        /* Preserve last 2 sent words for P:$0173's -2 word prefix on the guard chunk. */
                        rsmp_ul_guard_prev[0] = RSMP_RING[2u + rsmp_ul_sub_off + send_s - 2u];
                        rsmp_ul_guard_prev[1] = RSMP_RING[2u + rsmp_ul_sub_off + send_s - 1u];
                        rsmp_ul_guard_pending = 1u;
                    }
                    rsmp_ul_dma_addr = (rsmp_ul_sdram_addr + rsmp_ul_pos) & ~0xFFu;
                    rsmp_ul_dma_off = rsmp_ul_sub_off;
                    rsmp_ul_dma_bytes = (2u + send_s) << 1;
                    rsmp_ul_sub_take = take;
                    rsmp_dsp_cmd = RSMP_DSP_UL_CHUNK;
                    rsmp_ul_sub = RSMP_UL_DMA_W;
                } else if (rsmp_ul_guard_pending) {
                    RSMP_RING[0] = rsmp_ul_guard_prev[0];
                    RSMP_RING[1] = rsmp_ul_guard_prev[1];
                    memset(&RSMP_RING[2], 0, 512u);
                    rsmp_ul_dma_addr = (rsmp_ul_sdram_addr + rsmp_ul_pos + 255u) & ~0xFFu;
                    rsmp_ul_dma_off = 0u;
                    rsmp_ul_dma_bytes = 516u;
                    rsmp_ul_sub_take = 0u;
                    rsmp_ul_guard_pending = 0u;
                    rsmp_dsp_cmd = RSMP_DSP_UL_CHUNK;
                    rsmp_ul_sub = RSMP_UL_DMA_W;
                } else {
                    rsmp_ul_sub = RSMP_UL_READ;
                }
            }
        } else if (rsmp_ul_sub == RSMP_UL_DMA_W) {
            if (rsmp_dsp_cmd == RSMP_DSP_NONE) {
                rsmp_ul_pos += rsmp_ul_sub_take;
                rsmp_ul_sub_off += rsmp_ul_sub_take;
                rsmp_ul_sub = RSMP_UL_DMA_NEXT;
            }
        } else if (rsmp_ul_sub == RSMP_UL_CLOSE_W) {
            if (rsmp_sd_poll_done(&rc)) {
                if (rsmp_ul_pos >= RSMP_MIN_SAMPLES) {
                    rsmp_dsp_cmd = RSMP_DSP_UL_FINISH;
                    rsmp_ul_sub = RSMP_UL_FINISH;
                } else {
                    rsmp_ul_sub = RSMP_UL_IDLE;
                    rsmp_state = RSMP_IDLE;
                    if (rsmp_load_active) {
                        rsmp_load_idx++;
                        rsmp_load_active = 0u;
                        if (rsmp_load_idx >= rsmp_proj_cnt) rsmp_load_pending = 0u;
                    } else {
                        rsmp_set_flash(2u, 0xFFu, 600u);
                    }
                }
            }
        } else if (rsmp_ul_sub == RSMP_UL_FINISH) {
            if (rsmp_dsp_cmd == RSMP_DSP_NONE) {
                rsmp_ul_sub = RSMP_UL_IDLE;
                rsmp_state = RSMP_IDLE;
                if (rsmp_load_active) {
                    rsmp_load_idx++;
                    rsmp_load_active = 0u;
                    if (rsmp_load_idx >= rsmp_proj_cnt) rsmp_load_pending = 0u;
                } else {
                    rsmp_set_flash(rsmp_ul_err ? 2u : 1u, 0xFFu, rsmp_ul_err ? 600u : 350u);
                }
            }
        }
    }
}

static void rsmp_ui_tick(uint16_t *out_buf, uint32_t in_drum_normal, uint32_t cur_drum)
{
    uint32_t now = RSMP_HAL_TICK;
    uint8_t pid = pack_current_id();

    if (rsmp_pack_seen == 0u) {
        rsmp_pack_seen = pid;
    } else if (pid != rsmp_pack_seen && rsmp_state == RSMP_IDLE) {
        rsmp_pack_seen = pid;
        rsmp_proj_cnt = 0u;
        rsmp_load_idx = 0u;
        rsmp_load_pending = 0u;
        rsmp_ov_clear_all(1u, 1u);
        rsmp_sdram_base = 0u;
        rsmp_sdram_cursor = 0u;
    }

    if (rsmp_par_push_mask != 0u) {
        uint32_t d;
        for (d = 0u; d < 4u; d++) {
            if (rsmp_par_push_mask & (1u << d))
                rsmp_flush_pad_params(d);
        }
    }

    if (rsmp_hold_active) {
        if (!in_drum_normal || (cur_drum & 3u) != rsmp_hold_drum) {
            rsmp_hold_active = 0u;
            rsmp_hold_swallow_rel = 1u;
        } else if ((uint32_t)(now - rsmp_hold_start_ms) >= RSMP_HOLD_MS) {
            uint32_t slot = (uint32_t)stock_drum_get(7u * (uint32_t)rsmp_hold_drum) & 63u;
            drum_pad_ensure_seeded(rsmp_hold_drum, slot);
            {
                const uint8_t *dp = DRUM_PAD_PAR[rsmp_hold_drum & 3u][slot];
                rsmp_rec_orig_par[0] = dp[1] & 127u; /* pitch */
                rsmp_rec_orig_par[1] = dp[2] & 127u; /* decay */
                rsmp_rec_orig_par[2] = dp[5] & 127u; /* start */
                rsmp_rec_orig_par[3] = dp[6] & 127u; /* end */
            }
            rsmp_hold_active = 0u;
            rsmp_hold_swallow_rel = 1u;
            rsmp_target_drum = rsmp_hold_drum;
            rsmp_target_slot = (uint8_t)slot;
            rsmp_stop_req = 0u;
            rsmp_scan_idx = 0u;
            rsmp_dsp_next_cmd = RSMP_DSP_SCAN_SDRAM;
            rsmp_dsp_cmd = RSMP_DSP_READ_BPM;
            rsmp_ci_start_ms = now;
            rsmp_state = RSMP_COUNTIN;
        }
    }

    if (rsmp_state == RSMP_COUNTIN) {
        if (rsmp_dsp_cmd == RSMP_DSP_NONE) {
            uint32_t bms = rsmp_beat_ms ? (uint32_t)rsmp_beat_ms : 500u;
            uint32_t elapsed = (uint32_t)(now - rsmp_ci_start_ms);
            uint32_t beat = 0u;
            uint32_t rem = elapsed;
            while (rem >= bms && beat < 8u) { rem -= bms; beat++; }
            if (beat >= 4u) {
                if (rsmp_max_samples < RSMP_MIN_SAMPLES) {
                    rsmp_state = RSMP_IDLE;
                    rsmp_set_flash(2u, 0xFFu, 600u);
                } else {
                    rsmp_stop_req = 0u;
                    rsmp_sd_pending_take = 0u;
                    rsmp_rec_samples = 0u;
                    rsmp_rec_sub = RSMP_REC_NEED_OPEN;
                    rsmp_state = RSMP_RECORDING;
                    if (out_buf) out_buf[RSMP_LED_REC_IDX] = RSMP_COL_RED;
                }
            } else if (out_buf) {
                out_buf[RSMP_LED_REC_IDX] = (rem < (bms >> 1)) ? RSMP_COL_RED : RSMP_COL_OFF;
            }
        } else {
            rsmp_ci_start_ms = now;
            if (out_buf) out_buf[RSMP_LED_REC_IDX] = RSMP_COL_RED;
        }
    }

    if (out_buf) {
        if (rsmp_state == RSMP_RECORDING)
            out_buf[RSMP_LED_REC_IDX] = RSMP_COL_RED;
        else if (rsmp_state == RSMP_UPLOADING && !rsmp_load_active)
            out_buf[RSMP_LED_REC_IDX] = ((now >> 6) & 1u) ? RSMP_COL_ORANGE : RSMP_COL_WHITE;
    }

    if (rsmp_flash_kind != 0u) {
        int32_t rem_ms = (int32_t)(rsmp_flash_end_ms - now);
        if (rem_ms <= 0) {
            rsmp_flash_kind = 0u;
        } else if (out_buf) {
            if (rsmp_flash_kind == 1u) {
                out_buf[RSMP_LED_REC_IDX] = RSMP_COL_GREEN;
            } else if (rsmp_flash_kind == 2u) {
                out_buf[RSMP_LED_REC_IDX] = ((now >> 6) & 1u) ? RSMP_COL_RED : RSMP_COL_OFF;
            } else if (rsmp_flash_kind == 3u && in_drum_normal && rsmp_flash_pad < 32u) {
                out_buf[rsmp_flash_pad] = RSMP_COL_WHITE;
            }
        }
    }
}

__attribute__((used))
uint32_t de_rsmp_event(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3)
{
    ensure_bss_init();
    if (op == 0u) {
        /* BTN_PRESS btn 0x10 (Record): a1=mgr, a2=shift, a3=drum_view_info (bit 7=valid, bits 0..1=drum) */
        if (rsmp_passthrough) {
            rsmp_passthrough = 0u;
            return 0u;
        }
        if (rsmp_state == RSMP_COUNTIN) {
            rsmp_dsp_cmd = RSMP_DSP_NONE;
            rsmp_dsp_next_cmd = RSMP_DSP_NONE;
            rsmp_scan_idx = 0u;
            rsmp_rec_sub = RSMP_REC_IDLE;
            rsmp_state = RSMP_IDLE;
            rsmp_hold_swallow_rel = 1u;
            return 1u;
        }
        if (rsmp_state == RSMP_RECORDING) {
            rsmp_stop_req = 1u;
            rsmp_hold_swallow_rel = 1u;
            return 1u;
        }
        if (rsmp_state == RSMP_UPLOADING) {
            if (rsmp_load_active) return 0u;
            rsmp_hold_swallow_rel = 1u;
            return 1u;
        }
        if (rsmp_state == RSMP_IDLE && !rsmp_load_pending && !rsmp_need_close && a2 == 0u && (a3 & 0x80u) != 0u) {
            rsmp_hold_swallow_rel = 0u;
            rsmp_hold_active = 1u;
            rsmp_hold_start_ms = RSMP_HAL_TICK;
            rsmp_hold_drum = (uint8_t)(a3 & 3u);
            return 1u;
        }
        return 0u;
    }
    if (op == 1u) {
        /* BTN_RELEASE btn 0x10 (Record): 1=swallow release, 2=short-tap replay press+release, 0=stock */
        if (rsmp_hold_swallow_rel) {
            rsmp_hold_swallow_rel = 0u;
            return 1u;
        }
        if (rsmp_hold_active) {
            rsmp_hold_active = 0u;
            rsmp_passthrough = 1u;
            return 2u;
        }
        return 0u;
    }
    if (op == 2u) {
        /* PAD_ENTRY Clear+Pad revert: a1=pad(0..31), a2=clear_held, a3=(drum<<6)|slot */
        uint32_t d = (a3 >> 6) & 3u;
        uint32_t slot = a3 & 63u;
        uint32_t oa = 0u, ol = 0u;
        if (a2 != 0u && a1 < 32u && rsmp_state == RSMP_IDLE &&
            rsmp_dsp_cmd == RSMP_DSP_NONE && rsmp_ov_get(d, slot, &oa, &ol)) {
            rsmp_ov_clear(d, slot, 1u);
            rsmp_proj_remove(d, slot);
            rsmp_flush_pad_params(d);
            rsmp_clr_swal |= (1u << a1);
            rsmp_set_flash(3u, (uint8_t)a1, 250u);
            return 1u;
        }
        return 0u;
    }
    if (op == 3u) {
        /* UI/LED tick: a1=out_buf, a2=in_drum_normal, a3=cur_drum */
        rsmp_ui_tick((uint16_t *)(uintptr_t)a1, a2, a3);
        return 0u;
    }
    if (op == 4u) {
        /* DSP service tick (~1-2 kHz) under DSP semaphore: pump async SD state machine
         * before AND after DSP tick so SD writes and DMA chunks advance with < 1 ms latency. */
        rsmp_sd_pump();
        de_rsmp_dsp_tick();
        rsmp_sd_pump();
        return (uint32_t)rsmp_bulk_active;
    }
    if (op == 5u) {
        /* Core 0 Mode-0 reboot abort (non-blocking: defer close to rsmp_ui_tick) */
        uint8_t was_open = rsmp_fil_open;
        rsmp_reset_all();
        rsmp_ov_clear_all(0u, (rsmp_proj_cnt == 0u) ? 1u : 0u);
        rsmp_sdram_base = 0u;
        rsmp_sdram_cursor = 0u;
        rsmp_need_close = was_open;
        if (rsmp_proj_cnt > 0u) {
            rsmp_load_idx = 0u;
            rsmp_load_pending = 1u;
        }
#ifndef HOST_TEST
        RSMP_IN_BULK = 0u;
#endif
        return 0u;
    }
    if (op == 6u) {
        /* PADUP_ENTRY Clear+Pad swallow check: a1=pad(0..31) */
        if (a1 < 32u && (rsmp_clr_swal & (1u << a1)) != 0u) {
            rsmp_clr_swal &= ~(1u << a1);
            return 1u;
        }
        return 0u;
    }
    return 0u;
}
