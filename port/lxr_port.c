/* SPDX-License-Identifier: GPL-3.0-only
 * Erica Synths LXR-02 / dmajka/elixir 16-pad drum synth controller dynamically pooled onto 6 universal DSP56300 slots.
 * 48 kHz sample rate, 32-sample block, 85 Erica Synths factory kits + Kit A/B morph, zero ARM software audio buffers.
 */
#include <stddef.h>
#include <stdint.h>

extern void *memset(void *, int, size_t);
extern void *memcpy(void *, const void *, size_t);

#include "elixir_tables.h"
#include "lxr_tables_compact.h"
#include "lxr_params.h"
#include "factory_kits.h"

#define NVOICE 6u
#define NPAD   16u
#define NBANK  3u
#define SEQ_DEFAULT_NOTE 60

enum { V_DRUM1, V_DRUM2, V_DRUM3, V_SNARE, V_CYM, V_HAT };
enum { TOPO_DRUM = 0, TOPO_SNARE = 1, TOPO_CYM = 2, TOPO_HAT = 3 };
enum { W_SINE, W_TRI, W_SAW, W_REC, W_NOISE, W_PWM, NWAVE };
enum { TR_SNAP, TR_OFFSET };
enum { EG_STOPPED, EG_A, EG_D, EG_REPEAT, EG_H };
enum { F_LP = 1, F_HP, F_BP, F_UBP, F_NOTCH, F_PEAK, F_LP2, F_OFF,
       F_LP4, F_COMBP, F_COMBN, F_APF, F_VOWEL, F_DUB, F_RESO, F_LAST = F_RESO };
enum { SH_LXR, SH_FOLD, SH_CLIP, SH_ASYM, SH_RECT, SH_FUZZ, SH_TAPE, SH_SFOLD, SH_BITE, NSHAPE };
enum { XM_DUCK, XM_FILTER, XM_RING, NXMODE };
enum { LFO_SINE, LFO_TRI, LFO_SAW_UP, LFO_SAW_DOWN, LFO_REC, LFO_NOISE, LFO_EXP_UP, LFO_EXP_DOWN, NLFO };
enum { LM_TRIG, LM_HOLD, LM_ONE, LM_HALF, NLFOMODE };
enum { R_ST1, R_ST2, R_L1, R_R1, R_L2, R_R2, R_FX };

/* Extended Elixir per-voice sound parameters */
enum {
    PAR_FX_SEND1 = NUM_PARAMS,
    PAR_REV_SEND1 = PAR_FX_SEND1 + 6,
    PAR_REV_SIZE = PAR_REV_SEND1 + 6,
    PAR_REV_DAMP,
    PAR_REV_LEVEL,
    PAR_REV_TYPE,
    PAR_BITS1,
    PAR_SHAPE1 = PAR_BITS1 + 6,
    PAR_TILT1 = PAR_SHAPE1 + 6,
    PAR_CHOKE1 = PAR_TILT1 + 6,
    PAR_RND_PITCH1 = PAR_CHOKE1 + 6,
    PAR_RND_DECAY1 = PAR_RND_PITCH1 + 6,
    PAR_RND_FILTER1 = PAR_RND_DECAY1 + 6,
    PAR_RND_PAN1 = PAR_RND_FILTER1 + 6,
    PAR_XSRC1 = PAR_RND_PAN1 + 6,
    PAR_XMODE1 = PAR_XSRC1 + 6,
    PAR_XAMT1 = PAR_XMODE1 + 6,
    PAR_LFOMODE1 = PAR_XAMT1 + 6,
    PAR_GATE1 = PAR_LFOMODE1 + 6,
    NPAR = PAR_GATE1 + 6
};

#define KIT_LEN (END_OF_SOUND_PARAMETERS + NPAR - NUM_PARAMS)
#define KIT_GAP (NUM_PARAMS - END_OF_SOUND_PARAMETERS)
#define EG_ONE  (1 << 24)
#define PAR_WORDS ((NPAR + 31u) / 32u)

static inline int32_t clamp32(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }
static inline int32_t iabs(int32_t v) { return v < 0 ? -v : v; }

static inline uint32_t u24_le(const uint8_t *p, uint32_t i)
{
    p += i * 3u;
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
}

static inline uint32_t exp2_tbl(uint32_t i)
{
    return i >= 256u ? 131072u : (65536u + (uint32_t)EXP2_OFF[i]);
}

static inline uint32_t decim_tbl(uint32_t i)
{
    return i >= 1024u ? 65536u : (uint32_t)DECIM_16[i];
}

static inline int32_t filt_g_tbl(uint32_t i)
{
    if (i > 1024u) i = 1024u;
    return i < FILT_G_LO_LEN ? (int32_t)FILT_G_LO[i] : (int32_t)FILT_G_HI[i - FILT_G_LO_LEN];
}

static int32_t exp2_q16(int32_t y)
{
    int32_t e = y >> 16;
    uint32_t f = (uint32_t)y & 0xFFFFu;
    uint32_t i = f >> 8, r = f & 0xFFu;
    uint32_t t0 = exp2_tbl(i), t1 = exp2_tbl(i + 1u);
    uint32_t m = t0 + (((t1 - t0) * r) >> 8);
    if (e >= 14) return 0x7FFFFFFF;
    if (e <= -16) return 0;
    return e >= 0 ? (int32_t)(m << e) : (int32_t)(m >> -e);
}

static inline int32_t lut1024_fg(uint32_t q16)
{
    uint32_t i, f;
    if (q16 >= 65536u) return filt_g_tbl(1024u);
    i = q16 >> 6;
    f = q16 & 63u;
    int32_t v0 = filt_g_tbl(i), v1 = filt_g_tbl(i + 1u);
    return v0 + (int32_t)(((int64_t)(v1 - v0) * (int32_t)f) >> 6);
}

static inline uint32_t lut1024_decim(uint32_t q16)
{
    uint32_t i, f;
    if (q16 >= 65536u) return 65536u;
    i = q16 >> 6;
    f = q16 & 63u;
    uint32_t v0 = decim_tbl(i), v1 = decim_tbl(i + 1u);
    return v0 + (uint32_t)(((int64_t)((int64_t)v1 - v0) * (int32_t)f) >> 6);
}

static inline uint32_t lut1024u(const uint32_t *t, uint32_t q16)
{
    uint32_t i, f;
    if (q16 >= 65536u) return t[1024];
    i = q16 >> 6;
    f = q16 & 63u;
    return t[i] + (uint32_t)(((int64_t)((int64_t)t[i + 1] - t[i]) * (int32_t)f) >> 6);
}

static inline uint32_t xs32(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return x;
}

typedef struct {
    uint32_t note_inc;
    uint16_t midi_freq;
    uint8_t wave, base_note;
} lxr_osc_t;

typedef struct {
    uint32_t inc;
    int32_t vol;
    uint8_t wave;
} trans_t;

typedef struct {
    int32_t value;
    uint32_t atk, dec;
    int32_t k;
    uint8_t slope_idx, state, repeat, rcnt, hold;
} slope_eg_t;

typedef struct {
    uint32_t dec;
    int32_t k;
} decay_eg_t;

typedef struct {
    uint32_t fval;
    int32_t q, drive;
} svf_t;

typedef struct {
    uint32_t phase, inc, offset;
    int32_t rnd;
    uint32_t rate, gone;
    int32_t hold;
    uint8_t wave, retrig, sync, mode, run;
} lfo_t;

typedef struct {
    int32_t amount;
    int32_t last;
    uint16_t dest;
} modnode_t;

typedef struct {
    lxr_osc_t osc, mod, mod2;
    trans_t tr;
    decay_eg_t peg;
    slope_eg_t aeg;
    svf_t flt;
    lfo_t lfo;
    int32_t fm1, fm2;
    int32_t peg_amt, mix, vol, velo;
    uint32_t pwm;
    uint32_t dec_closed, dec_open;
    int32_t drive, xamt;
    uint32_t dec_base, rp;
    int32_t rnd_f;
    uint32_t aeg_slope_q23, peg_slope_q23;
    int16_t pan_l, pan_r;
    uint8_t ftype, mix_oscs, vol_mod, is_open;
    uint8_t pan, bits, shape, tilt, choke_grp, xsrc, xmode;
    uint8_t rnd[4];
    uint8_t choking, gate;
} lxr_voice_t;

/* 16 independent drum pads mapped 1:1 to unique (bank 0..2, sub 0..5) pairs */
static const uint8_t PAD_BANK[NPAD] = { 0,0,0,0,0,0, 1,1, 2,2,2,2,2,2, 1,1 };
static const uint8_t PAD_SUB[NPAD]  = { 0,1,2,3,4,5, 5,2, 0,1,2,3,4,5, 4,3 };
static const uint8_t PAD_TOPO[NPAD] = {
    TOPO_DRUM, TOPO_DRUM, TOPO_DRUM, TOPO_SNARE, TOPO_CYM, TOPO_HAT, TOPO_HAT, TOPO_DRUM,
    TOPO_DRUM, TOPO_DRUM, TOPO_DRUM, TOPO_SNARE, TOPO_CYM, TOPO_HAT, TOPO_CYM, TOPO_SNARE
};
static const int8_t BANK_SUB_TO_PAD[NBANK][NVOICE] = {
    {  0,  1,  2,  3,  4,  5 },
    { -1, -1,  7, 15, 14,  6 },
    {  8,  9, 10, 11, 12, 13 }
};

/* All mutable state in .bss (zero-initialized, explicitly set up in lxr_init) */
static lxr_voice_t pad_vc[NPAD];
static uint32_t    pad_decim[NPAD];
static uint32_t    decim_all;
static modnode_t   pad_velo_mod[NPAD], pad_lfo_mod[NPAD];
static int32_t     pad_venv[NPAD];
static uint8_t     bank_par[NBANK][NPAR];
static uint8_t     bank_morph[NBANK][KIT_LEN];
static uint32_t    bank_mod_touched[NBANK][PAR_WORDS];

/* Universal 6-slot DSP voice pool */
static uint8_t     slot_pad[NVOICE];
static uint32_t    slot_age[NVOICE];
static uint32_t    slot_trig[NVOICE];
static uint8_t     slot_choke[NVOICE];
static uint32_t    pool_age;

static uint32_t    noise_rng, hit_rng, seq_bpm_x10, lxr_last_ms;
static uint8_t     morph_amt, kit_a, kit_b, lxr_cur_slot, lxr_has_tick, lxr_half_blk, lxr_slot_dirty;
static int16_t     lxr_kacc[8];
static uint16_t    lxr_kkey[8];
static uint8_t     lxr_nrpn_msb, lxr_nrpn_lsb, lxr_nrpn_armed, lxr_cc_all;

void lxr_mark_all_dirty(void)
{
    lxr_slot_dirty = 0x3Fu;
}

/* Shift+pad drum mute bitmask (drums 0..15). ARM maintains it in RAM_STATE
 * 0x20046036; de_sync_dsp mirrors it here and marks all slots dirty on change. */
uint16_t lxr_mute_mask;

#define MOD_ATK_MAX 120u
#define MOD_DEC_MAX 120u

static const uint8_t SYNC_SCALE_X4[12] = {0, 1, 2, 4, 8, 12, 16, 24, 32, 48, 64, 128};

static const uint8_t INIT_KIT[254] = {
    0x49, 0x6e, 0x69, 0x74, 0x6b, 0x69, 0x74, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x04, 0x00, 0x1f, 0x3f,
    0x29, 0x3f, 0x3a, 0x3f, 0x2d, 0x40, 0x7f, 0x3f, 0x32, 0x3f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7f,
    0x3d, 0x00, 0x00, 0x00, 0x00, 0x38, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x44, 0x68, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x15, 0x00, 0x0d, 0x00, 0x03, 0x00, 0x0a, 0x00, 0x6b, 0x00, 0x05, 0x11, 0x2e, 0x0b,
    0x04, 0x0a, 0x00, 0x06, 0x00, 0x00, 0x1a, 0x5d, 0x07, 0x0e, 0x2c, 0x0e, 0x7f, 0x51, 0x16, 0x0a, 0x0e, 0x0f,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x3f, 0x3f, 0x3f, 0x00, 0x00, 0x3f,
    0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00
};

static inline uint32_t noise_next(void) { return xs32(&noise_rng); }
static int32_t hit_rand(void) { return (int32_t)(xs32(&hit_rng) >> 16) - 32768; }

static inline int par_sound(uint32_t p) { return p < END_OF_SOUND_PARAMETERS || (p >= NUM_PARAMS && p < NPAR); }
static inline uint32_t kit_par(uint32_t i) { return i < END_OF_SOUND_PARAMETERS ? i : i + KIT_GAP; }
static inline uint32_t kit_idx(uint32_t p) { return p < END_OF_SOUND_PARAMETERS ? p : p - KIT_GAP; }

static inline lxr_voice_t *vc_of(uint32_t b, uint32_t sub)
{
    if (b >= NBANK || sub >= NVOICE) return NULL;
    int8_t p = BANK_SUB_TO_PAD[b][sub];
    return (p >= 0) ? &pad_vc[(uint32_t)p] : NULL;
}

static inline uint32_t fine_q16(uint32_t fine)
{
    return 65536u + (uint32_t)(((int32_t)fine * 2 - 127) * 3897 / 254);
}

static void osc_recalc(lxr_osc_t *o)
{
    int32_t n = (int32_t)(o->midi_freq >> 8) + (int32_t)o->base_note - SEQ_DEFAULT_NOTE;
    n = clamp32(n, 0, 127);
    o->note_inc = (uint32_t)(((uint64_t)NOTE_INC[n] * fine_q16(o->midi_freq & 0xFFu)) >> 16);
}

static void osc_base_note(lxr_osc_t *o, uint32_t note)
{
    o->base_note = (uint8_t)note;
    osc_recalc(o);
}

static void set_coarse(lxr_osc_t *o, uint32_t itg)
{
    o->midi_freq = (uint16_t)((o->midi_freq & 0x00FFu) | ((itg & 0xFFu) << 8));
    osc_recalc(o);
}

static void set_fine(lxr_osc_t *o, uint32_t itg)
{
    o->midi_freq = (uint16_t)((o->midi_freq & 0xFF00u) | (itg & 0xFFu));
    osc_recalc(o);
}

static int32_t eg_shape(int32_t v, int32_t k)
{
    int64_t num;
    int32_t den;
    if (v <= 0) return 0;
    if (v >= EG_ONE) return EG_ONE;
    if (k == 0) return v;
    num = (int64_t)(65536 + (int64_t)k) * v;
    den = 65536 + (int32_t)(((int64_t)k * v) >> 24);
    if (den <= 0) return v;
    /* 32-bit exact fixed divide without __aeabi_ldivmod when num fits signed 32 after scaling */
    if (num >= -0x7FFFFFFFLL && num <= 0x7FFFFFFFLL)
        return (int32_t)num / den;
    /* Binary long division for 33..48-bit numerator / positive den */
    uint64_t un = (num < 0) ? (uint64_t)(-num) : (uint64_t)num;
    uint64_t ud = (uint64_t)(uint32_t)den;
    uint32_t q = 0u;
    for (int bit = 30; bit >= 0; bit--) {
        uint64_t d = ud << (unsigned)bit;
        if (un >= d) { un -= d; q |= (1u << (unsigned)bit); }
    }
    return (num < 0) ? -(int32_t)q : (int32_t)q;
}

static void slope_trigger(slope_eg_t *e)
{
    if (!e->repeat) {
        e->state = EG_A;
    } else {
        e->state = EG_REPEAT;
        e->value = EG_ONE;
    }
    e->rcnt = e->repeat;
}

static int32_t slope_calc(slope_eg_t *e)
{
    int32_t v = e->value;
    switch (e->state) {
    case EG_REPEAT:
        if (v > 0) v -= (int32_t)e->atk;
        else {
            e->rcnt--;
            if (e->rcnt == 0) e->state = e->hold ? EG_H : EG_D;
            v = EG_ONE;
        }
        e->value = v;
        return eg_shape(v, e->k);
    case EG_A:
        v += (int32_t)e->atk;
        if (v >= EG_ONE) {
            v = EG_ONE;
            e->state = e->hold ? EG_H : EG_D;
        }
        e->value = v;
        return eg_shape(v, EG_SLOPE[127u - (e->slope_idx & 127u)]);
    case EG_H:
        return eg_shape(e->value, e->k);
    case EG_D:
        if (v > 0) {
            v -= (int32_t)e->dec;
            if (v <= 0) {
                e->value = 0;
                e->state = EG_STOPPED;
                return 0;
            }
            e->value = v;
            return eg_shape(v, e->k);
        }
        e->value = 0;
        e->state = EG_STOPPED;
        return 0;
    default:
        return 0;
    }
}

static void slope_step_fast(slope_eg_t *e)
{
    int32_t v = e->value;
    switch (e->state) {
    case EG_REPEAT:
        if (v > 0) v -= (int32_t)e->atk;
        else {
            e->rcnt--;
            if (e->rcnt == 0) e->state = e->hold ? EG_H : EG_D;
            v = EG_ONE;
        }
        e->value = v;
        break;
    case EG_A:
        v += (int32_t)e->atk;
        if (v >= EG_ONE) {
            v = EG_ONE;
            e->state = e->hold ? EG_H : EG_D;
        }
        e->value = v;
        break;
    case EG_D:
        v -= (int32_t)e->dec;
        if (v <= 0) {
            e->value = 0;
            e->state = EG_STOPPED;
        } else {
            e->value = v;
        }
        break;
    default:
        break;
    }
}

static void lfo_update_inc(lfo_t *l)
{
    if (!l->sync || l->sync > 11u) {
        l->inc = lut1024u(LFO_INC, l->rate);
    } else {
        uint64_t num = ((uint64_t)seq_bpm_x10 * SYNC_SCALE_X4[l->sync] * BLOCK) << 32;
        uint32_t den = 10u * 60u * 4u * 4u * FS;
        uint32_t q = 0u;
        for (int bit = 31; bit >= 0; bit--) {
            uint64_t d = (uint64_t)den << (unsigned)bit;
            if (num >= d) { num -= d; q |= (1u << (unsigned)bit); }
        }
        l->inc = q;
    }
}

static int32_t lfo_wave(lfo_t *l, uint32_t old)
{
    switch (l->wave) {
    case LFO_SINE: {
        int32_t u = (int32_t)(l->phase >> 16) - 32768;
        int32_t au = u < 0 ? -u : u;
        int32_t p = (int32_t)(((int64_t)u * (32768 - au)) >> 13);
        return clamp32(32768 + p, 0, 65536);
    }
    case LFO_TRI: {
        uint32_t p = l->phase >> 15;
        return 65536 - iabs((int32_t)p - 65536);
    }
    case LFO_SAW_UP:   return (int32_t)(l->phase >> 16);
    case LFO_REC:      return l->phase > 0x7FFFFFFFu ? 65536 : 0;
    case LFO_NOISE:
        if (old > l->phase) l->rnd = (int32_t)(noise_next() >> 16);
        return l->rnd;
    case LFO_SAW_DOWN: return (int32_t)((0xFFFFFFFFu - l->phase) >> 16);
    case LFO_EXP_UP: {
        int64_t x = l->phase >> 16;
        return (int32_t)((x * x * x) >> 32);
    }
    case LFO_EXP_DOWN: {
        int64_t x = (0xFFFFFFFFu - l->phase) >> 16;
        return (int32_t)((x * x * x) >> 32);
    }
    default:
        return 0;
    }
}

static int32_t lfo_calc(lfo_t *l)
{
    uint32_t old = l->phase;
    uint32_t step = l->inc;
    int32_t v;
    if (l->mode >= LM_ONE) {
        uint32_t end = l->mode == LM_ONE ? 0xFFFFFFFFu : 0x80000000u;
        if (l->run) {
            uint32_t d = end - l->gone < step ? end - l->gone : step;
            l->phase += d;
            l->gone += d;
            l->run = l->gone < end;
        }
    } else {
        l->phase += step;
    }
    v = lfo_wave(l, old);
    return l->mode == LM_HOLD ? l->hold : v;
}

static void lfo_mode_set(lfo_t *l, uint32_t m)
{
    if (l->mode == m) return;
    l->mode = (uint8_t)m;
    l->run = 0;
    l->gone = 0;
    if (m >= LM_ONE) l->phase = l->offset;
    l->hold = lfo_wave(l, l->phase);
}

static void lfo_hit(lfo_t *l)
{
    if (l->mode == LM_HOLD) {
        l->hold = lfo_wave(l, l->phase);
        return;
    }
    l->phase = l->offset;
    if (l->mode >= LM_ONE) {
        l->gone = 0;
        l->run = 1;
        if (l->wave == LFO_NOISE) l->rnd = (int32_t)(noise_next() >> 16);
    }
}

static void voice_pan_latch(lxr_voice_t *v)
{
    int32_t p = v->pan & 127u;
    if (v->rnd[3])
        p = clamp32(p + hit_rand() * v->rnd[3] / (127 * 512), 0, 127);
    v->pan_l = (int16_t)(PAN_L[p] >> 1);
    v->pan_r = (int16_t)(PAN_L[127u - (uint32_t)p] >> 1);
}

static uint32_t trans_offset(const lxr_voice_t *v)
{
    return v->tr.wave == TR_OFFSET ? (uint32_t)(65536 - (v->tr.vol << 1)) : 65536u;
}

static uint32_t par_max_k(uint32_t p)
{
    if (p >= PAR_BITS1 && p < PAR_BITS1 + 6u)         return 15;
    if (p >= PAR_SHAPE1 && p < PAR_SHAPE1 + 6u)       return NSHAPE - 1u;
    if (p >= PAR_CHOKE1 && p < PAR_CHOKE1 + 6u)       return 4;
    if (p >= PAR_XSRC1 && p < PAR_XSRC1 + 6u)         return 6;
    if (p >= PAR_XMODE1 && p < PAR_XMODE1 + 6u)       return NXMODE - 1u;
    if (p >= PAR_LFOMODE1 && p < PAR_LFOMODE1 + 6u)   return NLFOMODE - 1u;
    if (p >= PAR_GATE1 && p < PAR_GATE1 + 6u)         return 1;
    return 127;
}

static uint32_t mod_dest(uint32_t idx)
{
    return idx < NUM_MOD_TARGETS ? (uint32_t)MOD_TARGETS[idx] : 0u;
}

static uint32_t morph_lerp(uint32_t a, uint32_t b, uint32_t x)
{
    int32_t v = ((int32_t)a * 255) + ((int32_t)b - (int32_t)a) * (int32_t)x + 127;
    if (v < 0) v = 0;
    return (uint32_t)v / 255u;
}

static uint32_t morph_mix(uint32_t p, uint32_t a, uint32_t b, uint32_t x)
{
    if (p >= PAR_FILTER_TYPE_1 && p <= PAR_FILTER_TYPE_6 && (a >= F_OFF - 1u || b >= F_OFF - 1u) && a != b)
        return x < 128u ? a : b;
    return morph_lerp(a, b, x);
}

static int morph_excluded(uint32_t p)
{
    return (p >= PAR_AUDIO_OUT1 && p <= PAR_AUDIO_OUT6) || (p >= PAR_VEL_DEST_1 && p <= PAR_VEL_DEST_6) ||
           (p >= PAR_VOICE_LFO1 && p <= PAR_TARGET_LFO6) || p == PAR_FX_TYPE || p == PAR_MORPH_KIT_DEST ||
           p == PAR_REV_TYPE || (p >= PAR_LFOMODE1 && p < NPAR);
}

static uint32_t par_base_bank(uint32_t b, uint32_t p)
{
    if (par_sound(p) && morph_amt && !morph_excluded(p))
        return morph_mix(p, bank_par[b][p], bank_morph[b][kit_idx(p)], morph_amt);
    return bank_par[b][p];
}

static uint32_t pick(uint32_t itg, uint32_t q16, int mod, uint32_t n)
{
    if (mod) {
        uint32_t w = (uint32_t)(((uint64_t)n * q16) >> 16);
        return w >= n ? n - 1u : w;
    }
    return itg;
}

static inline uint32_t q16_of(uint32_t v) { return v >= 127u ? 65536u : v * 65536u / 127u; }

static uint32_t lxr_slope_q23(int32_t k_q16)
{
    if (k_q16 == 0) return 0u;
    if (k_q16 > 0) {
        uint64_t num = (uint64_t)(uint32_t)k_q16 * 0x7FFFFFull;
        uint64_t den = 65536ull + (uint64_t)(uint32_t)k_q16;
        uint32_t q = 0u;
        for (int bit = 22; bit >= 0; bit--) {
            uint64_t d = den << (unsigned)bit;
            if (num >= d) { num -= d; q |= (1u << (unsigned)bit); }
        }
        return q;
    } else {
        int32_t s = k_q16 <= -65535 ? -0x7FFF00 : (k_q16 << 7);
        return (uint32_t)s & 0xFFFFFFu;
    }
}

static void snd_apply_bank(uint32_t b, uint32_t p, uint32_t itg, uint32_t q16, int mod)
{
    int32_t f = (int32_t)(q16 > 65536u ? 65536u : q16);
    lxr_voice_t *v;
    int8_t pid;

    if (p >= PAR_COARSE1 && p <= PAR_FINE6) {
        if ((v = vc_of(b, (p - PAR_COARSE1) >> 1)) != NULL) {
            if ((p - PAR_COARSE1) & 1u) set_fine(&v->osc, itg);
            else set_coarse(&v->osc, itg);
        }
        return;
    }
    if (p >= PAR_FILTER_FREQ_1 && p <= PAR_FILTER_FREQ_6) {
        if ((v = vc_of(b, p - PAR_FILTER_FREQ_1)) != NULL) { v->flt.fval = (uint32_t)f; }
        return;
    }
    if (p >= PAR_RESO_1 && p <= PAR_RESO_6) {
        if ((v = vc_of(b, p - PAR_RESO_1)) != NULL) {
            int32_t q = 65536 - f;
            if (q < 1311) q = 1311;
            v->flt.q = q;
        }
        return;
    }
    if (p >= PAR_VELOA1 && p <= PAR_VELOD6_OPEN) {
        static const uint8_t VI[13] = {0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 5};
        uint32_t k = p - PAR_VELOA1;
        if ((v = vc_of(b, VI[k])) != NULL) {
            uint32_t idx = itg & 127u;
            uint32_t atk_i = idx > MOD_ATK_MAX ? MOD_ATK_MAX : idx;
            uint32_t dec_i = idx > MOD_DEC_MAX ? MOD_DEC_MAX : idx;
            if (k == 11u) {
                v->dec_closed = EG_DEC[dec_i];
                if (!v->is_open) v->aeg.dec = v->dec_closed;
            } else if (k == 12u) {
                v->dec_open = EG_DEC[dec_i];
                if (v->is_open) v->aeg.dec = v->dec_open;
            } else if (k & 1u) {
                v->aeg.dec = v->dec_base = EG_DEC[dec_i];
            } else {
                v->aeg.atk = EG_ATK[atk_i];
            }
        }
        return;
    }
    if (p >= PAR_VOL_SLOPE1 && p <= PAR_VOL_SLOPE6) {
        if ((v = vc_of(b, p - PAR_VOL_SLOPE1)) != NULL) {
            v->aeg.slope_idx = (uint8_t)(itg & 127u);
            v->aeg.k = EG_SLOPE[v->aeg.slope_idx];
            v->aeg_slope_q23 = lxr_slope_q23(v->aeg.k);
        }
        return;
    }
    if (p >= PAR_MOD_EG1 && p <= PAR_MOD_EG4) {
        uint32_t idx = itg & 127u;
        uint32_t atk_i = idx > MOD_ATK_MAX ? MOD_ATK_MAX : idx;
        if ((v = vc_of(b, p - PAR_MOD_EG1)) != NULL) v->peg.dec = EG_ATK[atk_i];
        return;
    }
    if (p >= PAR_MODAMNT1 && p <= PAR_MODAMNT4) {
        if ((v = vc_of(b, p - PAR_MODAMNT1)) != NULL) v->peg_amt = (int32_t)u24_le(PITCH_AMT_24, itg & 127u);
        return;
    }
    if (p >= PAR_PITCH_SLOPE1 && p <= PAR_PITCH_SLOPE4) {
        if ((v = vc_of(b, p - PAR_PITCH_SLOPE1)) != NULL) {
            v->peg.k = DEC_SLOPE[itg & 127u];
            v->peg_slope_q23 = lxr_slope_q23(v->peg.k);
        }
        return;
    }
    if (p >= PAR_FMAMNT1 && p <= PAR_FM_FREQ3) {
        if ((v = vc_of(b, (p - PAR_FMAMNT1) >> 1)) != NULL) {
            if ((p - PAR_FMAMNT1) & 1u) set_coarse(&v->mod, itg);
            else v->fm1 = f >> 1;
        }
        return;
    }
    if (p >= PAR_VOL1 && p <= PAR_VOL6) {
        if ((v = vc_of(b, p - PAR_VOL1)) != NULL) v->vol = f >> 1;
        return;
    }
    if (p >= PAR_DRIVE1 && p <= PAR_HAT_DISTORTION) {
        if ((v = vc_of(b, p - PAR_DRIVE1)) != NULL) v->drive = f;
        return;
    }
    if (p >= PAR_VOICE_DECIMATION1 && p <= PAR_VOICE_DECIMATION_ALL) {
        uint32_t sub = p - PAR_VOICE_DECIMATION1;
        uint32_t rate = lut1024_decim((uint32_t)f);
        if (sub == NVOICE) { if (b == 0u) decim_all = rate; }
        else if ((pid = BANK_SUB_TO_PAD[b][sub]) >= 0) pad_decim[(uint32_t)pid] = rate;
        return;
    }
    if (p >= PAR_FREQ_LFO1 && p <= PAR_FREQ_LFO6) {
        if ((v = vc_of(b, p - PAR_FREQ_LFO1)) != NULL) {
            v->lfo.rate = (uint32_t)f;
            lfo_update_inc(&v->lfo);
        }
        return;
    }
    if (p >= PAR_AMOUNT_LFO1 && p <= PAR_AMOUNT_LFO6) {
        if ((pid = BANK_SUB_TO_PAD[b][p - PAR_AMOUNT_LFO1]) >= 0) pad_lfo_mod[(uint32_t)pid].amount = f;
        return;
    }
    if (p >= PAR_FILTER_DRIVE_1 && p <= PAR_FILTER_DRIVE_6) {
        if ((v = vc_of(b, p - PAR_FILTER_DRIVE_1)) != NULL)
            v->flt.drive = 1638 + (int32_t)(((int64_t)f * f * 6) >> 20);
        return;
    }
    if (p >= PAR_MIX_MOD_1 && p <= PAR_MIX_MOD_3) {
        if ((v = vc_of(b, p - PAR_MIX_MOD_1)) != NULL) v->mix_oscs = itg != 0u;
        return;
    }
    if (p >= PAR_VOLUME_MOD_ON_OFF1 && p <= PAR_VOLUME_MOD_ON_OFF6) {
        if ((v = vc_of(b, p - PAR_VOLUME_MOD_ON_OFF1)) != NULL) v->vol_mod = itg != 0u;
        return;
    }
    if (p >= PAR_VELO_MOD_AMT_1 && p <= PAR_VELO_MOD_AMT_6) {
        if ((pid = BANK_SUB_TO_PAD[b][p - PAR_VELO_MOD_AMT_1]) >= 0) pad_velo_mod[(uint32_t)pid].amount = f;
        return;
    }
    if (p >= PAR_VEL_DEST_1 && p <= PAR_VEL_DEST_6) {
        if ((pid = BANK_SUB_TO_PAD[b][p - PAR_VEL_DEST_1]) >= 0) pad_velo_mod[(uint32_t)pid].dest = (uint16_t)mod_dest(itg);
        return;
    }
    if (p >= PAR_WAVE_LFO1 && p <= PAR_WAVE_LFO6) {
        if ((v = vc_of(b, p - PAR_WAVE_LFO1)) != NULL) v->lfo.wave = (uint8_t)pick(itg, (uint32_t)f, mod, NLFO);
        return;
    }
    if (p >= PAR_TARGET_LFO1 && p <= PAR_TARGET_LFO6) {
        if ((pid = BANK_SUB_TO_PAD[b][p - PAR_TARGET_LFO1]) >= 0) pad_lfo_mod[(uint32_t)pid].dest = (uint16_t)mod_dest(itg);
        return;
    }
    if (p >= PAR_RETRIGGER_LFO1 && p <= PAR_RETRIGGER_LFO6) {
        if ((v = vc_of(b, p - PAR_RETRIGGER_LFO1)) != NULL)
            v->lfo.retrig = (uint8_t)(mod ? (7u * (uint32_t)f) >> 16 : itg);
        return;
    }
    if (p >= PAR_SYNC_LFO1 && p <= PAR_SYNC_LFO6) {
        if ((v = vc_of(b, p - PAR_SYNC_LFO1)) != NULL) {
            v->lfo.sync = (uint8_t)itg;
            lfo_update_inc(&v->lfo);
        }
        return;
    }
    if (p >= PAR_OFFSET_LFO1 && p <= PAR_OFFSET_LFO6) {
        if ((v = vc_of(b, p - PAR_OFFSET_LFO1)) != NULL)
            v->lfo.offset = f >= 65536 ? 0xFFFFFFFFu : (uint32_t)f << 16;
        return;
    }
    if (p >= PAR_FILTER_TYPE_1 && p <= PAR_FILTER_TYPE_6) {
        if ((v = vc_of(b, p - PAR_FILTER_TYPE_1)) != NULL) {
            uint32_t t = mod ? ((uint32_t)(((uint64_t)F_LP2 * (uint32_t)f) >> 16) + 1u) : itg + 1u;
            v->ftype = (uint8_t)(mod && t >= F_OFF ? F_OFF - 1u : t);
        }
        return;
    }
    if (p >= PAR_TRANS1_VOL && p <= PAR_TRANS6_VOL) {
        if ((v = vc_of(b, p - PAR_TRANS1_VOL)) != NULL) v->tr.vol = f >> 1;
        return;
    }
    if (p >= PAR_TRANS1_WAVE && p <= PAR_TRANS6_WAVE) {
        if ((v = vc_of(b, p - PAR_TRANS1_WAVE)) != NULL) {
            uint32_t w = pick(itg, (uint32_t)f, mod, LXR_TRANS_N + 2u);
            v->tr.wave = (uint8_t)(w < LXR_TRANS_N + 2u ? w : 0u);
        }
        return;
    }
    if (p >= PAR_TRANS1_FREQ && p <= PAR_TRANS6_FREQ) {
        if ((v = vc_of(b, p - PAR_TRANS1_FREQ)) != NULL)
            v->tr.inc = 262144u + (((itg & 127u) << 20) * 10u) / 339u;
        return;
    }
    if (p >= PAR_AUDIO_OUT1 && p <= PAR_AUDIO_OUT6) {
        return;
    }
    if (p >= PAR_RND_PITCH1 && p < PAR_XSRC1) {
        uint32_t k = p - PAR_RND_PITCH1;
        if ((v = vc_of(b, k % 6u)) != NULL) v->rnd[k / 6u] = (uint8_t)(itg & 127u);
        return;
    }
    if (p >= PAR_PWM_1 && p <= PAR_PWM_6) {
        if ((v = vc_of(b, p - PAR_PWM_1)) != NULL) v->pwm = (uint32_t)f;
        return;
    }

    switch (p) {
    case PAR_OSC_WAVE_DRUM1: case PAR_OSC_WAVE_DRUM2: case PAR_OSC_WAVE_DRUM3:
        if ((v = vc_of(b, p - PAR_OSC_WAVE_DRUM1)) != NULL) v->osc.wave = (uint8_t)pick(itg, (uint32_t)f, mod, NWAVE);
        break;
    case PAR_OSC_WAVE_SNARE:
        if ((v = vc_of(b, V_SNARE)) != NULL) v->osc.wave = (uint8_t)pick(itg, (uint32_t)f, mod, NWAVE);
        break;
    case PAR_WAVE1_CYM:
        if ((v = vc_of(b, V_CYM)) != NULL) v->osc.wave = (uint8_t)pick(itg, (uint32_t)f, mod, NWAVE);
        break;
    case PAR_WAVE1_HH:
        if ((v = vc_of(b, V_HAT)) != NULL) v->osc.wave = (uint8_t)pick(itg, (uint32_t)f, mod, NWAVE);
        break;
    case PAR_MOD_WAVE_DRUM1: case PAR_MOD_WAVE_DRUM2: case PAR_MOD_WAVE_DRUM3:
        if ((v = vc_of(b, p - PAR_MOD_WAVE_DRUM1)) != NULL) v->mod.wave = (uint8_t)pick(itg, (uint32_t)f, mod, NWAVE);
        break;
    case PAR_WAVE2_CYM:
        if ((v = vc_of(b, V_CYM)) != NULL) v->mod.wave = (uint8_t)pick(itg, (uint32_t)f, mod, NWAVE);
        break;
    case PAR_WAVE3_CYM:
        if ((v = vc_of(b, V_CYM)) != NULL) v->mod2.wave = (uint8_t)pick(itg, (uint32_t)f, mod, NWAVE);
        break;
    case PAR_WAVE2_HH:
        if ((v = vc_of(b, V_HAT)) != NULL) v->mod.wave = (uint8_t)pick(itg, (uint32_t)f, mod, NWAVE);
        break;
    case PAR_WAVE3_HH:
        if ((v = vc_of(b, V_HAT)) != NULL) v->mod2.wave = (uint8_t)pick(itg, (uint32_t)f, mod, NWAVE);
        break;
    case PAR_NOISE_FREQ1:
        if ((v = vc_of(b, V_SNARE)) != NULL) v->mod.note_inc = (uint32_t)(((uint64_t)f * 22000u * 89478u) >> 16);
        break;
    case PAR_MIX1:
        if ((v = vc_of(b, V_SNARE)) != NULL) v->mix = f >> 1;
        break;
    case PAR_MOD_OSC_F1_CYM:    if ((v = vc_of(b, V_CYM)) != NULL) set_coarse(&v->mod, itg); break;
    case PAR_MOD_OSC_F2_CYM:    if ((v = vc_of(b, V_CYM)) != NULL) set_coarse(&v->mod2, itg); break;
    case PAR_MOD_OSC_GAIN1_CYM: if ((v = vc_of(b, V_CYM)) != NULL) v->fm1 = f >> 1; break;
    case PAR_MOD_OSC_GAIN2_CYM: if ((v = vc_of(b, V_CYM)) != NULL) v->fm2 = f >> 1; break;
    case PAR_MOD_OSC_F1:        if ((v = vc_of(b, V_HAT)) != NULL) set_coarse(&v->mod, itg); break;
    case PAR_MOD_OSC_F2:        if ((v = vc_of(b, V_HAT)) != NULL) set_coarse(&v->mod2, itg); break;
    case PAR_MOD_OSC_GAIN1:     if ((v = vc_of(b, V_HAT)) != NULL) v->fm1 = f >> 1; break;
    case PAR_MOD_OSC_GAIN2:     if ((v = vc_of(b, V_HAT)) != NULL) v->fm2 = f >> 1; break;
    case PAR_REPEAT4:           if ((v = vc_of(b, V_SNARE)) != NULL) v->aeg.repeat = (uint8_t)(itg > 15u ? 15u : itg); break;
    case PAR_REPEAT5:           if ((v = vc_of(b, V_CYM)) != NULL) v->aeg.repeat = (uint8_t)(itg > 15u ? 15u : itg); break;
    case PAR_PAN1: case PAR_PAN2: case PAR_PAN3:
        if ((v = vc_of(b, p - PAR_PAN1)) != NULL) { v->pan = (uint8_t)itg; voice_pan_latch(v); }
        break;
    case PAR_PAN4: case PAR_PAN5: case PAR_PAN6:
        if ((v = vc_of(b, p - PAR_PAN4 + 3u)) != NULL) { v->pan = (uint8_t)itg; voice_pan_latch(v); }
        break;
    case PAR_BITS1: case PAR_BITS1 + 1: case PAR_BITS1 + 2:
    case PAR_BITS1 + 3: case PAR_BITS1 + 4: case PAR_BITS1 + 5:
        if ((v = vc_of(b, p - PAR_BITS1)) != NULL)
            v->bits = (uint8_t)(mod ? (15u * (uint32_t)f) >> 16 : (itg > 15u ? 15u : itg));
        break;
    case PAR_SHAPE1: case PAR_SHAPE1 + 1: case PAR_SHAPE1 + 2:
    case PAR_SHAPE1 + 3: case PAR_SHAPE1 + 4: case PAR_SHAPE1 + 5:
        if ((v = vc_of(b, p - PAR_SHAPE1)) != NULL)
            v->shape = (uint8_t)pick(itg < NSHAPE ? itg : 0u, (uint32_t)f, mod, NSHAPE);
        break;
    case PAR_TILT1: case PAR_TILT1 + 1: case PAR_TILT1 + 2:
    case PAR_TILT1 + 3: case PAR_TILT1 + 4: case PAR_TILT1 + 5:
        if ((v = vc_of(b, p - PAR_TILT1)) != NULL) v->tilt = (uint8_t)(itg & 127u);
        break;
    case PAR_CHOKE1: case PAR_CHOKE1 + 1: case PAR_CHOKE1 + 2:
    case PAR_CHOKE1 + 3: case PAR_CHOKE1 + 4: case PAR_CHOKE1 + 5:
        if ((v = vc_of(b, p - PAR_CHOKE1)) != NULL) v->choke_grp = (uint8_t)(itg > 4u ? 0u : itg);
        break;
    case PAR_XSRC1: case PAR_XSRC1 + 1: case PAR_XSRC1 + 2:
    case PAR_XSRC1 + 3: case PAR_XSRC1 + 4: case PAR_XSRC1 + 5:
        if ((v = vc_of(b, p - PAR_XSRC1)) != NULL) v->xsrc = (uint8_t)(itg > 6u ? 0u : itg);
        break;
    case PAR_XMODE1: case PAR_XMODE1 + 1: case PAR_XMODE1 + 2:
    case PAR_XMODE1 + 3: case PAR_XMODE1 + 4: case PAR_XMODE1 + 5:
        if ((v = vc_of(b, p - PAR_XMODE1)) != NULL)
            v->xmode = (uint8_t)pick(itg < NXMODE ? itg : 0u, (uint32_t)f, mod, NXMODE);
        break;
    case PAR_XAMT1: case PAR_XAMT1 + 1: case PAR_XAMT1 + 2:
    case PAR_XAMT1 + 3: case PAR_XAMT1 + 4: case PAR_XAMT1 + 5:
        if ((v = vc_of(b, p - PAR_XAMT1)) != NULL) v->xamt = f >> 1;
        break;
    case PAR_LFOMODE1: case PAR_LFOMODE1 + 1: case PAR_LFOMODE1 + 2:
    case PAR_LFOMODE1 + 3: case PAR_LFOMODE1 + 4: case PAR_LFOMODE1 + 5:
        if ((v = vc_of(b, p - PAR_LFOMODE1)) != NULL)
            lfo_mode_set(&v->lfo, pick(itg < NLFOMODE ? itg : 0u, (uint32_t)f, mod, NLFOMODE));
        break;
    case PAR_GATE1: case PAR_GATE1 + 1: case PAR_GATE1 + 2:
    case PAR_GATE1 + 3: case PAR_GATE1 + 4: case PAR_GATE1 + 5:
        if ((v = vc_of(b, p - PAR_GATE1)) != NULL) {
            v->gate = (uint8_t)(pick(itg ? 1u : 0u, (uint32_t)f, mod, 2) != 0u);
            if (!v->gate) {
                v->aeg.hold = 0;
                if (v->aeg.state == EG_H) v->aeg.state = EG_D;
            }
        }
        break;
    default:
        break;
    }
}

static void mark_bank_slots_dirty(uint32_t b)
{
    uint32_t s;
    for (s = 0u; s < NVOICE; s++) {
        if (PAD_BANK[slot_pad[s] & 15u] == b)
            lxr_slot_dirty |= (uint8_t)(1u << s);
    }
}

static void snd_refresh_bank(uint32_t b, uint32_t p)
{
    uint32_t v = par_base_bank(b, p);
    snd_apply_bank(b, p, v, q16_of(v), 0);
    if (p == PAR_VOICE_DECIMATION_ALL) {
        lxr_slot_dirty = 0x3Fu;
        return;
    }
    mark_bank_slots_dirty(b);
}

static void snd_refresh_all(void)
{
    uint32_t b, i;
    for (b = 0; b < NBANK; b++) {
        for (i = 1; i < KIT_LEN; i++) {
            uint32_t p = kit_par(i);
            uint32_t v = par_base_bank(b, p);
            snd_apply_bank(b, p, v, q16_of(v), 0);
        }
    }
    /* Ensure Pad 6 OHH stays open and uses open decay (default choke is initialized in unpack_16pad_kit) */
    pad_vc[5].is_open = 0u;
    pad_vc[6].is_open = 1u;
    pad_vc[6].aeg.dec = pad_vc[6].dec_open;
    lxr_slot_dirty = 0x3Fu;
}

static void modnode_update_pad(uint32_t pad, modnode_t *m, int32_t val)
{
    uint32_t b = PAD_BANK[pad];
    int32_t nv;
    m->last = val;
    if (!m->dest || !m->amount) return;
    if (m->dest >= NUM_PARAMS) {
        uint32_t mx = par_max_k(m->dest), base = par_base_bank(b, m->dest);
        nv = (int32_t)(base >= mx ? 65536u : base * 65536u / mx);
    } else {
        nv = (int32_t)q16_of(par_base_bank(b, m->dest));
    }
    nv += (int32_t)(((int64_t)m->amount * (2 * val - 65536)) >> 16);
    nv = clamp32(nv, 0, 65536);
    snd_apply_bank(b, m->dest, (uint32_t)(nv * 127) >> 16, (uint32_t)nv, 1);
    bank_mod_touched[b][m->dest >> 5] |= 1u << (m->dest & 31u);
    if (m->dest == PAR_VOICE_DECIMATION_ALL) lxr_slot_dirty = 0x3Fu;
    else mark_bank_slots_dirty(b);
}

static void modnodes_block(void)
{
    uint32_t b, w, p;
    for (b = 0; b < NBANK; b++) {
        for (w = 0; w < PAR_WORDS; w++) {
            uint32_t m = bank_mod_touched[b][w];
            bank_mod_touched[b][w] = 0;
            while (m) {
                uint32_t bit = (uint32_t)__builtin_ctz(m);
                m &= m - 1u;
                snd_refresh_bank(b, w * 32u + bit);
            }
        }
    }
    for (p = 0; p < NPAD; p++) {
        if (pad_vc[p].aeg.state == EG_STOPPED) continue;
        if (pad_velo_mod[p].dest && pad_velo_mod[p].amount)
            modnode_update_pad(p, &pad_velo_mod[p], pad_velo_mod[p].last);
    }
    for (p = 0; p < NPAD; p++) {
        if (pad_vc[p].aeg.state == EG_STOPPED) continue;
        if (pad_lfo_mod[p].dest && pad_lfo_mod[p].amount) {
            int32_t lv = lfo_calc(&pad_vc[p].lfo);
            modnode_update_pad(p, &pad_lfo_mod[p], lv);
        }
    }
}

/* ---- Factory Kit Unpacker (85 Erica Synths LXR-02 Kits) ---- */
static uint32_t init_kit_k(uint32_t p)
{
    if (p >= PAR_TILT1 && p < PAR_TILT1 + 6u) return 64u;
    return p == PAR_REV_SIZE ? 64u : p == PAR_REV_DAMP ? 48u : p == PAR_REV_LEVEL ? 100u : 0u;
}

static void kit_init_values(uint8_t *p)
{
    uint32_t i;
    for (i = 0; i < KIT_LEN; i++)
        p[i] = (uint8_t)(i >= END_OF_SOUND_PARAMETERS ? init_kit_k(kit_par(i))
                         : i + 8u < sizeof INIT_KIT ? INIT_KIT[i + 8u] : 0u);
}

static void kit_sanitize(uint8_t *p)
{
    uint32_t i;
    for (i = 0; i < 6u; i++) {
        uint8_t vd = p[PAR_VEL_DEST_1 + i];
        uint8_t ld = p[PAR_TARGET_LFO1 + i];
        uint8_t ft = p[PAR_FILTER_TYPE_1 + i];
        if (vd >= NUM_MOD_TARGETS || (vd != 0u && MOD_TARGETS[vd] >= PAR_FX_P1 && MOD_TARGETS[vd] <= PAR_FX_P4))
            p[PAR_VEL_DEST_1 + i] = 0u;
        if (ld >= NUM_MOD_TARGETS || (ld != 0u && MOD_TARGETS[ld] >= PAR_FX_P1 && MOD_TARGETS[ld] <= PAR_FX_P4)) {
            p[PAR_TARGET_LFO1 + i] = 0u;
            ld = 0u;
        }
        if (p[PAR_TRANS1_WAVE + i] >= LXR_TRANS_N + 2u) p[PAR_TRANS1_WAVE + i] = 0u;
        if (p[PAR_AUDIO_OUT1 + i] >= 6u) p[PAR_AUDIO_OUT1 + i] = 0u;
        if (p[PAR_VOL1 + i] < 48u) p[PAR_VOL1 + i] = 48u;
        if ((ft == 0u || ft == 2u || ft == 3u || ft == 6u) && p[PAR_FILTER_FREQ_1 + i] < 18u)
            p[PAR_FILTER_FREQ_1 + i] = 18u;
        if (ld != 0u) {
            uint16_t par = (uint16_t)MOD_TARGETS[ld];
            if (par >= PAR_COARSE1 && par <= PAR_FINE6 && ((par - PAR_COARSE1) & 1u) == 0u && p[PAR_AMOUNT_LFO1 + i] > 36u)
                p[PAR_AMOUNT_LFO1 + i] = 36u;
            if (par >= PAR_VOL1 && par <= PAR_VOL6 && p[PAR_AMOUNT_LFO1 + i] > 44u)
                p[PAR_AMOUNT_LFO1 + i] = 44u;
            if (par >= PAR_FILTER_FREQ_1 && par <= PAR_FILTER_FREQ_6) {
                uint8_t fc = p[PAR_FILTER_FREQ_1 + i];
                uint8_t lim = (fc > 28u) ? (uint8_t)(fc - 20u) : 20u;
                if (lim > 48u) lim = 48u;
                if (p[PAR_AMOUNT_LFO1 + i] > lim) p[PAR_AMOUNT_LFO1 + i] = lim;
            }
        }
    }
    for (i = END_OF_SOUND_PARAMETERS; i < KIT_LEN; i++)
        if (p[i] > par_max_k(kit_par(i)))
            p[i] = (uint8_t)init_kit_k(kit_par(i));
}

static void kit_factory_values(uint32_t f, uint8_t *p)
{
    const uint8_t *s;
    uint32_t i, acc = 0, b = 0;
    if (f >= FACTORY_NKITS) f = 0;
    s = FACTORY_BITS[f];
    kit_init_values(p);
    for (i = 0; i < END_OF_SOUND_PARAMETERS && i < sizeof FK_W; i++) {
        uint32_t w = FK_W[i];
        while (b < w) {
            acc |= (uint32_t)*s++ << b;
            b += 8u;
        }
        p[i] = (uint8_t)(FK_LO[i] + (acc & ((1u << w) - 1u)));
        acc >>= w;
        b -= w;
    }
    kit_sanitize(p);
}

/* Copy parameters belonging to sub-voice (0..5) from unpacked KIT_LEN buffer */
static void copy_kit_sub(uint8_t *dst, const uint8_t *src_kit, uint32_t sub, int dst_is_kit)
{
    uint32_t i;
    for (i = 1u; i < KIT_LEN; i++) {
        uint32_t p = kit_par(i);
        int match = 0;
        if ((p == PAR_COARSE1 + 2u * sub) || (p == PAR_FINE1 + 2u * sub) ||
            (p == PAR_VELOA1 + 2u * sub) || (p == PAR_VELOD1 + 2u * sub) ||
            (p == PAR_FILTER_FREQ_1 + sub) || (p == PAR_RESO_1 + sub) ||
            (p == PAR_DRIVE1 + sub) || (p == PAR_FILTER_TYPE_1 + sub) ||
            (p == PAR_FILTER_DRIVE_1 + sub) || (p == PAR_SHAPE1 + sub) ||
            (p == PAR_VOICE_DECIMATION1 + sub) || (p == PAR_BITS1 + sub) ||
            (p == PAR_TILT1 + sub) || (p == PAR_CHOKE1 + sub) ||
            (p == PAR_VOL1 + sub) || (p == PAR_VOL_SLOPE1 + sub) ||
            (p == PAR_TRANS1_WAVE + sub) || (p == PAR_TRANS1_VOL + sub) || (p == PAR_TRANS1_FREQ + sub) ||
            (p == PAR_FREQ_LFO1 + sub) || (p == PAR_AMOUNT_LFO1 + sub) || (p == PAR_WAVE_LFO1 + sub) ||
            (p == PAR_TARGET_LFO1 + sub) || (p == PAR_LFOMODE1 + sub) || (p == PAR_RETRIGGER_LFO1 + sub) ||
            (p == PAR_SYNC_LFO1 + sub) || (p == PAR_OFFSET_LFO1 + sub) ||
            (p == PAR_VELO_MOD_AMT_1 + sub) || (p == PAR_VEL_DEST_1 + sub) ||
            (p == PAR_RND_PITCH1 + sub) || (p == PAR_RND_DECAY1 + sub) ||
            (p == PAR_RND_FILTER1 + sub) || (p == PAR_RND_PAN1 + sub) ||
            (p == PAR_XSRC1 + sub) || (p == PAR_XMODE1 + sub) || (p == PAR_XAMT1 + sub) ||
            (p == PAR_GATE1 + sub) || (p == PAR_PWM_1 + sub)) {
            match = 1;
        } else if (sub < 3u) {
            if (p == PAR_PAN1 + sub || p == PAR_OSC_WAVE_DRUM1 + sub || p == PAR_MOD_WAVE_DRUM1 + sub ||
                p == PAR_FMAMNT1 + 2u * sub || p == PAR_FM_FREQ1 + 2u * sub ||
                p == PAR_MODAMNT1 + sub || p == PAR_MOD_EG1 + sub || p == PAR_PITCH_SLOPE1 + sub ||
                p == PAR_MIX_MOD_1 + sub)
                match = 1;
        } else {
            if (p == PAR_PAN4 + (sub - 3u)) match = 1;
            if (sub == 3u && (p == PAR_OSC_WAVE_SNARE || p == PAR_NOISE_FREQ1 || p == PAR_MIX1 ||
                              p == PAR_MODAMNT4 || p == PAR_MOD_EG4 || p == PAR_PITCH_SLOPE4 || p == PAR_REPEAT4))
                match = 1;
            if (sub == 4u && (p == PAR_WAVE1_CYM || p == PAR_WAVE2_CYM || p == PAR_WAVE3_CYM ||
                              p == PAR_MOD_OSC_F1_CYM || p == PAR_MOD_OSC_F2_CYM ||
                              p == PAR_MOD_OSC_GAIN1_CYM || p == PAR_MOD_OSC_GAIN2_CYM || p == PAR_REPEAT5))
                match = 1;
            if (sub == 5u && (p == PAR_WAVE1_HH || p == PAR_WAVE2_HH || p == PAR_WAVE3_HH ||
                              p == PAR_MOD_OSC_F1 || p == PAR_MOD_OSC_F2 ||
                              p == PAR_MOD_OSC_GAIN1 || p == PAR_MOD_OSC_GAIN2 ||
                              p == PAR_VELOD6_OPEN || p == PAR_VELOD6_CLOSED))
                match = 1;
        }
        if (match) dst[dst_is_kit ? i : p] = src_kit[i];
    }
}

static void unpack_16pad_kit(uint32_t f, uint8_t *dst0, uint8_t *dst1, uint8_t *dst2, int is_par_layout)
{
    uint8_t k0[KIT_LEN], k1[KIT_LEN], k2[KIT_LEN];
    uint32_t i;
    kit_factory_values(f, k0);
    kit_factory_values((f + 1u) % FACTORY_NKITS, k1);
    kit_factory_values((f + 2u) % FACTORY_NKITS, k2);

    if (is_par_layout) {
        for (i = 0; i < KIT_LEN; i++) {
            uint32_t p = kit_par(i);
            dst0[p] = k0[i];
            dst1[p] = k0[i];
            dst2[p] = k1[i];
        }
        dst1[PAR_COARSE3] = (uint8_t)clamp32((int32_t)k0[PAR_COARSE3] + 7, 0, 127);
        dst2[PAR_VOICE_DECIMATION_ALL] = dst0[PAR_VOICE_DECIMATION_ALL];
        copy_kit_sub(dst1, k1, V_CYM, 0);
        copy_kit_sub(dst1, k2, V_SNARE, 0);
        for (i = 0u; i < 6u; i++) {
            uint8_t tgt = dst1[PAR_TARGET_LFO1 + i];
            uint8_t lo = MOD_TARGET_VOICE[i][0], hi = (uint8_t)(MOD_TARGET_VOICE[i][1] - 4u);
            if (tgt != 0u && (tgt < lo || tgt > hi)) {
                dst1[PAR_TARGET_LFO1 + i] = 0u;
                dst1[PAR_AMOUNT_LFO1 + i] = 0u;
            }
            dst1[PAR_VOICE_LFO1 + i] = (uint8_t)(i + 1u);
            if (i == V_CYM || i == V_SNARE) {
                dst1[PAR_XSRC1 + i] = 0u;
                dst1[PAR_XAMT1 + i] = 0u;
            }
        }
        if (dst0[PAR_CHOKE1 + 5u] == 0u && dst1[PAR_CHOKE1 + 5u] == 0u) {
            dst0[PAR_CHOKE1 + 5u] = 1u;
            dst1[PAR_CHOKE1 + 5u] = 1u;
        }
    } else {
        memcpy(dst0, k0, KIT_LEN);
        memcpy(dst1, k0, KIT_LEN);
        memcpy(dst2, k1, KIT_LEN);
        dst1[kit_idx(PAR_COARSE3)] = (uint8_t)clamp32((int32_t)k0[kit_idx(PAR_COARSE3)] + 7, 0, 127);
        dst2[kit_idx(PAR_VOICE_DECIMATION_ALL)] = dst0[kit_idx(PAR_VOICE_DECIMATION_ALL)];
        copy_kit_sub(dst1, k1, V_CYM, 1);
        copy_kit_sub(dst1, k2, V_SNARE, 1);
        for (i = 0u; i < 6u; i++) {
            uint8_t tgt = dst1[kit_idx(PAR_TARGET_LFO1 + i)];
            uint8_t lo = MOD_TARGET_VOICE[i][0], hi = (uint8_t)(MOD_TARGET_VOICE[i][1] - 4u);
            if (tgt != 0u && (tgt < lo || tgt > hi)) {
                dst1[kit_idx(PAR_TARGET_LFO1 + i)] = 0u;
                dst1[kit_idx(PAR_AMOUNT_LFO1 + i)] = 0u;
            }
            dst1[kit_idx(PAR_VOICE_LFO1 + i)] = (uint8_t)(i + 1u);
            if (i == V_CYM || i == V_SNARE) {
                dst1[kit_idx(PAR_XSRC1 + i)] = 0u;
                dst1[kit_idx(PAR_XAMT1 + i)] = 0u;
            }
        }
        {
            uint32_t ck = kit_idx(PAR_CHOKE1 + 5u);
            if (dst0[ck] == 0u && dst1[ck] == 0u) {
                dst0[ck] = 1u;
                dst1[ck] = 1u;
            }
        }
    }
}

static void lxr_load_kit_a(uint32_t f)
{
    uint32_t p;
    unpack_16pad_kit(f, bank_par[0], bank_par[1], bank_par[2], 1);
    for (p = 0u; p < NPAD; p++) {
        pad_vc[p].lfo.rnd = 32768;
        pad_vc[p].lfo.phase = 0x40000000u;
    }
    snd_refresh_all();
}

static void lxr_load_kit_b(uint32_t f)
{
    unpack_16pad_kit(f, bank_morph[0], bank_morph[1], bank_morph[2], 0);
    if (morph_amt) snd_refresh_all();
}

void lxr_init(void)
{
    uint32_t p, s;
    memset(pad_vc, 0, sizeof(pad_vc));
    memset(pad_decim, 0, sizeof(pad_decim));
    memset(pad_velo_mod, 0, sizeof(pad_velo_mod));
    memset(pad_lfo_mod, 0, sizeof(pad_lfo_mod));
    memset(pad_venv, 0, sizeof(pad_venv));
    memset(bank_par, 0, sizeof(bank_par));
    memset(bank_morph, 0, sizeof(bank_morph));
    memset(bank_mod_touched, 0, sizeof(bank_mod_touched));
    memset(slot_age, 0, sizeof(slot_age));
    memset(slot_trig, 0, sizeof(slot_trig));
    memset(slot_choke, 0, sizeof(slot_choke));
    memset(lxr_kacc, 0, sizeof(lxr_kacc));
    memset(lxr_kkey, 0, sizeof(lxr_kkey));

    pool_age = 0u;
    noise_rng = 0x9E3779B9u;
    hit_rng = 0x2545F491u;
    seq_bpm_x10 = 1200u;
    decim_all = 65536u;
    lxr_last_ms = 0u;
    lxr_has_tick = 0u;
    lxr_half_blk = 0u;

    for (s = 0; s < NVOICE; s++) slot_pad[s] = (uint8_t)s;

    for (p = 0; p < NPAD; p++) {
        lxr_voice_t *v = &pad_vc[p];
        uint32_t sub = PAD_SUB[p];
        uint32_t topo = PAD_TOPO[p];
        v->vol = 26214;
        v->osc.midi_freq = v->mod.midi_freq = v->mod2.midi_freq = (70u << 8) | 64u;
        v->osc.base_note = v->mod.base_note = v->mod2.base_note = SEQ_DEFAULT_NOTE;
        v->osc.wave = (uint8_t)(topo == TOPO_DRUM ? W_TRI + (sub % 3u) : W_TRI);
        v->mod.wave = (uint8_t)(topo >= TOPO_CYM ? W_SINE : topo == TOPO_SNARE ? W_NOISE : W_TRI);
        v->mod2.wave = W_NOISE;
        v->fm1 = v->fm2 = 16384;
        v->peg_amt = 32768;
        v->tr.inc = 1u << 20;
        v->tr.vol = 32767;
        v->vol_mod = 1;
        v->mix_oscs = 1;
        v->ftype = F_LP;
        v->aeg.atk = v->aeg.dec = 167772;
        v->peg.dec = 167772;
        v->pan = 63;
        v->tilt = 64;
        v->rp = 65536u;
        v->dec_base = v->aeg.dec;
        v->is_open = (p == 6u) ? 1u : 0u;
        v->flt.q = 58982;
        v->flt.drive = 1290;
        v->flt.fval = 0x4000;
        v->lfo.rate = 65536u;
        lfo_update_inc(&v->lfo);
        osc_recalc(&v->osc);
        osc_recalc(&v->mod);
        osc_recalc(&v->mod2);
        voice_pan_latch(v);
        pad_decim[p] = 65536u;
    }

    kit_a = 0u;   /* Badonka */
    kit_b = 1u;   /* Shortcir */
    lxr_cur_slot = 0u;
    morph_amt = 0u;
    lxr_nrpn_msb = 0u;
    lxr_nrpn_lsb = 0u;
    lxr_nrpn_armed = 0u;
    lxr_cc_all = 0u;
    lxr_load_kit_a(kit_a);
    lxr_load_kit_b(kit_b);
}

void lxr_load_kit(uint8_t idx)
{
    if (idx >= FACTORY_NKITS) idx = 0;
    kit_a = idx;
    lxr_cur_slot = idx;
    morph_amt = 0;
    lxr_load_kit_a(kit_a);
#ifndef HOST_TEST
    *((volatile uint8_t *)0x20046015u) = idx; /* O_S2_PRESET */
#endif
}

static uint32_t note_to_pad(uint8_t note)
{
    if (note >= 36u && note <= 51u) return (uint32_t)note - 36u;
    if (note == 35u) return 0u;
    return (uint32_t)(note - 36u) & 15u;
}

void lxr_note_event(uint8_t note, uint8_t vel)
{
    uint32_t pad = note_to_pad(note);
    lxr_voice_t *v = &pad_vc[pad];

    if (vel == 0u) {
        uint32_t s;
        v->aeg.hold = 0;
        if (v->aeg.state == EG_H) v->aeg.state = EG_D;
        for (s = 0; s < NVOICE; s++) {
            if (slot_pad[s] == pad) lxr_slot_dirty |= (uint8_t)(1u << s);
        }
        return;
    }

    /* Shift+pad drum mute: muted drums never start a new voice (existing
     * rings are silenced by the LV_VOL gate in lxr_fill_dsp_state). */
    if (lxr_mute_mask & (uint16_t)(1u << pad)) return;

    if (vel > 127u) vel = 127u;

    /* Choke any OTHER sounding slot with matching non-zero choke group */
    if (v->choke_grp) {
        uint32_t s;
        for (s = 0; s < NVOICE; s++) {
            uint32_t sp = slot_pad[s];
            if (sp != pad && pad_vc[sp].choke_grp == v->choke_grp && pad_vc[sp].aeg.state != EG_STOPPED) {
                slot_choke[s] = 1u;
                pad_vc[sp].choking = 1u;
                lxr_slot_dirty |= (uint8_t)(1u << s);
            }
        }
    }

    /* Universal 6-slot DSP voice allocation: reuse pad's slot -> stopped slot -> oldest active slot */
    int32_t chosen = -1;
    uint32_t s;
    for (s = 0; s < NVOICE; s++) {
        if (slot_pad[s] == pad) { chosen = (int32_t)s; break; }
    }
    if (chosen < 0) {
        uint32_t best_age = 0xFFFFFFFFu;
        for (s = 0; s < NVOICE; s++) {
            if (pad_vc[slot_pad[s]].aeg.state == EG_STOPPED && slot_age[s] <= best_age) {
                best_age = slot_age[s];
                chosen = (int32_t)s;
            }
        }
    }
    if (chosen < 0) {
        uint32_t best_age = 0xFFFFFFFFu;
        for (s = 0; s < NVOICE; s++) {
            uint32_t sp = slot_pad[s];
            if ((slot_choke[s] || pad_vc[sp].choking) && slot_age[s] <= best_age) {
                best_age = slot_age[s];
                chosen = (int32_t)s;
            }
        }
    }
    if (chosen < 0) {
        uint32_t best_score = 0xFFFFFFFFu;
        uint32_t best_age = 0xFFFFFFFFu;
        for (s = 0; s < NVOICE; s++) {
            uint32_t sp = slot_pad[s];
            const lxr_voice_t *sv = &pad_vc[sp];
            uint32_t aev = (sv->aeg.value > 0) ? (uint32_t)sv->aeg.value : 0u;
            if (sv->aeg.state == EG_A && aev < sv->aeg.atk)
                aev = (sv->aeg.atk > (uint32_t)EG_ONE) ? (uint32_t)EG_ONE : sv->aeg.atk;
            uint32_t svol = (sv->vol > 0) ? (uint32_t)sv->vol : 1u;
            uint32_t score = (uint32_t)(((uint64_t)aev * svol) >> 16);
            if ((sp == 0u || sp == 3u || sp == 8u || sp == 11u) && aev > (uint32_t)(EG_ONE >> 3)) {
                score = (score < 0x7FFFFFFFu) ? (score << 1) : 0xFFFFFFFFu;
            }
            if (score < best_score || (score == best_score && slot_age[s] <= best_age)) {
                best_score = score;
                best_age = slot_age[s];
                chosen = (int32_t)s;
            }
        }
    }
    s = (uint32_t)chosen;
    if (slot_pad[s] != pad) {
        uint32_t old_pad = slot_pad[s];
        pad_vc[old_pad].aeg.state = EG_STOPPED;
        pad_vc[old_pad].aeg.value = 0;
        pad_vc[old_pad].aeg.hold = 0;
        pad_vc[old_pad].choking = 0u;
    }
    slot_pad[s] = (uint8_t)pad;
    slot_age[s] = ++pool_age;
    slot_choke[s] = 0u;
    slot_trig[s] = (slot_trig[s] + 1u) & 0x7FFFFFu;
    if (slot_trig[s] == 0u) slot_trig[s] = 1u;
    lxr_slot_dirty |= (uint8_t)(1u << s);

    /* Retrigger pad voice state & LFOs */
    uint32_t sub = PAD_SUB[pad];
    uint32_t j;
    for (j = 0; j < NPAD; j++) {
        lfo_t *l = &pad_vc[j].lfo;
        uint32_t src = l->retrig ? l->retrig : (l->mode != LM_TRIG ? PAD_SUB[j] + 1u : 0u);
        if ((j == pad && src == sub + 1u) || (PAD_BANK[j] == PAD_BANK[pad] && src == sub + 1u))
            lfo_hit(l);
    }
    modnode_update_pad(pad, &pad_velo_mod[pad], (int32_t)(vel * 65536u / 127u));
    v->velo = (int32_t)(vel * 32768u / 127u);
    osc_base_note(&v->osc, SEQ_DEFAULT_NOTE);
    if (PAD_TOPO[pad] != TOPO_SNARE) {
        osc_base_note(&v->mod, SEQ_DEFAULT_NOTE);
        osc_base_note(&v->mod2, SEQ_DEFAULT_NOTE);
    }
    if (PAD_TOPO[pad] == TOPO_HAT) {
        v->aeg.dec = v->is_open ? v->dec_open : v->dec_closed;
    }
    v->rp = v->rnd[0] ? (uint32_t)exp2_q16(hit_rand() * v->rnd[0] * v->rnd[0] * 2 / 16129) : 65536u;
    if (v->rnd[1]) {
        uint32_t base = (PAD_TOPO[pad] == TOPO_HAT) ? v->aeg.dec : v->dec_base;
        int32_t y = hit_rand() * v->rnd[1] / 127 * 2;
        v->aeg.dec = (uint32_t)(((uint64_t)base * (uint32_t)exp2_q16(-y)) >> 16);
    } else if (PAD_TOPO[pad] != TOPO_HAT) {
        v->aeg.dec = v->dec_base;
    }
    v->rnd_f = v->rnd[2] ? hit_rand() * v->rnd[2] / 127 : 0;
    v->choking = 0u;
    slope_trigger(&v->aeg);
    v->aeg.hold = v->gate;
    voice_pan_latch(v);
}

/* ---- Synth 2 Knob Mapping (-2..+2 pages, 16 independent pads, Shift = Control-All) ---- */
static void lxr_param_for(int8_t page, uint32_t v, int is_open, uint32_t knob, uint32_t *out_p, uint32_t *out_max)
{
    static const uint8_t OSC_W[6] = {
        PAR_OSC_WAVE_DRUM1, PAR_OSC_WAVE_DRUM2, PAR_OSC_WAVE_DRUM3,
        PAR_OSC_WAVE_SNARE, PAR_WAVE1_CYM, PAR_WAVE1_HH
    };
    uint32_t p = 0, mx = 127;

    if (page >= 2) {
        switch (knob) {
        case 0: p = PAR_VOL1 + v; break;
        case 1: p = v < 3u ? PAR_PAN1 + v : PAR_PAN4 + v - 3u; break;
        case 2: p = PAR_VOICE_DECIMATION1 + v; break;
        case 3: p = PAR_BITS1 + v; mx = 15u; break;
        case 4: p = PAR_FILTER_TYPE_1 + v; mx = F_OFF - 1u; break;
        case 5: p = PAR_FILTER_DRIVE_1 + v; break;
        case 6: p = PAR_TILT1 + v; break;
        default: p = PAR_SHAPE1 + v; mx = NSHAPE - 1u; break;
        }
    } else if (page == 1) {
        switch (knob) {
        case 0: p = v <= 2u ? PAR_FM_FREQ1 + 2u * v : v == 3u ? PAR_NOISE_FREQ1 : v == 4u ? PAR_MOD_OSC_F1_CYM : PAR_MOD_OSC_F1; break;
        case 1: p = v <= 2u ? PAR_FMAMNT1 + 2u * v : v == 3u ? PAR_MIX1 : v == 4u ? PAR_MOD_OSC_GAIN1_CYM : PAR_MOD_OSC_GAIN1; break;
        case 2:
            if (v <= 2u) { p = PAR_MOD_WAVE_DRUM1 + v; mx = NWAVE - 1u; }
            else if (v == 3u) { p = PAR_REPEAT4; mx = 15u; }
            else if (v == 4u) p = PAR_MOD_OSC_F2_CYM;
            else p = PAR_MOD_OSC_F2;
            break;
        case 3: p = v <= 3u ? PAR_MOD_EG1 + v : v == 4u ? PAR_MOD_OSC_GAIN2_CYM : PAR_MOD_OSC_GAIN2; break;
        case 4:
            if (v <= 2u) { p = PAR_MIX_MOD_1 + v; mx = 1u; }
            else if (v == 3u) p = PAR_PITCH_SLOPE4;
            else if (v == 4u) { p = PAR_REPEAT5; mx = 15u; }
            else p = PAR_VELOD6_OPEN;
            break;
        case 5: p = PAR_TRANS1_WAVE + v; mx = LXR_TRANS_N + 1u; break;
        case 6: p = PAR_TRANS1_VOL + v; break;
        default: p = PAR_TRANS1_FREQ + v; break;
        }
    } else if (page == 0) {
        switch (knob) {
        case 0: p = PAR_COARSE1 + 2u * v; break;
        case 1: p = OSC_W[v]; mx = NWAVE - 1u; break;
        case 2: p = v < 5u ? PAR_VELOD1 + 2u * v : (is_open ? PAR_VELOD6_OPEN : PAR_VELOD6_CLOSED); break;
        case 3: p = PAR_VELOA1 + 2u * v; break;
        case 4: p = PAR_FILTER_FREQ_1 + v; break;
        case 5: p = PAR_RESO_1 + v; break;
        case 6: p = v <= 3u ? PAR_MODAMNT1 + v : v == 4u ? PAR_MOD_OSC_GAIN1_CYM : PAR_MOD_OSC_GAIN1; break;
        default: p = PAR_DRIVE1 + v; break;
        }
    } else if (page == -1) {
        switch (knob) {
        case 0: p = PAR_FREQ_LFO1 + v; break;
        case 1: p = PAR_AMOUNT_LFO1 + v; break;
        case 2: p = PAR_WAVE_LFO1 + v; mx = NLFO - 1u; break;
        case 3: p = PAR_TARGET_LFO1 + v; mx = MOD_TARGET_VOICE[v][1] - 4u; break;
        case 4: p = PAR_LFOMODE1 + v; mx = NLFOMODE - 1u; break;
        case 5: p = PAR_VELO_MOD_AMT_1 + v; break;
        case 6: p = PAR_VEL_DEST_1 + v; mx = MOD_TARGET_VOICE[v][1] - 4u; break;
        default: p = PAR_CHOKE1 + v; mx = 4u; break;
        }
    } else {
        switch (knob) {
        case 3: p = PAR_RND_PITCH1 + v; break;
        case 4: p = PAR_RND_FILTER1 + v; break;
        case 5: p = PAR_RND_DECAY1 + v; break;
        case 6: p = PAR_XAMT1 + v; break;
        default: p = PAR_VOICE_DECIMATION_ALL; break;
        }
    }
    *out_p = p;
    *out_max = mx;
}

static int32_t lxr_div_step(uint8_t knob, uint16_t key, int32_t delta, int32_t div)
{
    int32_t acc, steps;
    if (delta == 0) return 0;
    if (lxr_kkey[knob] != key) {
        lxr_kkey[knob] = key;
        lxr_kacc[knob] = 0;
    }
    acc = (int32_t)lxr_kacc[knob] + delta;
    steps = acc / div;
    acc -= steps * div;
    lxr_kacc[knob] = (int16_t)acc;
    return steps;
}

static uint8_t lxr_step_param_pad(uint32_t pad, uint32_t p, uint32_t mx, int32_t step)
{
    uint32_t b = (p == PAR_VOICE_DECIMATION_ALL) ? 0u : PAD_BANK[pad];
    uint32_t v = PAD_SUB[pad];
    int32_t val = bank_par[b][p];
    if (p == PAR_TARGET_LFO1 + v || p == PAR_VEL_DEST_1 + v) {
        int32_t lo = MOD_TARGET_VOICE[v][0], hi = MOD_TARGET_VOICE[v][1] - 4;
        int32_t s = step > 0 ? 1 : -1;
        int32_t n = step < 0 ? -step : step;
        while (n--) {
            if (val < lo || val > hi) val = s > 0 ? lo : 0;
            else {
                val += s;
                if (val < lo) val = 0;
                else if (val > hi) val = hi;
            }
        }
        if (p == PAR_TARGET_LFO1 + v) bank_par[b][PAR_VOICE_LFO1 + v] = (uint8_t)(v + 1u);
    } else {
        val = clamp32(val + step, 0, (int32_t)mx);
    }
    if (p == PAR_VOICE_DECIMATION_ALL) {
        bank_par[0][p] = bank_par[1][p] = bank_par[2][p] = (uint8_t)val;
        snd_refresh_bank(0u, p);
        return (uint8_t)val;
    }
    bank_par[b][p] = (uint8_t)val;
    if ((p == PAR_FILTER_FREQ_1 + v || p == PAR_RESO_1 + v) && (pad_vc[pad].ftype == F_OFF || pad_vc[pad].ftype == 0u)) {
        bank_par[b][PAR_FILTER_TYPE_1 + v] = 0u;
        snd_refresh_bank(b, PAR_FILTER_TYPE_1 + v);
    }
    if (p == PAR_XAMT1 + v && val > 0 && bank_par[b][PAR_XSRC1 + v] == 0) {
        bank_par[b][PAR_XSRC1 + v] = (v == 0u) ? 4u : 1u;
        snd_refresh_bank(b, PAR_XSRC1 + v);
    }
    snd_refresh_bank(b, p);
    return (uint8_t)val;
}

static uint8_t step_led_u8(uint32_t val, uint32_t max_val)
{
    static const uint8_t T4[4]   = { 0, 12, 44, 127 };
    static const uint8_t T5[5]   = { 0, 10, 28, 64, 127 };
    static const uint8_t T6[6]   = { 0, 8, 22, 46, 80, 127 };
    static const uint8_t T7[7]   = { 0, 7, 17, 32, 54, 86, 127 };
    static const uint8_t T8[8]   = { 0, 6, 14, 26, 42, 64, 92, 127 };
    static const uint8_t T9[9]   = { 0, 6, 12, 22, 34, 50, 72, 98, 127 };
    static const uint8_t T10[10] = { 0, 5, 11, 19, 29, 42, 58, 78, 101, 127 };
    static const uint8_t T14[14] = { 0, 3, 7, 12, 18, 26, 35, 46, 58, 72, 87, 102, 115, 127 };
    static const uint8_t T16[16] = { 0, 2, 5, 9, 14, 20, 27, 35, 44, 54, 65, 77, 90, 103, 115, 127 };
    if (val == 0u || max_val == 0u) return 0u;
    if (val >= max_val) return 127u;
    switch (max_val) {
    case 1u:  return 127u;
    case 3u:  return T4[val];
    case 4u:  return T5[val];
    case 5u:  return T6[val];
    case 6u:  return T7[val];
    case 7u:  return T8[val];
    case 8u:  return T9[val];
    case 9u:  return T10[val];
    case 13u: return T14[val];
    case 15u: return T16[val];
    default: {
        uint32_t br = ((val * val * 100u) / (max_val * max_val)) + ((val * 27u) / max_val);
        if (br < 1u) br = 1u;
        if (br > 127u) br = 127u;
        return (uint8_t)br;
    }
    }
}

uint8_t lxr_knob(int8_t page, uint8_t voice, uint8_t knob, int32_t delta, uint8_t shift)
{
    uint32_t pad = voice < NPAD ? voice : 0u;
    uint32_t b = PAD_BANK[pad];
    uint32_t v = PAD_SUB[pad];
    uint32_t p, mx, pi, m;
    int32_t val, step;
    uint16_t key;

    if (knob >= 8u) return 0;

    if (page <= -2 && knob < 3u) {
        if (knob == 0u) {
            if (delta != 0) {
                step = lxr_div_step(knob, 0xF00u, delta, 4);
                if (step != 0) {
                    val = clamp32((int32_t)kit_a + step, 0, (int32_t)FACTORY_NKITS - 1);
                    if ((uint32_t)val != kit_a || lxr_cur_slot != kit_a) {
                        kit_a = (uint8_t)val;
                        lxr_cur_slot = kit_a;
                        morph_amt = 0;
                        lxr_load_kit_a(kit_a);
#ifndef HOST_TEST
                        *((volatile uint8_t *)0x20046015u) = kit_a; /* O_S2_PRESET */
#endif
                    }
                }
            }
            return (uint8_t)((uint32_t)kit_a * 127u / (FACTORY_NKITS - 1u));
        }
        if (knob == 1u) {
            if (delta != 0) {
                step = lxr_div_step(knob, 0xF01u, delta, 4);
                if (step != 0) {
                    val = clamp32((int32_t)kit_b + step, 0, (int32_t)FACTORY_NKITS - 1);
                    if ((uint32_t)val != kit_b) {
                        kit_b = (uint8_t)val;
                        lxr_load_kit_b(kit_b);
                    }
                }
            }
            return (uint8_t)((uint32_t)kit_b * 127u / (FACTORY_NKITS - 1u));
        }
        val = (morph_amt + 1u) >> 1;
        if (delta != 0) {
            val = clamp32(val + delta, 0, 127);
            morph_amt = (uint8_t)(val >= 127 ? 255u : (uint32_t)val * 2u);
            snd_refresh_all();
        }
        return (uint8_t)val;
    }

    lxr_param_for(page, v, pad_vc[pad].is_open, knob, &p, &mx);
    if (mx == 0) mx = 1;
    key = (uint16_t)((pad << 10) | (p & 0x3FFu));

    if (delta != 0) {
        if (p == PAR_TARGET_LFO1 + v || p == PAR_VEL_DEST_1 + v) {
            step = lxr_div_step(knob, key, delta, 4);
        } else if (mx <= 15u) {
            step = lxr_div_step(knob, key, delta, 8);
        } else {
            step = delta;
        }
        if (step != 0) {
            if (shift && p != PAR_VOICE_DECIMATION_ALL) {
                /* Control-All across all 16 independent pads */
                for (pi = 0; pi < NPAD; pi++) {
                    uint32_t vp, vmx;
                    int32_t vstep;
                    lxr_param_for(page, PAD_SUB[pi], pad_vc[pi].is_open, knob, &vp, &vmx);
                    vstep = (vmx <= 15u && mx > 15u) ? (step > 0 ? 1 : -1) : step;
                    lxr_step_param_pad(pi, vp, vmx, vstep);
                }
            } else {
                lxr_step_param_pad(pad, p, mx, step);
            }
        }
    }

    if (p == PAR_TARGET_LFO1 + v || p == PAR_VEL_DEST_1 + v) {
        int32_t lo = MOD_TARGET_VOICE[v][0], hi = MOD_TARGET_VOICE[v][1] - 4;
        int32_t pv = (int32_t)bank_par[b][p];
        if (pv < lo || pv > hi || hi < lo) return 0;
        return step_led_u8((uint32_t)(pv - lo + 1), (uint32_t)(hi - lo + 1));
    }
    if (mx <= 15u) {
        return step_led_u8((uint32_t)bank_par[b][p], mx);
    }
    if (p == PAR_VOICE_DECIMATION_ALL) {
        m = (uint32_t)bank_par[0][p] * 127u / mx;
        return (uint8_t)(m > 127u ? 127u : m);
    }
    m = (uint32_t)bank_par[b][p] * 127u / mx;
    return (uint8_t)(m > 127u ? 127u : m);
}

/* ---- Native DSP56300 Mailbox Exporter (Core 0 X:$3501, X:$3520..$366F) ---- */
static uint32_t lxr_inc24(uint32_t note_inc, uint32_t rp)
{
    uint32_t inc = (uint32_t)(((uint64_t)note_inc * rp) >> 24);
    if (inc < 1u) inc = 1u;
    if (inc > 0x700000u) inc = 0x700000u;
    return inc;
}

static uint32_t lxr_has_mod_touched(void)
{
    uint32_t b, w;
    for (b = 0u; b < NBANK; b++) {
        for (w = 0u; w < PAR_WORDS; w++) {
            if (bank_mod_touched[b][w] != 0u) return 1u;
        }
    }
    return 0u;
}

static int8_t xmod_src_pad(uint32_t pad, uint32_t xsrc)
{
    int8_t sp;
    if (xsrc == 0u || xsrc > 6u) return -1;
    sp = BANK_SUB_TO_PAD[PAD_BANK[pad]][xsrc - 1u];
    if (sp < 0) sp = BANK_SUB_TO_PAD[0][xsrc - 1u];
    return sp;
}

uint32_t lxr_has_active_mod(void)
{
    uint32_t p;
    for (p = 0; p < NPAD; p++) {
        if (pad_vc[p].aeg.state != EG_STOPPED) return 1u;
    }
    return (lxr_slot_dirty || lxr_has_mod_touched()) ? 1u : 0u;
}

void lxr_fill_dsp_state(uint32_t *dst)
{
    uint32_t p, si, nblk = 0u, dt_ms = 1u;

#ifndef HOST_TEST
    uint32_t now_ms = *((volatile const uint32_t *)0x2000081Cu); /* HAL uwTick (1 ms) */
    if (now_ms != 0u) {
        if (!lxr_has_tick) {
            lxr_has_tick = 1u;
            lxr_last_ms = now_ms;
            dt_ms = 0u;
        } else {
            dt_ms = now_ms - lxr_last_ms;
            if (dt_ms > 0u) {
                lxr_last_ms = now_ms;
                if (dt_ms > 8u) dt_ms = 8u;
            }
        }
    }
#endif
    if (dt_ms > 0u) {
        uint32_t h = dt_ms * 3u + (uint32_t)lxr_half_blk;
        nblk = h >> 1;
        lxr_half_blk = (uint8_t)(h & 1u);
    }

    uint8_t need_lfo = 0u, need_xmod = 0u;
    uint32_t any_active_pad = 0u;
    uint8_t need_touched = (uint8_t)lxr_has_mod_touched();
    for (p = 0; p < NPAD; p++) {
        if (pad_vc[p].aeg.state == EG_STOPPED) continue;
        any_active_pad = 1u;
        if (pad_lfo_mod[p].dest && pad_lfo_mod[p].amount) need_lfo = 1u;
        if (pad_vc[p].xsrc && pad_vc[p].xamt) need_xmod = 1u;
    }

    while (nblk-- > 0u) {
        uint32_t any_active = 0u;
        for (p = 0; p < NPAD; p++) {
            if (pad_vc[p].aeg.state != EG_STOPPED) {
                if (pad_vc[p].choking) {
                    pad_vc[p].aeg.value = (pad_vc[p].aeg.value * 3) >> 3;
                    if (pad_vc[p].aeg.value <= 0x10000) {
                        pad_vc[p].aeg.value = 0;
                        pad_vc[p].aeg.state = EG_STOPPED;
                        pad_vc[p].choking = 0u;
                        pad_venv[p] = 0;
                        continue;
                    }
                }
                any_active = 1u;
                if (need_xmod) {
                    pad_venv[p] = slope_calc(&pad_vc[p].aeg) >> 9;
                } else {
                    slope_step_fast(&pad_vc[p].aeg);
                    pad_venv[p] = 0;
                }
            } else {
                pad_venv[p] = 0;
            }
        }
        if ((any_active && (need_lfo || need_xmod)) || need_touched) {
            modnodes_block();
            need_touched = 0u;
        }
    }
    if (need_touched && !any_active_pad) {
        modnodes_block();
    }
    if (need_xmod) {
        for (si = 0; si < NVOICE; si++) {
            uint32_t xp = slot_pad[si] & 15u;
            if (pad_vc[xp].xsrc && pad_vc[xp].xamt > 0)
                lxr_slot_dirty |= (uint8_t)(1u << si);
        }
    }

    dst[0] = 0x5FFFFFu; /* LXR_VOLUME (X:$3501), -25% vs stock 0x7FFFFF (0.75 * 0x7FFFFF) */
    for (si = 0; si < NVOICE; si++) {
        if (!(lxr_slot_dirty & (uint8_t)(1u << si))) continue;
        uint32_t pad = slot_pad[si] & 15u;
        uint32_t topo = PAD_TOPO[pad];
        const lxr_voice_t *v = &pad_vc[pad];
        uint32_t *vd = &dst[1u + 36u * si];
        uint32_t rp = v->rp ? v->rp : 65536u;
        int32_t fv = (int32_t)v->flt.fval + v->rnd_f;
        if (v->xsrc && v->xsrc != PAD_SUB[pad] + 1u && v->xmode == XM_FILTER && v->xamt > 0) {
            int8_t sp = xmod_src_pad(pad, v->xsrc);
            if (sp >= 0) fv += (int32_t)(((int64_t)v->xamt * pad_venv[(uint32_t)sp]) >> 14);
        }
        uint32_t fval = (uint32_t)clamp32(fv, 0, 65536);
        uint32_t d_rate = (uint32_t)(((uint64_t)pad_decim[pad] * decim_all) >> 16);
        uint32_t g_vol = v->vol_mod ? (((uint32_t)v->vol * (uint32_t)(v->velo ? v->velo : 32768)) >> 15) : (uint32_t)v->vol;
        uint32_t ph0_init = 0u;
        uint32_t pw;
        uint32_t atk_w, dec_w;

        if (v->xsrc && v->xsrc != PAD_SUB[pad] + 1u && v->xmode == XM_DUCK && v->xamt > 0) {
            int8_t sp = xmod_src_pad(pad, v->xsrc);
            if (sp >= 0) {
                uint32_t duck = (uint32_t)(((uint64_t)v->xamt * (uint32_t)pad_venv[(uint32_t)sp]) >> 14);
                if (duck > 65536u) duck = 65536u;
                g_vol = (uint32_t)(((uint64_t)g_vol * (65536u - duck)) >> 16);
            }
        } else if (v->xsrc && v->xsrc != PAD_SUB[pad] + 1u && v->xmode == XM_RING && v->xamt > 0) {
            int8_t sp = xmod_src_pad(pad, v->xsrc);
            if (sp >= 0) {
                uint32_t venv = (uint32_t)clamp32(pad_venv[(uint32_t)sp], 0, 32768);
                uint32_t xa = (uint32_t)clamp32(v->xamt, 0, 32768);
                uint32_t env_gain = 32768u - ((xa * (32768u - venv)) >> 15);
                g_vol = (uint32_t)(((uint64_t)g_vol * env_gain) >> 15);
            }
        }

        if (v->tr.wave == TR_OFFSET && v->osc.wave <= W_REC) {
            uint32_t ofs = 65536u - trans_offset(v);
            ph0_init = (uint32_t)(((uint64_t)ofs * (v->osc.wave == W_SINE ? 0x400000u : 0x3FC000u)) >> 16);
        }

        pw = 0x040000u + (uint32_t)clamp32((int32_t)v->pwm, 0, 65536) * 124u;
        if (pw > 0x7FFFFFu) pw = 0x7FFFFFu;

        atk_w = (v->aeg.atk >= EG_ONE) ? 0x7FFFFFu : (uint32_t)(v->aeg.atk >> 1);
        if (atk_w < 0x0300u) atk_w = 0x0300u;
        if (v->aeg.hold != 0u) {
            dec_w = 0u;
        } else {
            dec_w = (uint32_t)(v->aeg.dec >> 1);
            if (dec_w < 0x0100u) dec_w = 0x0100u;
            if (dec_w > 0x7FFFFFu) dec_w = 0x7FFFFFu;
        }

        vd[0]  = slot_trig[si];                                                     /* LV_TRIG (+0) */
        vd[1]  = (slot_choke[si] || v->choking) ? 1u : 0u;                          /* LV_CHOKE (+2) */
        vd[2]  = ((topo & 3u) << 8) | (v->osc.wave < NWAVE ? v->osc.wave : 0u);     /* LV_OSC_WAVE (+3) */
        vd[3]  = lxr_inc24(v->osc.note_inc, rp);                                    /* LV_OSC_INC (+4) */
        vd[4]  = v->mod.wave < NWAVE ? v->mod.wave : 0u;                            /* LV_MOD_WAVE (+5) */
        vd[5]  = lxr_inc24(v->mod.note_inc, rp);                                    /* LV_MOD_INC (+6) */
        vd[6]  = v->mod2.wave < NWAVE ? v->mod2.wave : 0u;                          /* LV_MOD2_WAVE (+7) */
        vd[7]  = lxr_inc24(v->mod2.note_inc, rp);                                   /* LV_MOD2_INC (+8) */
        vd[8]  = (uint32_t)clamp32(v->fm1 << 8, 0, 0x7FFFFF);                       /* LV_FM1 (+9) */
        vd[9]  = (uint32_t)clamp32(v->fm2 << 8, 0, 0x7FFFFF);                       /* LV_FM2 (+10) */
        vd[10] = (topo == TOPO_DRUM) ? (v->mix_oscs ? 1u : 0u)
                                     : (uint32_t)clamp32(v->mix << 8, 0, 0x7FFFFF); /* LV_MIX (+11) */
        vd[11] = pw;                                                                /* LV_PWM (+12) */
        vd[12] = (uint32_t)clamp32((int32_t)(v->peg.dec >> 1), 1, 0x7FFFFF);        /* LV_PEG_DEC (+13) */
        vd[13] = (uint32_t)clamp32(v->peg_amt << 2, 0, 0x7FFFFF);                   /* LV_PEG_AMT Q18 (+14) */
        vd[14] = (v->tr.wave == TR_SNAP)
               ? (uint32_t)clamp32((int32_t)(((uint64_t)v->tr.vol * 0x600000u) >> 15), 0, 0x600000)
               : 0u;                                                                /* LV_SNAP_AMT Q18 (+15) */
        vd[15] = (v->tr.wave == TR_SNAP)
               ? (uint32_t)clamp32((int32_t)((((uint64_t)13107u * v->tr.inc) >> 20) << 7), 1, 0x7FFFFF)
               : 0x200000u;                                                         /* LV_SNAP_DEC (+16) */
        if (v->tr.wave > TR_OFFSET) {
            static const uint8_t TR_DEC_MUL[12] = { 64, 48, 36, 28, 22, 16, 12, 9, 7, 5, 4, 3 };
            uint32_t wi = (uint32_t)(v->tr.wave - 2u);
            if (wi > 11u) wi = 11u;
            uint32_t tr_dec = (uint32_t)(((uint64_t)(v->tr.inc >> 2) * TR_DEC_MUL[wi]) >> 4);
            vd[16] = (uint32_t)clamp32(v->tr.vol << 8, 0, 0x7FFFFF);
            vd[17] = (uint32_t)clamp32((int32_t)tr_dec, 0x008000, 0x7FFFFF);
        } else {
            vd[16] = 0u;
            vd[17] = 0x040000u;
        }
        vd[18] = atk_w;                                                             /* LV_AEG_ATK (+19) */
        vd[19] = dec_w;                                                             /* LV_AEG_DEC (+20) */
        vd[20] = v->aeg_slope_q23;                                                  /* LV_AEG_SLOPE (+21) */
        {
            uint32_t ft = v->ftype;
            vd[21] = (ft >= 1u && ft <= 7u) ? ft : (ft == F_LP4) ? 7u : 0u; /* LV_FTYPE (+22) */
            vd[22] = (uint32_t)clamp32(lut1024_fg(fval) << 3, 1, 0x7FFFFF);            /* LV_FCUT g_q19 (+23) */
            vd[23] = (uint32_t)clamp32((65536 - v->flt.q) << 7, 0, 0x7E0000);               /* LV_FRESO (+24) */
            vd[24] = (uint32_t)clamp32((int32_t)(v->drive << 7), 0, 0x7FFFFF);              /* LV_DRIVE (+25) */
        }
        vd[25] = v->shape <= 8u ? (uint32_t)v->shape : 0u;                          /* LV_SHAPE (+26) */
        vd[26] = (uint32_t)clamp32((int32_t)(d_rate << 7), 0x010000, 0x7FFFFF);     /* LV_DECIM (+27) */
        vd[27] = v->bits ? (0xFFFFFFu & ~((1u << (v->bits + 2u)) - 1u)) : 0xFFFFFFu;/* LV_BITS (+28) */
        vd[28] = (uint32_t)(((int32_t)v->tilt - 64) * 0x018000) & 0xFFFFFFu;        /* LV_TILT (+29) */
        if (lxr_mute_mask & (uint16_t)(1u << pad)) g_vol = 0u;                      /* Shift+pad drum mute */
        vd[29] = (uint32_t)clamp32((int32_t)(g_vol << 8), 0, 0x7FFFFF);             /* LV_VOL (+30) */
        vd[30] = (uint32_t)clamp32((int32_t)v->pan_l << 9, 0, 0x7FFFFF);            /* LV_PAN_L (+31) */
        vd[31] = (uint32_t)clamp32((int32_t)v->pan_r << 9, 0, 0x7FFFFF);            /* LV_PAN_R (+32) */
        vd[32] = v->peg_slope_q23;                                                  /* LV_PEG_SLOPE (+33) */
        vd[33] = (uint32_t)v->aeg.repeat;                                           /* LV_AEG_REPEAT (+34) */
        vd[34] = (uint32_t)clamp32((int32_t)v->flt.drive << 8, 0x010000, 0x7FFFFF); /* LV_FDRIVE Q20 (+35) */
        vd[35] = ph0_init & 0xFFFFFFu;                                              /* LV_PH0_INIT (+36) */
    }
    lxr_slot_dirty = 0u;
}

/* ---- Incoming MIDI CC & Per-Pad NRPN Controller ---- */
static void lxr_set_param_pad(uint32_t pad, uint32_t p, uint32_t mx, uint8_t cc_val)
{
    uint32_t b = PAD_BANK[pad];
    uint32_t v = PAD_SUB[pad];
    uint32_t c7 = (uint32_t)(cc_val & 127u);
    int32_t val;

    if (p == PAR_TARGET_LFO1 + v || p == PAR_VEL_DEST_1 + v) {
        int32_t lo = MOD_TARGET_VOICE[v][0], hi = (int32_t)MOD_TARGET_VOICE[v][1] - 4;
        uint32_t n = (hi >= lo) ? (uint32_t)(hi - lo + 2) : 1u;
        uint32_t idx = (c7 * n) >> 7;
        val = (idx == 0u) ? 0 : clamp32(lo + (int32_t)idx - 1, lo, hi);
        if (p == PAR_TARGET_LFO1 + v) bank_par[b][PAR_VOICE_LFO1 + v] = (uint8_t)(v + 1u);
    } else if (mx >= 127u) {
        val = (int32_t)c7;
    } else {
        val = clamp32((int32_t)((c7 * (mx + 1u)) >> 7), 0, (int32_t)mx);
    }

    if (p == PAR_VOICE_DECIMATION_ALL) {
        bank_par[0][p] = bank_par[1][p] = bank_par[2][p] = (uint8_t)val;
        snd_refresh_bank(0u, p);
        return;
    }
    bank_par[b][p] = (uint8_t)val;
    if ((p == PAR_FILTER_FREQ_1 + v || p == PAR_RESO_1 + v) &&
        (pad_vc[pad].ftype == F_OFF || pad_vc[pad].ftype == 0u)) {
        bank_par[b][PAR_FILTER_TYPE_1 + v] = 0u;
        snd_refresh_bank(b, PAR_FILTER_TYPE_1 + v);
    }
    if (p == PAR_XAMT1 + v && val > 0 && bank_par[b][PAR_XSRC1 + v] == 0) {
        bank_par[b][PAR_XSRC1 + v] = (v == 0u) ? 4u : 1u;
        snd_refresh_bank(b, PAR_XSRC1 + v);
    }
    snd_refresh_bank(b, p);
}

static uint32_t lxr_apply_param_cc(uint32_t target_pad, int is_all, uint8_t cc, uint8_t val, int8_t cur_page)
{
    uint8_t v = val & 127u;
    int use_page = 0, use_extra = 0;
    int8_t pg = 0;
    uint32_t kb = 0u;
    uint32_t pi, start, end;

    if (cc == 15u) {
        uint8_t idx = (v < FACTORY_NKITS) ? v : (uint8_t)(FACTORY_NKITS - 1u);
        if (idx != kit_a || lxr_cur_slot != idx) {
            kit_a = idx;
            lxr_cur_slot = idx;
            morph_amt = 0u;
            lxr_load_kit_a(kit_a);
#ifndef HOST_TEST
            *((volatile uint8_t *)0x20046015u) = kit_a; /* O_S2_PRESET */
#endif
        }
        return 1u;
    }
    if (cc == 16u) {
        uint8_t idx = (v < FACTORY_NKITS) ? v : (uint8_t)(FACTORY_NKITS - 1u);
        if (idx != kit_b) {
            kit_b = idx;
            lxr_load_kit_b(kit_b);
        }
        return 1u;
    }
    if (cc == 17u) {
        morph_amt = (v >= 127u) ? 255u : (uint8_t)(v * 2u);
        snd_refresh_all();
        return 1u;
    }
    if (cc == 18u) {
        bank_par[0][PAR_VOICE_DECIMATION_ALL] = bank_par[1][PAR_VOICE_DECIMATION_ALL] = bank_par[2][PAR_VOICE_DECIMATION_ALL] = v;
        snd_refresh_bank(0u, PAR_VOICE_DECIMATION_ALL);
        return 1u;
    }

    if (cc >= 102u && cc <= 117u) {
        uint32_t dp = (uint32_t)(cc - 102u);
        lxr_set_param_pad(dp, PAR_VOL1 + PAD_SUB[dp], 127u, v);
        return 1u;
    }

    if (cc >= 80u && cc <= 87u) {
        uint32_t k = (uint32_t)(cc - 80u);
        if (cur_page <= -2) {
            if (k < 3u) return lxr_apply_param_cc(target_pad, is_all, (uint8_t)(15u + k), v, cur_page);
            if (k == 7u) return lxr_apply_param_cc(target_pad, is_all, 18u, v, cur_page);
        }
        use_page = 1;
        pg = cur_page;
        kb = k;
    } else if (cc >= 20u && cc <= 27u) {
        use_page = 1; pg = 0; kb = (uint32_t)(cc - 20u);
    } else if (cc >= 33u && cc <= 37u) {
        use_page = 1; pg = 1; kb = (uint32_t)(cc - 33u);
    } else if (cc >= 39u && cc <= 41u) {
        use_page = 1; pg = 1; kb = (uint32_t)(cc - 34u);
    } else if (cc >= 42u && cc <= 49u) {
        use_page = 1; pg = 2; kb = (uint32_t)(cc - 42u);
    } else if (cc >= 50u && cc <= 57u) {
        use_page = 1; pg = -1; kb = (uint32_t)(cc - 50u);
    } else if (cc >= 58u && cc <= 61u) {
        use_page = 1; pg = -2; kb = (uint32_t)(cc - 55u);
    } else if (cc == 74u) {
        use_page = 1; pg = 0; kb = 4u;
    } else if (cc == 71u) {
        use_page = 1; pg = 0; kb = 5u;
    } else if (cc == 73u) {
        use_page = 1; pg = 0; kb = 3u;
    } else if (cc == 75u) {
        use_page = 1; pg = 0; kb = 2u;
    } else if (cc == 10u) {
        use_page = 1; pg = 2; kb = 1u;
    } else if (cc == 7u) {
        use_page = 1; pg = 2; kb = 0u;
    } else if (cc == 62u || cc == 63u || (cc >= 65u && cc <= 69u)) {
        use_extra = 1;
    } else {
        return 0u;
    }

    start = is_all ? 0u : (target_pad & 15u);
    end = is_all ? NPAD : (start + 1u);
    for (pi = start; pi < end; pi++) {
        uint32_t sub = PAD_SUB[pi];
        uint32_t p = 0u, mx = 127u;
        if (use_page) {
            lxr_param_for(pg, sub, pad_vc[pi].is_open, kb, &p, &mx);
        } else if (use_extra) {
            switch (cc) {
            case 62u: p = PAR_PWM_1 + sub;       mx = 127u;        break;
            case 63u: p = PAR_VOL_SLOPE1 + sub;  mx = 127u;        break;
            case 65u: p = PAR_XSRC1 + sub;      mx = 6u;          break;
            case 66u: p = PAR_FINE1 + 2u * sub;  mx = 127u;        break;
            case 67u: p = PAR_XMODE1 + sub;     mx = NXMODE - 1u; break;
            case 68u: p = PAR_GATE1 + sub;      mx = 1u;          break;
            default:  p = PAR_RND_PAN1 + sub;   mx = 127u;        break;
            }
        }
        lxr_set_param_pad(pi, p, mx, v);
    }
    return 1u;
}

/* Incoming MIDI CC + Per-Pad NRPN handler for Synth 2 (LXR-02).
 * Returns: 0 = unhandled (let stock handle), 1 = handled & consume, 2 = handled & pass-through. */
uint32_t lxr_midi_cc(uint8_t cc, uint8_t val, int8_t cur_page, uint8_t cur_voice)
{
    uint8_t v = val & 127u;
    uint32_t i;

    if (cc == 14u) {
        if (v < NPAD) {
            lxr_cc_all = 0u;
#ifndef HOST_TEST
            *((volatile uint8_t *)0x20046008u) = v; /* RAM_STATE + O_S2_VOICE */
#endif
        } else {
            lxr_cc_all = 1u;
        }
        return 1u;
    }
    if (cc == 99u) {
        lxr_nrpn_msb = v;
        lxr_nrpn_armed = 1u;
        return 1u;
    }
    if (cc == 98u) {
        lxr_nrpn_lsb = v;
        lxr_nrpn_armed = 1u;
        return 1u;
    }
    if (cc == 38u) {
        return lxr_nrpn_armed ? 1u : 0u;
    }
    if (cc == 6u) {
        if (lxr_nrpn_armed && lxr_nrpn_msb <= 16u) {
            uint32_t tp = (lxr_nrpn_msb < 16u)
                        ? (uint32_t)lxr_nrpn_msb
                        : (cur_voice < NPAD ? (uint32_t)cur_voice : 0u);
            lxr_apply_param_cc(tp, (lxr_nrpn_msb == 16u), lxr_nrpn_lsb, v, cur_page);
            return 1u;
        }
        return 0u;
    }
    if (cc == 120u || cc == 123u) {
        for (i = 0u; i < NVOICE; i++) {
            slot_choke[i] = 1u;
        }
        for (i = 0u; i < NPAD; i++) {
            pad_vc[i].choking = 1u;
            pad_vc[i].aeg.hold = 0u;
            pad_vc[i].aeg.state = EG_STOPPED;
        }
        lxr_slot_dirty = 0x3Fu;
        return 2u;
    }

    return lxr_apply_param_cc((cur_voice < NPAD ? (uint32_t)cur_voice : 0u), (int)lxr_cc_all, cc, v, cur_page);
}

/* ---- Project Tail & Standalone SD Kit Serialization + Telemetry Getters/Setters ---- */

static int is_live_bank_par(uint32_t b, uint32_t p)
{
    if (!((p >= 1u && p < END_OF_SOUND_PARAMETERS) || (p >= PAR_BITS1 && p < NPAR)))
        return 0;
    if (p == PAR_NRPN_DATA_ENTRY_COARSE || p == PAR_NRPN_FINE || p == PAR_NRPN_COARSE || p == PAR_BANK_CHANGE)
        return 0;
    if (p >= PAR_VOICE_LFO1 && p <= PAR_VOICE_LFO6)
        return 0;
    if (p >= PAR_AUDIO_OUT1 && p <= PAR_AUDIO_OUT6)
        return 0;
    if (p >= PAR_UNUSED_1 && p <= PAR_UNUSED_7)
        return 0;
    if (p >= PAR_FX_TYPE && p < END_OF_SOUND_PARAMETERS)
        return 0;
    if (b != 0u && p == PAR_VOICE_DECIMATION_ALL)
        return 0;
    return 1;
}

uint8_t lxr_get_kit_idx(void)
{
    return lxr_cur_slot;
}

void lxr_set_kit_slot(uint8_t slot)
{
    if (slot < 160u) {
        lxr_cur_slot = slot;
#ifndef HOST_TEST
        *((volatile uint8_t *)0x20046015u) = slot;
#endif
    }
}

uint32_t lxr_serialize_project(uint8_t *dst, uint32_t max_len, uint8_t *scratch)
{
    uint32_t b, p, n = 0u, diffs = 0u, live_n = 0u;
    uint8_t (*base)[NPAR] = (uint8_t (*)[NPAR])scratch;
    if (max_len < 4u || !scratch) return 0u;
    unpack_16pad_kit(kit_a, base[0], base[1], base[2], 1);
    for (b = 0u; b < NBANK; b++) {
        for (p = 0u; p < NPAR; p++) {
            if (!is_live_bank_par(b, p)) continue;
            live_n++;
            if (bank_par[b][p] != base[b][p])
                diffs++;
        }
    }
    dst[1] = kit_a;
    dst[2] = kit_b;
    dst[3] = morph_amt;
    n = 4u;
    if (4u + diffs * 3u <= max_len) {
        dst[0] = (uint8_t)(lxr_cur_slot & 0x7Fu);
        for (b = 0u; b < NBANK; b++) {
            for (p = 0u; p < NPAR; p++) {
                uint8_t v = bank_par[b][p];
                if (!is_live_bank_par(b, p)) continue;
                if (v != base[b][p]) {
                    uint32_t flat = b * NPAR + p;
                    dst[n]      = (uint8_t)(flat & 0xFFu);
                    dst[n + 1u] = (uint8_t)((flat >> 8) & 0xFFu);
                    dst[n + 2u] = v;
                    n += 3u;
                }
            }
        }
        return n;
    }
    /* v2 lossless dense snapshot when sparse diffs > 312 (862 live bytes) */
    dst[0] = (uint8_t)((lxr_cur_slot & 0x7Fu) | 0x80u);
    for (b = 0u; b < NBANK; b++) {
        for (p = 0u; p < NPAR; p++) {
            if (!is_live_bank_par(b, p)) continue;
            if (n >= max_len) return n;
            dst[n++] = bank_par[b][p];
        }
    }
    (void)live_n;
    return n;
}

void lxr_deserialize_project(const uint8_t *src, uint32_t len)
{
    uint32_t i, pos;
    if (len < 4u) {
        lxr_load_kit(0u);
        lxr_cur_slot = 0u;
        return;
    }
    for (i = 0u; i < NVOICE; i++) slot_choke[i] = 1u;
    for (i = 0u; i < NPAD; i++) {
        pad_vc[i].aeg.state = EG_STOPPED;
        pad_vc[i].aeg.value = 0;
        pad_vc[i].aeg.hold = 0;
        pad_vc[i].choking = 0u;
    }
    memset(bank_mod_touched, 0, sizeof(bank_mod_touched));

    lxr_cur_slot = (uint8_t)(src[0] & 0x7Fu);
    kit_a = (src[1] < FACTORY_NKITS) ? src[1] : 0u;
    kit_b = (src[2] < FACTORY_NKITS) ? src[2] : 1u;
    morph_amt = src[3];

    unpack_16pad_kit(kit_a, bank_par[0], bank_par[1], bank_par[2], 1);
    for (i = 0u; i < NPAD; i++) {
        pad_vc[i].lfo.rnd = 32768;
        pad_vc[i].lfo.phase = 0x40000000u;
    }
    unpack_16pad_kit(kit_b, bank_morph[0], bank_morph[1], bank_morph[2], 0);

    if (src[0] & 0x80u) {
        uint32_t b, p;
        pos = 4u;
        for (b = 0u; b < NBANK; b++) {
            for (p = 0u; p < NPAR; p++) {
                if (!is_live_bank_par(b, p)) continue;
                if (pos < len)
                    bank_par[b][p] = src[pos++];
            }
        }
    } else {
        for (pos = 4u; pos + 3u <= len; pos += 3u) {
            uint32_t flat = (uint32_t)src[pos] | ((uint32_t)src[pos + 1u] << 8);
            uint32_t b = flat / NPAR;
            uint32_t p = flat - b * NPAR;
            if (b < NBANK && p < NPAR)
                bank_par[b][p] = src[pos + 2u];
        }
    }
    bank_par[1][PAR_VOICE_DECIMATION_ALL] = bank_par[2][PAR_VOICE_DECIMATION_ALL] = bank_par[0][PAR_VOICE_DECIMATION_ALL];
    snd_refresh_all();
    lxr_slot_dirty = 0x3Fu;
#ifndef HOST_TEST
    *((volatile uint8_t *)0x20046015u) = lxr_cur_slot; /* O_S2_PRESET */
#endif
}

uint32_t lxr_serialize_full_kit(uint8_t *dst)
{
    dst[0] = lxr_cur_slot;
    dst[1] = kit_a;
    dst[2] = kit_b;
    dst[3] = morph_amt;
    memcpy(dst + 4u, bank_par, sizeof(bank_par));
    return 4u + (uint32_t)sizeof(bank_par); /* 1192 B */
}

void lxr_deserialize_full_kit(const uint8_t *src, uint8_t slot)
{
    uint32_t i;
    for (i = 0u; i < NVOICE; i++) slot_choke[i] = 1u;
    for (i = 0u; i < NPAD; i++) {
        pad_vc[i].aeg.state = EG_STOPPED;
        pad_vc[i].aeg.value = 0;
        pad_vc[i].aeg.hold = 0;
        pad_vc[i].choking = 0u;
        pad_vc[i].lfo.rnd = 32768;
        pad_vc[i].lfo.phase = 0x40000000u;
    }
    memset(bank_mod_touched, 0, sizeof(bank_mod_touched));

    lxr_cur_slot = (slot < 160u) ? slot : 0u;
    kit_a = (src[1] < FACTORY_NKITS) ? src[1] : 0u;
    kit_b = (src[2] < FACTORY_NKITS) ? src[2] : 1u;
    morph_amt = src[3];
    unpack_16pad_kit(kit_b, bank_morph[0], bank_morph[1], bank_morph[2], 0);
    memcpy(bank_par, src + 4u, sizeof(bank_par));
    bank_par[1][PAR_VOICE_DECIMATION_ALL] = bank_par[2][PAR_VOICE_DECIMATION_ALL] = bank_par[0][PAR_VOICE_DECIMATION_ALL];
    snd_refresh_all();
    lxr_slot_dirty = 0x3Fu;
#ifndef HOST_TEST
    *((volatile uint8_t *)0x20046015u) = lxr_cur_slot; /* O_S2_PRESET */
#endif
}

uint8_t lxr_get_knob_raw(int8_t page, uint8_t voice, uint8_t knob)
{
    uint32_t pad = (voice < NPAD) ? voice : 0u;
    uint32_t b = PAD_BANK[pad];
    uint32_t v = PAD_SUB[pad];
    uint32_t p, mx;
    if (knob >= 8u) return 0u;
    if (page <= -2 && knob < 3u) {
        if (knob == 0u) return kit_a;
        if (knob == 1u) return kit_b;
        return (uint8_t)((morph_amt + 1u) >> 1);
    }
    lxr_param_for(page, v, pad_vc[pad].is_open, knob, &p, &mx);
    if (p == PAR_TARGET_LFO1 + v || p == PAR_VEL_DEST_1 + v) {
        int32_t lo = MOD_TARGET_VOICE[v][0], hi = (int32_t)MOD_TARGET_VOICE[v][1] - 4;
        int32_t pv = (int32_t)bank_par[b][p];
        if (pv < lo || pv > hi || hi < lo) return 0u;
        return (uint8_t)(pv - lo + 1);
    }
    if (p == PAR_VOICE_DECIMATION_ALL)
        return (uint8_t)(bank_par[0][p] & 127u);
    return (uint8_t)(bank_par[b][p] & 127u);
}

void lxr_set_knob_raw(int8_t page, uint8_t voice, uint8_t knob, uint8_t raw_val, uint8_t shift)
{
    uint32_t pad = (voice < NPAD) ? voice : 0u;
    uint32_t v7 = raw_val & 127u;
    uint32_t pi, start, end;
    uint32_t p, mx;
    if (knob >= 8u) return;
    if (page <= -2 && knob < 3u) {
        if (knob == 0u) {
            uint8_t idx = (v7 < FACTORY_NKITS) ? (uint8_t)v7 : (uint8_t)(FACTORY_NKITS - 1u);
            if (idx == kit_a && lxr_cur_slot == kit_a) return;
            kit_a = idx;
            lxr_cur_slot = idx;
            morph_amt = 0u;
            lxr_load_kit_a(kit_a);
#ifndef HOST_TEST
            *((volatile uint8_t *)0x20046015u) = kit_a;
#endif
            return;
        }
        if (knob == 1u) {
            uint8_t idx = (v7 < FACTORY_NKITS) ? (uint8_t)v7 : (uint8_t)(FACTORY_NKITS - 1u);
            if (idx == kit_b) return;
            kit_b = idx;
            lxr_load_kit_b(kit_b);
            return;
        }
        morph_amt = (v7 >= 127u) ? 255u : (uint8_t)(v7 * 2u);
        snd_refresh_all();
        return;
    }
    lxr_param_for(page, PAD_SUB[pad], pad_vc[pad].is_open, knob, &p, &mx);
    start = (shift && p != PAR_VOICE_DECIMATION_ALL) ? 0u : pad;
    end = (shift && p != PAR_VOICE_DECIMATION_ALL) ? NPAD : (pad + 1u);
    for (pi = start; pi < end; pi++) {
        uint32_t sub = PAD_SUB[pi];
        uint32_t pb = PAD_BANK[pi];
        uint32_t vp, vmx;
        uint32_t outv;
        lxr_param_for(page, sub, pad_vc[pi].is_open, knob, &vp, &vmx);
        if (vmx == 0u) vmx = 1u;
        if (vp == PAR_TARGET_LFO1 + sub || vp == PAR_VEL_DEST_1 + sub) {
            int32_t lo = MOD_TARGET_VOICE[sub][0], hi = (int32_t)MOD_TARGET_VOICE[sub][1] - 4;
            if (v7 == 0u || hi < lo) outv = 0u;
            else {
                int32_t tv = lo + (int32_t)v7 - 1;
                outv = (uint32_t)(tv > hi ? hi : tv);
            }
            if (vp == PAR_TARGET_LFO1 + sub) bank_par[pb][PAR_VOICE_LFO1 + sub] = (uint8_t)(sub + 1u);
        } else {
            outv = (v7 <= vmx) ? v7 : vmx;
        }
        if (vp == PAR_VOICE_DECIMATION_ALL) {
            bank_par[0][vp] = bank_par[1][vp] = bank_par[2][vp] = (uint8_t)outv;
            snd_refresh_bank(0u, vp);
            break;
        }
        bank_par[pb][vp] = (uint8_t)outv;
        if ((vp == PAR_FILTER_FREQ_1 + sub || vp == PAR_RESO_1 + sub) &&
            (pad_vc[pi].ftype == F_OFF || pad_vc[pi].ftype == 0u)) {
            bank_par[pb][PAR_FILTER_TYPE_1 + sub] = 0u;
            snd_refresh_bank(pb, PAR_FILTER_TYPE_1 + sub);
        }
        if (vp == PAR_XAMT1 + sub && outv > 0u && bank_par[pb][PAR_XSRC1 + sub] == 0u) {
            bank_par[pb][PAR_XSRC1 + sub] = (sub == 0u) ? 4u : 1u;
            snd_refresh_bank(pb, PAR_XSRC1 + sub);
        }
        snd_refresh_bank(pb, vp);
    }
}
