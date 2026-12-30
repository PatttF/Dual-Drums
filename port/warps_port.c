/* Mutable Instruments Warps (Parasites Firmware) ARM Controller (Core 1).
 * 4-voice polyphony (+ Mono/Legato/Unison4), HAL 1ms LFO tick, 4 knob pages,
 * 96 presets, 10-source External Audio Input Matrix, full MIDI CC support.
 */
#include <stdint.h>
#include "warps_data.h"

#define NV             4u
#define W_MAGIC_VAL    0x55AA55u
#define HAL_TICK_PTR   ((volatile const uint32_t *)0x2000081Cu)

/* Hardware RAM_STATE mirror addresses (synced with dual_drum.py) */
#define S1_PRESET_REG  (*(volatile uint8_t *)0x20046014u)
#define S1_EXTSRC_REG  (*(volatile uint8_t *)0x20046024u)
#define S1_EXTMODE_REG (*(volatile uint8_t *)0x20046025u)

/* All mutable globals MUST live in .bss (zero-initialized -> .data == 0) */
static warps_preset_t wp;
static uint8_t cur_preset;
static uint8_t osc1_drv;       /* 0..127 -> Q20 1.0x..4.0x pre-drive (Shift+K3) */
static uint8_t mod_wheel;
static uint8_t sustain_pedal;
static uint8_t mixer_muted;
static int16_t pitch_bend;     /* signed [-8192..+8191] */
static uint8_t pb_range;       /* semitones (default 2) */

typedef struct {
    uint8_t note;
    uint8_t vel;
    uint8_t gate;
    uint8_t held_pedal;
    uint32_t trig;
    uint32_t age;
    uint32_t inc;
    uint32_t vel_q23;
    uint32_t key_semi;
} warps_voice_t;

static warps_voice_t voices[NV];
static uint32_t note_seq;
static uint8_t legato_stack[16];
static uint8_t legato_n;

static uint32_t lfo_phase;
static uint32_t lfo_rng;
static int32_t  lfo_sh;
static uint32_t last_ms;
static uint8_t  has_tick;
static uint8_t  half_blk;
static int16_t  warps_kacc[8];

/* Backwards-compatible algo encoding:
 *   raw & 1 == 0 -> legacy Warps ALGO 0..7   ((alg << 4) + 8)
 *   raw & 1 == 1 -> Plaits/Braids ALGO 8..13 (((alg - 8) << 4) + 1) */
static inline uint8_t warps_decode_algo(uint8_t raw)
{
    uint8_t a = (uint8_t)((raw >> 4) & 7u);
    if (raw & 1u) {
        a = (uint8_t)(a + 8u);
        if (a >= WARPS_NALGOS) a = WARPS_NALGOS - 1u;
    }
    return a;
}

static inline uint8_t warps_encode_algo(uint8_t alg)
{
    if (alg >= WARPS_NALGOS) alg = WARPS_NALGOS - 1u;
    return (alg < 8u) ? (uint8_t)((alg << 4) + 8u) : (uint8_t)(((alg - 8u) << 4) + 1u);
}

/* Cap heavy Vocoder (ALGO 3) and multi-oscillator Plaits/Braids engines (Swarm, Chord, Harmonic, CZ/PD, Metallic)
 * to 3 voices so worst-case Warps + 6-voice LXR-02 stays safely inside Core 0 DMA budget. */
static void retune_active_voices(void);

static inline uint32_t warps_max_voices(void)
{
    uint8_t alg = warps_decode_algo(wp.algo);
    return (alg == 3u || (alg >= 8u && alg != 9u)) ? 3u : NV;
}

static inline void warps_trim_voices(void)
{
    uint32_t i, mv = warps_max_voices();
    for (i = mv; i < NV; i++) {
        voices[i].gate = 0u;
        voices[i].held_pedal = 0u;
    }
    retune_active_voices();
}
static uint16_t warps_kkey[8];

void warps_note_off(uint8_t note);

static inline uint32_t mask24(int32_t v) { return (uint32_t)v & 0xFFFFFFu; }

static inline uint32_t warps_u24(const uint8_t *p, uint32_t i)
{
    p += i * 3u;
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
}

static inline int32_t warps_sine_i32(uint32_t i)
{
    i &= 255u;
    if (i < 64u)  return (int32_t)WARPS_SINE_Q[i];
    if (i < 128u) return (int32_t)WARPS_SINE_Q[128u - i];
    if (i < 192u) return -(int32_t)WARPS_SINE_Q[i - 128u];
    return -(int32_t)WARPS_SINE_Q[256u - i];
}

static uint32_t note_to_inc(int32_t semi_q16)
{
    if (semi_q16 < 0) semi_q16 = 0;
    if (semi_q16 > (127 << 16)) semi_q16 = (127 << 16);
    uint32_t note = (uint32_t)(semi_q16 >> 16);
    uint32_t frac = (uint32_t)(semi_q16 & 0xFFFFu);
    uint32_t oct = note / 12u;
    uint32_t semi = note % 12u;
    uint64_t base = WARPS_INC_C9[semi];
    uint64_t next = (semi == 11u) ? ((uint64_t)WARPS_INC_C9[0] << 1) : (uint64_t)WARPS_INC_C9[semi + 1u];
    uint64_t inc = base + (((next - base) * frac) >> 16);
    if (oct <= 9u) {
        inc >>= (8u + (9u - oct));
    } else {
        uint32_t up = oct - 9u;
        inc >>= (up < 8u ? (8u - up) : 1u);
    }
    if (inc < 1u) inc = 1u;
    if (inc > 0x700000u) inc = 0x700000u;
    return (uint32_t)inc;
}

static void voice_trigger(uint32_t vi, uint8_t note, uint8_t vel, uint8_t retrigger, int32_t detune_q16)
{
    warps_voice_t *v = &voices[vi];
    int32_t semi_q16 = ((int32_t)note << 16) + ((int32_t)pitch_bend * (int32_t)pb_range * 8) + detune_q16;
    uint32_t fine_idx = ((uint32_t)wp.fine << 1);
    int32_t det_fine = ((int32_t)fine_idx - 128) * 512;
    v->inc = note_to_inc(semi_q16 + det_fine);
    uint32_t vs = wp.vel_sens;
    uint32_t flat = 127u - vs;
    uint32_t veff = (flat + ((vs * (uint32_t)vel) / 127u));
    if (veff < 1u) veff = 1u;
    if (veff > 127u) veff = 127u;
    v->vel_q23 = (veff * 0x400000u) / 127u;
    v->key_semi = ((uint32_t)note << 15);
    v->note = note;
    v->vel = vel;
    v->gate = 1u;
    v->held_pedal = 0u;
    v->age = ++note_seq;
    if (retrigger) v->trig++;
}

static void retune_active_voices(void)
{
    uint32_t i;
    uint32_t vmode = wp.vmode & 3u;
    uint32_t mv = warps_max_voices();
    int32_t detune = 0;
    static const int8_t US4[4] = { -3, -1, 1, 3 };
    static const int8_t US3[3] = { -2, 0, 2 };
    uint32_t fine_off = ((uint32_t)wp.fine << 1);
    int32_t det_fine = ((int32_t)fine_off - 128) * 512;
    int32_t pb_q16 = ((int32_t)pitch_bend * (int32_t)pb_range * 8);
    for (i = 0u; i < NV; i++) {
        if (voices[i].note == 0u && !voices[i].gate) continue;
        if (vmode == 3u) {
            int32_t spread = ((int32_t)wp.fb_width + 8) * 64;
            detune = ((mv == 3u) ? (i < 3u ? (int32_t)US3[i] : 0) : (int32_t)US4[i]) * spread;
        }
        voices[i].inc = note_to_inc(((int32_t)voices[i].note << 16) + pb_q16 + detune + det_fine);
    }
}

static void leg_push(uint8_t note)
{
    uint32_t i, j;
    for (i = 0u; i < legato_n; i++) {
        if (legato_stack[i] == note) {
            for (j = i; j + 1u < legato_n; j++) legato_stack[j] = legato_stack[j + 1u];
            legato_n--;
            break;
        }
    }
    if (legato_n >= 16u) {
        for (j = 0u; j < 15u; j++) legato_stack[j] = legato_stack[j + 1u];
        legato_n = 15u;
    }
    legato_stack[legato_n++] = note;
}

static uint8_t leg_pop(uint8_t note)
{
    uint32_t i, j;
    for (i = 0u; i < legato_n; i++) {
        if (legato_stack[i] == note) {
            for (j = i; j + 1u < legato_n; j++) legato_stack[j] = legato_stack[j + 1u];
            legato_n--;
            break;
        }
    }
    return legato_n ? legato_stack[legato_n - 1u] : 0xFFu;
}

static void sync_ext_regs(void)
{
#ifndef HOST_TEST
    S1_EXTSRC_REG = wp.ext_src;
    S1_EXTMODE_REG = (uint8_t)((wp.ext_role & 1u) | ((wp.ext_gate & 1u) << 1));
#endif
}

static void reset_voice_stack_on_mode(uint32_t new_vmode)
{
    uint32_t i;
    (void)new_vmode;
    legato_n = 0u;
    for (i = 0u; i < NV; i++) {
        voices[i].gate = 0u;
        voices[i].held_pedal = 0u;
    }
}

void warps_load_preset(uint32_t idx)
{
    if (idx < WARPS_NPRESETS) {
        wp = WARPS_PRESETS[idx];
        cur_preset = (uint8_t)idx;
        osc1_drv = (uint8_t)(16u + (wp.shape1 >> 3));
        reset_voice_stack_on_mode(wp.vmode);
        warps_trim_voices();
#ifndef HOST_TEST
        S1_PRESET_REG = (uint8_t)idx;
#endif
        sync_ext_regs();
    }
}

void warps_get_state(uint8_t *out52)
{
    uint32_t i;
    out52[0] = cur_preset;
    for (i = 1u; i < 13u; i++)
        out52[i] = 0u;
    for (i = 0u; i < (uint32_t)sizeof(wp); i++)
        out52[13u + i] = ((const uint8_t *)&wp)[i];
    out52[47] = 0u;
    out52[48] = 0u;
    out52[49] = osc1_drv;
    out52[50] = pb_range;
    out52[51] = 0u;
}

void warps_set_state(const uint8_t *in52)
{
    uint32_t i;
    cur_preset = (in52[0] < 160u) ? in52[0] : 0u;
    for (i = 0u; i < (uint32_t)sizeof(wp); i++)
        ((uint8_t *)&wp)[i] = in52[13u + i] & 127u;
    wp.ftype &= 3u;
    wp.lfo_wave &= 3u;
    wp.vmode &= 3u;
    if (wp.ext_src >= WARPS_NSRC) wp.ext_src = 0u;
    wp.ext_role &= 1u;
    wp.ext_gate &= 1u;
    if ((uint8_t)(wp.ratio >> 3) > 15u) wp.ratio = (uint8_t)(15u << 3);
    osc1_drv = in52[49] & 127u;
    {
        uint8_t pbr = in52[50] & 127u;
        pb_range = (pbr < 1u) ? 2u : (pbr > 24u ? 24u : pbr);
    }
    reset_voice_stack_on_mode(wp.vmode);
    warps_trim_voices();
#ifndef HOST_TEST
    S1_PRESET_REG = cur_preset;
#endif
    sync_ext_regs();
}

void warps_set_preset_idx(uint8_t idx)
{
    if (idx < 160u) {
        cur_preset = idx;
#ifndef HOST_TEST
        S1_PRESET_REG = idx;
#endif
    }
}

void warps_reset_perf_state(void)
{
    mod_wheel = 0u;
    sustain_pedal = 0u;
    pitch_bend = 0;
}

uint8_t warps_get_preset_idx(void) { return cur_preset; }
uint8_t warps_get_ext_src(void)    { return (wp.ext_src < WARPS_NSRC) ? wp.ext_src : 0u; }
uint8_t warps_get_ext_mode(void)   { return (uint8_t)((wp.ext_role & 1u) | ((wp.ext_gate & 1u) << 1)); }

uint32_t warps_lut_sine_q23(uint32_t i) { return (uint32_t)(warps_sine_i32(i) & 0xFFFFFF); }
uint32_t warps_lut_tanh_q23(uint32_t i) { return warps_u24(WARPS_TANH_24, i < 257u ? i : 256u); }
uint32_t warps_lut_svf_g_q19(uint32_t i)
{
    if (i >= 137u) i = 136u;
    return i < WARPS_SVF_G_LO_LEN ? (uint32_t)WARPS_SVF_G_LO[i] : WARPS_SVF_G_HI[i - WARPS_SVF_G_LO_LEN];
}

void warps_init(void)
{
    uint32_t i;
    osc1_drv = 16u;
    pb_range = 2u;
    lfo_rng = 0x13579Bu;
    mod_wheel = 0u;
    sustain_pedal = 0u;
    pitch_bend = 0;
    note_seq = 0u;
    legato_n = 0u;
    lfo_phase = 0u;
    lfo_sh = 0;
    last_ms = 0u;
    has_tick = 0u;
    half_blk = 0u;
    for (i = 0u; i < 8u; i++) {
        warps_kacc[i] = 0;
        warps_kkey[i] = 0u;
    }
    for (i = 0u; i < NV; i++) {
        voices[i].note = 0u;
        voices[i].vel = 0u;
        voices[i].gate = 0u;
        voices[i].held_pedal = 0u;
        voices[i].trig = 0u;
        voices[i].age = 0u;
        voices[i].inc = note_to_inc(60 << 16);
        voices[i].vel_q23 = 0u;
        voices[i].key_semi = (60u << 15);
    }
    warps_load_preset(0u);
}

void warps_note_on(uint8_t note, uint8_t vel)
{
    uint32_t i;
    uint32_t vmode = wp.vmode & 3u;
    if (vel == 0u) {
        warps_note_off(note);
        return;
    }
    if (vmode == 3u) {
        static const int8_t US4[4] = { -3, -1, 1, 3 };
        static const int8_t US3[3] = { -2, 0, 2 };
        uint32_t mv = warps_max_voices();
        int32_t spread = ((int32_t)wp.fb_width + 8) * 64;
        uint8_t re = (legato_n == 0u) ? 1u : 0u;
        leg_push(note);
        for (i = 0u; i < mv; i++) {
            int32_t det = (mv == 3u) ? (int32_t)US3[i] : (int32_t)US4[i];
            voice_trigger(i, note, vel, re, det * spread);
            voices[i].vel_q23 = (voices[i].vel_q23 * 9u) >> 4;
        }
        for (i = mv; i < NV; i++) {
            voices[i].gate = 0u;
            voices[i].held_pedal = 0u;
        }
        return;
    }
    if (vmode == 1u || vmode == 2u) {
        uint8_t re = (vmode == 1u || legato_n == 0u) ? 1u : 0u;
        leg_push(note);
        voice_trigger(0u, note, vel, re, 0);
        voices[0].vel_q23 = (voices[0].vel_q23 * 3u) >> 1;
        if (voices[0].vel_q23 > 0x7FFFFFu) voices[0].vel_q23 = 0x7FFFFFu;
        for (i = 1u; i < NV; i++) {
            voices[i].gate = 0u;
            voices[i].held_pedal = 0u;
        }
        return;
    }
    uint32_t mv = warps_max_voices();
    uint32_t pick = 0u;
    uint32_t best_score = 0xFFFFFFFFu;
    for (i = mv; i < NV; i++) {
        voices[i].gate = 0u;
        voices[i].held_pedal = 0u;
    }
    for (i = 0u; i < mv; i++) {
        if (voices[i].note == note && voices[i].gate) {
            voice_trigger(i, note, vel, 1u, 0);
            return;
        }
        uint32_t score = (voices[i].gate ? 0x80000000u : 0u) | (voices[i].age & 0x7FFFFFFFu);
        if (!voices[i].gate && voices[i].vel_q23 == 0u) score = 0u;
        if (score < best_score) {
            best_score = score;
            pick = i;
        }
    }
    voice_trigger(pick, note, vel, 1u, 0);
}

void warps_note_off(uint8_t note)
{
    uint32_t i;
    uint32_t vmode = wp.vmode & 3u;
    if (vmode >= 1u && vmode <= 3u) {
        uint8_t was_top = (voices[0].note == note && voices[0].gate) ? 1u : 0u;
        uint8_t prev = leg_pop(note);
        if (prev != 0xFFu) {
            if (!was_top) return;
            if (vmode == 3u) {
                static const int8_t US4[4] = { -3, -1, 1, 3 };
                static const int8_t US3[3] = { -2, 0, 2 };
                uint32_t mv = warps_max_voices();
                int32_t spread = ((int32_t)wp.fb_width + 8) * 64;
                for (i = 0u; i < mv; i++) {
                    int32_t det = (mv == 3u) ? (int32_t)US3[i] : (int32_t)US4[i];
                    voice_trigger(i, prev, voices[0].vel, 0u, det * spread);
                    voices[i].vel_q23 = (voices[i].vel_q23 * 9u) >> 4;
                }
                for (i = mv; i < NV; i++) {
                    voices[i].gate = 0u;
                    voices[i].held_pedal = 0u;
                }
            } else {
                voice_trigger(0u, prev, voices[0].vel, 0u, 0);
                voices[0].vel_q23 = (voices[0].vel_q23 * 3u) >> 1;
                if (voices[0].vel_q23 > 0x7FFFFFu) voices[0].vel_q23 = 0x7FFFFFu;
            }
            return;
        }
    }
    for (i = 0u; i < NV; i++) {
        if (voices[i].note == note && voices[i].gate) {
            if (sustain_pedal) {
                voices[i].held_pedal = 1u;
            } else {
                voices[i].gate = 0u;
                voices[i].held_pedal = 0u;
            }
        }
    }
}

static uint8_t step_u8(uint8_t cur, int32_t delta, uint8_t mx)
{
    int32_t v = (int32_t)cur + delta;
    if (v < 0) v = 0;
    if (v > (int32_t)mx) v = (int32_t)mx;
    return (uint8_t)v;
}

static int32_t warps_div_step(uint8_t knob, uint16_t key, int32_t delta, int32_t div)
{
    int32_t acc, steps;
    if (delta == 0) return 0;
    if (warps_kkey[knob] != key) {
        warps_kkey[knob] = key;
        warps_kacc[knob] = 0;
    }
    acc = (int32_t)warps_kacc[knob] + delta;
    steps = acc / div;
    acc -= steps * div;
    warps_kacc[knob] = (int16_t)acc;
    return steps;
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

uint8_t warps_knob(int8_t page, uint8_t knob, int32_t delta, uint8_t shift)
{
    int32_t step = delta * (shift ? 4 : 2);
    if (knob >= 8u) return 0u;

    if (page == 0) {
        switch (knob) {
        case 0u:
            if (shift) {
                if (delta) osc1_drv = step_u8(osc1_drv, delta * 3, 127u);
                return osc1_drv;
            }
            if (delta) wp.shape1 = step_u8(wp.shape1, step, 127u);
            return wp.shape1;
        case 1u:
            if (shift) {
                if (delta) wp.bias = step_u8(wp.bias, delta * 2, 127u);
                return wp.bias;
            } else {
                uint8_t alg = warps_decode_algo(wp.algo);
                int32_t st = warps_div_step(1u, 0x0021u, delta, 5);
                if (st != 0) {
                    int32_t na = (int32_t)alg + st;
                    if (na < 0) na = 0;
                    if (na >= (int32_t)WARPS_NALGOS) na = (int32_t)WARPS_NALGOS - 1;
                    alg = (uint8_t)na;
                    wp.algo = warps_encode_algo(alg);
                    warps_trim_voices();
                }
                return step_led_u8(alg, WARPS_NALGOS - 1u);
            }
        case 2u: if (delta) wp.decay   = step_u8(wp.decay, step, 127u);   return wp.decay;
        case 3u: if (delta) wp.env_mod = step_u8(wp.env_mod, step, 127u); return wp.env_mod;
        case 4u:
            if (shift) {
                int32_t st = warps_div_step(4u, 0x0024u, delta, 6);
                if (st != 0) wp.ftype = step_u8(wp.ftype, st, 3u);
                return step_led_u8(wp.ftype & 3u, 3u);
            }
            if (delta) wp.cutoff = step_u8(wp.cutoff, step, 127u);
            return wp.cutoff;
        case 5u:
            if (shift) {
                if (delta) wp.keytrk = step_u8(wp.keytrk, delta * 2, 127u);
                return wp.keytrk;
            }
            if (delta) wp.reso = step_u8(wp.reso, step, 127u);
            return wp.reso;
        case 6u:
            if (shift) {
                if (delta) wp.sub_noise = step_u8(wp.sub_noise, delta * 2, 127u);
                return wp.sub_noise;
            }
            if (delta) wp.osc2_mix = step_u8(wp.osc2_mix, step, 127u);
            return wp.osc2_mix;
        case 7u: if (delta) wp.timbre = step_u8(wp.timbre, step, 127u);  return wp.timbre;
        }
    } else if (page == 1) {
        switch (knob) {
        case 0u: {
            uint8_t ridx = (uint8_t)(wp.ratio >> 3);
            int32_t st = warps_div_step(0u, 0x0030u, delta, 6);
            if (ridx > 15u) ridx = 15u;
            if (st != 0) {
                ridx = step_u8(ridx, st, 15u);
                wp.ratio = (uint8_t)(ridx << 3);
            }
            return step_led_u8(ridx, 15u);
        }
        case 1u: if (delta) wp.atk       = step_u8(wp.atk, step, 127u);       return wp.atk;
        case 2u: if (delta) wp.sus       = step_u8(wp.sus, step, 127u);       return wp.sus;
        case 3u: if (delta) wp.mdec      = step_u8(wp.mdec, step, 127u);      return wp.mdec;
        case 4u: {
            int32_t st = warps_div_step(4u, 0x0034u, delta, 6);
            if (st != 0) wp.ftype = step_u8(wp.ftype, st, 3u);
            return step_led_u8(wp.ftype & 3u, 3u);
        }
        case 5u: if (delta) wp.keytrk    = step_u8(wp.keytrk, step, 127u);    return wp.keytrk;
        case 6u: if (delta) wp.env_split = step_u8(wp.env_split, step, 127u); return wp.env_split;
        case 7u: if (delta) wp.drywet    = step_u8(wp.drywet, step, 127u);    return wp.drywet;
        }
    } else if (page == 2) {
        switch (knob) {
        case 0u: {
            int32_t st = warps_div_step(0u, 0x0040u, delta, 6);
            if (st != 0) {
                uint8_t nv = step_u8(wp.vmode, st, 3u);
                if (nv != wp.vmode) {
                    wp.vmode = nv;
                    reset_voice_stack_on_mode(nv);
                }
            }
            return step_led_u8(wp.vmode & 3u, 3u);
        }
        case 1u: if (delta) wp.glide    = step_u8(wp.glide, step, 127u);    return wp.glide;
        case 2u: if (delta) wp.lfo_rate = step_u8(wp.lfo_rate, step, 127u); return wp.lfo_rate;
        case 3u: {
            int32_t st = warps_div_step(3u, 0x0043u, delta, 6);
            if (st != 0) wp.lfo_wave = step_u8(wp.lfo_wave, st, 3u);
            return step_led_u8(wp.lfo_wave & 3u, 3u);
        }
        case 4u: if (delta) wp.lfo_cut  = step_u8(wp.lfo_cut, step, 127u);  return wp.lfo_cut;
        case 5u: if (delta) wp.lfo_tmb  = step_u8(wp.lfo_tmb, step, 127u);  return wp.lfo_tmb;
        case 6u:
            if (shift) {
                if (delta) wp.lfo_ptch = step_u8(wp.lfo_ptch, delta * 2, 127u);
                return wp.lfo_ptch;
            }
            if (delta) {
                wp.fb_width = step_u8(wp.fb_width, step, 127u);
                retune_active_voices();
            }
            return wp.fb_width;
        case 7u: if (delta) wp.vol      = step_u8(wp.vol, step, 127u);      return wp.vol;
        }
    } else if (page == -1) {
        switch (knob) {
        case 0u: {
            int32_t st = warps_div_step(0u, 0x0010u, delta, 6);
            if (st != 0) {
                wp.ext_src = step_u8(wp.ext_src, st, (uint8_t)(WARPS_NSRC - 1u));
                sync_ext_regs();
            }
            return step_led_u8(wp.ext_src, WARPS_NSRC - 1u);
        }
        case 1u: {
            int32_t st = warps_div_step(1u, 0x0011u, delta, 6);
            if (st != 0) {
                wp.ext_role = step_u8(wp.ext_role, st, 1u);
                sync_ext_regs();
            }
            return step_led_u8(wp.ext_role, 1u);
        }
        case 2u: {
            int32_t st = warps_div_step(2u, 0x0012u, delta, 6);
            if (st != 0) {
                wp.ext_gate = step_u8(wp.ext_gate, st, 1u);
                sync_ext_regs();
            }
            return step_led_u8(wp.ext_gate, 1u);
        }
        case 3u:
            if (shift) {
                if (delta) {
                    wp.fine = step_u8(wp.fine, delta * 2, 127u);
                    retune_active_voices();
                }
                return wp.fine;
            }
            if (delta) wp.ext_gain = step_u8(wp.ext_gain, step, 127u);
            return wp.ext_gain;
        case 4u: if (delta) wp.bias      = step_u8(wp.bias, step, 127u);      return wp.bias;
        case 5u: if (delta) wp.sub_noise = step_u8(wp.sub_noise, step, 127u); return wp.sub_noise;
        case 6u: if (delta) wp.vel_sens  = step_u8(wp.vel_sens, step, 127u);  return wp.vel_sens;
        case 7u: if (delta) wp.pan       = step_u8(wp.pan, step, 127u);       return wp.pan;
        }
    }
    return 0u;
}

uint8_t warps_get_knob_raw(int8_t page, uint8_t knob, uint8_t shift)
{
    if (knob >= 8u) return 0u;
    if (page == 0) {
        switch (knob) {
        case 0u: return shift ? osc1_drv : wp.shape1;
        case 1u: return shift ? wp.bias : warps_decode_algo(wp.algo);
        case 2u: return wp.decay;
        case 3u: return wp.env_mod;
        case 4u: return shift ? (uint8_t)(wp.ftype & 3u) : wp.cutoff;
        case 5u: return shift ? wp.keytrk : wp.reso;
        case 6u: return shift ? wp.sub_noise : wp.osc2_mix;
        default: return wp.timbre;
        }
    } else if (page == 1) {
        switch (knob) {
        case 0u: { uint8_t r = (uint8_t)(wp.ratio >> 3); return r > 15u ? 15u : r; }
        case 1u: return wp.atk;
        case 2u: return wp.sus;
        case 3u: return wp.mdec;
        case 4u: return (uint8_t)(wp.ftype & 3u);
        case 5u: return wp.keytrk;
        case 6u: return wp.env_split;
        default: return wp.drywet;
        }
    } else if (page == 2) {
        switch (knob) {
        case 0u: return (uint8_t)(wp.vmode & 3u);
        case 1u: return wp.glide;
        case 2u: return wp.lfo_rate;
        case 3u: return (uint8_t)(wp.lfo_wave & 3u);
        case 4u: return wp.lfo_cut;
        case 5u: return wp.lfo_tmb;
        case 6u: return shift ? wp.lfo_ptch : wp.fb_width;
        default: return wp.vol;
        }
    } else if (page == -1) {
        switch (knob) {
        case 0u: return (wp.ext_src < WARPS_NSRC) ? wp.ext_src : 0u;
        case 1u: return (uint8_t)(wp.ext_role & 1u);
        case 2u: return (uint8_t)(wp.ext_gate & 1u);
        case 3u: return shift ? wp.fine : wp.ext_gain;
        case 4u: return wp.bias;
        case 5u: return wp.sub_noise;
        case 6u: return wp.vel_sens;
        default: return wp.pan;
        }
    }
    return 0u;
}

void warps_set_knob_raw(int8_t page, uint8_t knob, uint8_t val, uint8_t shift)
{
    uint8_t v = val & 127u;
    if (knob >= 8u) return;
    if (page == 0) {
        switch (knob) {
        case 0u: if (shift) osc1_drv = v; else wp.shape1 = v; return;
        case 1u:
            if (shift) wp.bias = v;
            else { wp.algo = warps_encode_algo(v); warps_trim_voices(); }
            return;
        case 2u: wp.decay = v; return;
        case 3u: wp.env_mod = v; return;
        case 4u: if (shift) wp.ftype = v & 3u; else wp.cutoff = v; return;
        case 5u: if (shift) wp.keytrk = v; else wp.reso = v; return;
        case 6u: if (shift) wp.sub_noise = v; else wp.osc2_mix = v; return;
        default: wp.timbre = v; return;
        }
    } else if (page == 1) {
        switch (knob) {
        case 0u: wp.ratio = (uint8_t)((v <= 15u ? v : 15u) << 3); return;
        case 1u: wp.atk = v; return;
        case 2u: wp.sus = v; return;
        case 3u: wp.mdec = v; return;
        case 4u: wp.ftype = v & 3u; return;
        case 5u: wp.keytrk = v; return;
        case 6u: wp.env_split = v; return;
        default: wp.drywet = v; return;
        }
    } else if (page == 2) {
        switch (knob) {
        case 0u: {
            uint8_t nv = v & 3u;
            if (nv != wp.vmode) {
                wp.vmode = nv;
                reset_voice_stack_on_mode(nv);
            }
            return;
        }
        case 1u: wp.glide = v; return;
        case 2u: wp.lfo_rate = v; return;
        case 3u: wp.lfo_wave = v & 3u; return;
        case 4u: wp.lfo_cut = v; return;
        case 5u: wp.lfo_tmb = v; return;
        case 6u:
            if (shift) wp.lfo_ptch = v;
            else { wp.fb_width = v; retune_active_voices(); }
            return;
        default: wp.vol = v; return;
        }
    } else if (page == -1) {
        switch (knob) {
        case 0u: wp.ext_src = (v < WARPS_NSRC) ? v : (uint8_t)(WARPS_NSRC - 1u); sync_ext_regs(); return;
        case 1u: wp.ext_role = v & 1u; sync_ext_regs(); return;
        case 2u: wp.ext_gate = v & 1u; sync_ext_regs(); return;
        case 3u:
            if (shift) { wp.fine = v; retune_active_voices(); }
            else wp.ext_gain = v;
            return;
        case 4u: wp.bias = v; return;
        case 5u: wp.sub_noise = v; return;
        case 6u: wp.vel_sens = v; return;
        default: wp.pan = v; return;
        }
    }
}

uint32_t warps_midi_cc(uint8_t cc, uint8_t val, int8_t cur_page)
{
    uint8_t v7 = val & 127u;
    (void)cur_page;
    switch (cc) {
    case 80u: wp.algo = warps_encode_algo((uint8_t)(((uint32_t)v7 * WARPS_NALGOS) >> 7)); warps_trim_voices(); return 1u;
    case 81u: wp.timbre = v7; return 1u;
    case 82u: wp.shape1 = v7; return 1u;
    case 83u: wp.osc2_mix = v7; return 1u;
    case 84u: case 74u: wp.cutoff = v7; return 1u;
    case 85u: case 71u: wp.reso = v7; return 1u;
    case 86u: wp.env_mod = v7; return 1u;
    case 87u: case 75u: wp.decay = v7; return 1u;

    case 14u: case 73u: wp.atk = v7; return 1u;
    case 15u: case 79u: wp.sus = v7; return 1u;
    case 16u: wp.mdec = v7; return 1u;
    case 17u: wp.env_split = v7; return 1u;
    case 18u: wp.ftype = (uint8_t)(v7 >> 5); return 1u;
    case 19u: wp.keytrk = v7; return 1u;
    case 20u: wp.ratio = (uint8_t)((v7 >> 3) << 3); return 1u;
    case 21u: wp.drywet = v7; return 1u;

    case 22u: wp.lfo_rate = v7; return 1u;
    case 23u: wp.lfo_tmb = v7; return 1u;
    case 24u: wp.lfo_cut = v7; return 1u;
    case 25u: wp.lfo_wave = (uint8_t)(v7 >> 5); return 1u;
    case 26u: {
        uint8_t nv = (uint8_t)(v7 >> 5);
        if (nv != wp.vmode) {
            wp.vmode = nv;
            reset_voice_stack_on_mode(nv);
        }
        return 1u;
    }
    case 27u: case 5u: wp.glide = v7; return 1u;
    case 28u: wp.fb_width = v7; retune_active_voices(); return 1u;
    case 29u: case 7u: wp.vol = v7; return 1u;

    case 30u: case 9u: wp.ext_src = (uint8_t)((v7 * WARPS_NSRC) >> 7); sync_ext_regs(); return 1u;
    case 31u: wp.ext_role = (uint8_t)(v7 >= 64u ? 1u : 0u); sync_ext_regs(); return 1u;
    case 33u: wp.ext_gate = (uint8_t)(v7 >= 64u ? 1u : 0u); sync_ext_regs(); return 1u;
    case 34u: wp.ext_gain = v7; return 1u;
    case 35u: wp.bias = v7; return 1u;
    case 36u: wp.sub_noise = v7; return 1u;
    case 37u: wp.vel_sens = v7; return 1u;
    case 38u: case 10u: wp.pan = v7; return 1u;

    case 39u: wp.lfo_ptch = v7; return 1u;
    case 40u: wp.fine = v7; retune_active_voices(); return 1u;
    case 41u: osc1_drv = v7; return 1u;
    case 42u: pb_range = (v7 < 1u) ? 1u : (v7 > 24u ? 24u : v7); retune_active_voices(); return 1u;
    case 128u: {
        int32_t pb14 = (((int32_t)((uint8_t)cur_page & 0x7Fu)) << 7) | (int32_t)v7;
        pitch_bend = (int16_t)(pb14 - 8192);
        retune_active_voices();
        return 2u;
    }
    case 1u:  mod_wheel = v7; return 1u;
    case 64u:
        sustain_pedal = (uint8_t)(v7 >= 64u ? 1u : 0u);
        if (!sustain_pedal) {
            uint32_t i;
            for (i = 0u; i < NV; i++) {
                if (voices[i].held_pedal) {
                    voices[i].gate = 0u;
                    voices[i].held_pedal = 0u;
                }
            }
        }
        return 2u;
    case 120u:
    case 123u: {
        uint32_t i;
        legato_n = 0u;
        for (i = 0u; i < NV; i++) {
            voices[i].gate = 0u;
            voices[i].held_pedal = 0u;
        }
        return 2u;
    }
    default: return 0u;
    }
}

static int32_t step_lfo_q23(void)
{
    uint32_t cur_ms = *HAL_TICK_PTR;
    uint32_t run = 1u;
    if (cur_ms != 0u) {
        if (!has_tick) {
            has_tick = 1u;
            last_ms = cur_ms;
            half_blk = 0u;
            run = 0u;
        } else {
            uint32_t dt = cur_ms - last_ms;
            if (dt > 0u) {
                uint32_t h;
                last_ms = cur_ms;
                h = dt * 3u + half_blk;
                run = h >> 1;
                half_blk = (uint8_t)(h & 1u);
                if (run > 8u) run = 8u;
            } else {
                run = 0u;
            }
        }
    }
    if (wp.lfo_rate == 0u) return 0;
    uint32_t inc = WARPS_LFO_INC32[wp.lfo_rate & 127u];
    uint32_t old = lfo_phase;
    if (run > 0u) lfo_phase += inc * run;

    uint32_t wv = wp.lfo_wave & 3u;
    if (wv == 3u) {
        if (lfo_phase < old || lfo_sh == 0) {
            lfo_rng = lfo_rng * 1664525u + 1013904223u;
            lfo_sh = ((int32_t)(lfo_rng >> 8) - 0x800000);
        }
        return lfo_sh;
    }
    uint32_t idx = (lfo_phase >> 24) & 255u;
    if (wv == 0u) return warps_sine_i32(idx);
    if (wv == 1u) {
        int32_t saw = (int32_t)(lfo_phase >> 8) - 0x800000;
        int32_t ab = saw < 0 ? -saw : saw;
        return 0x7FFFFF - (ab << 1);
    }
    return (int32_t)(lfo_phase >> 8) - 0x800000;
}

uint32_t warps_has_active_lfo(void)
{
    return (wp.lfo_rate != 0u && (wp.lfo_tmb != 64u || wp.lfo_cut != 64u || wp.lfo_ptch != 64u)) ? 1u : 0u;
}

static void warps_apply_lfo_words(uint32_t *dst58, int32_t lfo)
{
    int32_t tmb_mod = ((int32_t)wp.lfo_tmb - 64) * 2;
    int32_t tmb_lfo = (int32_t)(((int64_t)lfo * tmb_mod) >> 7);
    int32_t timb = (int32_t)(((uint32_t)wp.timbre * 0x7FFFFFu) / 127u)
                 + (((int32_t)mod_wheel * 0x400000) / 127) + tmb_lfo;
    if (timb < 0) timb = 0;
    if (timb > 0x7FFFFF) timb = 0x7FFFFF;
    dst58[1] = (uint32_t)timb;

    int32_t cut_lfo_mod = ((int32_t)wp.lfo_cut - 64) * 2;
    int32_t cut_lfo_semi = (int32_t)(((int64_t)lfo * cut_lfo_mod * (36 << 15)) >> 30);
    int32_t cut_semi = (int32_t)((16u << 15) + ((wp.cutoff * (119u << 15)) / 127u)) + cut_lfo_semi;
    if (cut_semi < 0) cut_semi = 0;
    if (cut_semi > (int32_t)(135u << 15)) cut_semi = (int32_t)(135u << 15);
    dst58[6] = (uint32_t)cut_semi;

    int32_t pmod_amt = ((int32_t)wp.lfo_ptch - 64);
    int32_t dx_q19 = (int32_t)(((int64_t)lfo * pmod_amt * 0x010000) >> 29);
    int32_t dx2_q19 = (int32_t)(((int64_t)dx_q19 * dx_q19) >> 20);
    int32_t ptch_q19 = 0x080000 + dx_q19 + dx2_q19;
    if (ptch_q19 < 0x040000) ptch_q19 = 0x040000;
    if (ptch_q19 > 0x0FFFFF) ptch_q19 = 0x0FFFFF;
    dst58[29] = (uint32_t)ptch_q19;
}

void warps_update_lfo_state(uint32_t *dst58)
{
    warps_apply_lfo_words(dst58, step_lfo_q23());
}

void warps_fill_dsp_state(uint32_t *dst58)
{
    uint32_t i;
    int32_t lfo = step_lfo_q23();
    uint32_t algo = (uint32_t)warps_decode_algo(wp.algo);

    dst58[0] = algo;
    dst58[2] = (wp.shape1 * 0x7FFFFFu) / 127u;
    dst58[3] = 0x0C0000u + ((osc1_drv * 0x240000u) / 127u);

    dst58[4] = (wp.osc2_mix * 0x7FFFFFu) / 127u;
    uint32_t ridx = (uint32_t)(wp.ratio >> 3);
    if (ridx > 15u) ridx = 15u;
    dst58[5] = WARPS_RATIOS_Q19[ridx];
    dst58[7] = (wp.reso * 0x7FFFFFu) / 127u;

    int32_t emod = ((int32_t)wp.env_mod - 64);
    int32_t split = wp.env_split;
    int32_t w_tmb = (split <= 64) ? 64 : (127 - split);
    int32_t w_cut = (split >= 64) ? 64 : split;
    int32_t env_tmb = ((emod * 0x7FFFFF) / 64 * w_tmb) >> 6;
    int32_t env_cut = ((emod * (72 << 15)) / 64 * w_cut) >> 6;
    dst58[8] = mask24(env_tmb);
    dst58[9] = mask24(env_cut);

    dst58[10] = warps_u24(WARPS_ATK_24, wp.atk & 127u);
    dst58[11] = warps_u24(WARPS_DEC_24, wp.decay & 127u);
    dst58[12] = (wp.sus * 0x7FFFFFu) / 127u;
    uint32_t rel_idx = (wp.decay < 12u) ? 12u : (uint32_t)wp.decay;
    dst58[13] = warps_u24(WARPS_DEC_24, rel_idx & 127u);
    dst58[14] = warps_u24(WARPS_DEC_24, wp.mdec & 127u);

    dst58[15] = wp.ftype & 3u;
    dst58[16] = (wp.keytrk * 0x7FFFFFu) / 127u;
    dst58[17] = (wp.drywet * 0x7FFFFFu) / 127u;
    dst58[18] = (wp.fb_width * 0x7FFFFFu) / 127u;
    int32_t subn = ((int32_t)wp.sub_noise - 64) * (0x7FFFFF / 64);
    dst58[19] = mask24(subn);

    int32_t bias = ((int32_t)wp.bias - 64) * (0x7FFFFF / 64);
    dst58[20] = mask24(bias);
    {
        uint32_t inv = 127u - (uint32_t)(wp.glide & 127u);
        dst58[21] = (wp.glide == 0u) ? 0x7FFFFFu : (0x004000u + inv * inv * 519u);
    }
    dst58[22] = (wp.vol * 0x7FFFFFu) / 127u;
    {
        uint32_t pan = wp.pan & 127u;
        dst58[23] = (pan == 64u) ? 0x5A8279u : warps_u24(WARPS_PAN_24, pan);
        dst58[24] = (pan == 64u) ? 0x5A8279u : warps_u24(WARPS_PAN_24, 127u - pan);
    }

    dst58[25] = (wp.ext_src < WARPS_NSRC) ? wp.ext_src : 0u;
    dst58[26] = wp.ext_role & 1u;
    dst58[27] = wp.ext_gate & 1u;
    dst58[28] = 0x040000u + ((wp.ext_gain * 0x3C0000u) / 127u);

    warps_apply_lfo_words(dst58, lfo);
    dst58[30] = mixer_muted ? 1u : 0u;

    dst58[31] = 0u; /* W_DOP_POS reserved r6 base */
    dst58[32] = (wp.ext_src == 9u) ? 0xFFu : ((wp.ext_src >= 5u && wp.ext_src <= 8u) ? (0x9Fu + (wp.ext_src - 5u)) : 0u);
    dst58[33] = 0u;

    for (i = 0u; i < NV; i++) {
        uint32_t base = 34u + i * 6u;
        dst58[base + 0u] = voices[i].trig & 0xFFFFFFu;
        dst58[base + 1u] = voices[i].gate ? 1u : 0u;
        dst58[base + 2u] = voices[i].inc & 0xFFFFFFu;
        dst58[base + 3u] = voices[i].vel_q23 & 0xFFFFFFu;
        dst58[base + 4u] = voices[i].key_semi & 0xFFFFFFu;
        dst58[base + 5u] = 0u;
    }
}

void warps_set_mixer_muted(uint8_t muted)
{
    mixer_muted = muted ? 1u : 0u;
}
