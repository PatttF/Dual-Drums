/* Host-side stubs for the warps/lxr port API used by dual_engine_entry.c.
 * Test-only; signatures match the declarations at the top of the entry file. */
#include <stdint.h>

void     warps_init(void) {}
void     warps_note_on(uint8_t note, uint8_t vel) { (void)note; (void)vel; }
void     warps_note_off(uint8_t note) { (void)note; }
uint8_t  warps_knob(int8_t page, uint8_t knob, int32_t delta, uint8_t shift) { (void)page; (void)knob; (void)delta; (void)shift; return 0; }
void     warps_load_preset(uint32_t idx) { (void)idx; }
uint32_t warps_midi_cc(uint8_t cc, uint8_t val, int8_t cur_page) { (void)cc; (void)val; (void)cur_page; return 0; }
void     warps_fill_dsp_state(uint32_t *dst58) { (void)dst58; }
uint32_t warps_has_active_lfo(void) { return 0; }
uint32_t warps_lut_sine_q23(uint32_t i) { (void)i; return 0; }
uint32_t warps_lut_tanh_q23(uint32_t i) { (void)i; return 0; }
uint32_t warps_lut_svf_g_q19(uint32_t i) { (void)i; return 0; }
void     warps_get_state(uint8_t *out52) { (void)out52; }
void     warps_set_state(const uint8_t *in52) { (void)in52; }
void     warps_set_preset_idx(uint8_t idx) { (void)idx; }
void     warps_reset_perf_state(void) {}
uint8_t  warps_get_preset_idx(void) { return 0; }
uint8_t  warps_get_ext_src(void) { return 0; }
uint8_t  warps_get_ext_mode(void) { return 0; }
uint8_t  warps_get_knob_raw(int8_t page, uint8_t knob, uint8_t shift) { (void)page; (void)knob; (void)shift; return 0; }
void     warps_set_knob_raw(int8_t page, uint8_t knob, uint8_t val, uint8_t shift) { (void)page; (void)knob; (void)val; (void)shift; }
void     warps_set_mixer_muted(uint8_t muted) { (void)muted; }

void     lxr_init(void) {}
void     lxr_note_event(uint8_t note, uint8_t vel) { (void)note; (void)vel; }
uint8_t  lxr_knob(int8_t page, uint8_t voice, uint8_t knob, int32_t delta, uint8_t shift) { (void)page; (void)voice; (void)knob; (void)delta; (void)shift; return 0; }
void     lxr_load_kit(uint8_t idx) { (void)idx; }
uint32_t lxr_midi_cc(uint8_t cc, uint8_t val, int8_t cur_page, uint8_t cur_voice) { (void)cc; (void)val; (void)cur_page; (void)cur_voice; return 0; }
void     lxr_fill_dsp_state(uint32_t *dst217) { (void)dst217; }
uint32_t lxr_has_active_mod(void) { return 0; }
uint8_t  lxr_get_kit_idx(void) { return 0; }
uint32_t lxr_serialize_project(uint8_t *dst, uint32_t max_len) { (void)dst; (void)max_len; return 0; }
void     lxr_deserialize_project(const uint8_t *src, uint32_t len) { (void)src; (void)len; }
uint32_t lxr_serialize_full_kit(uint8_t *dst) { (void)dst; return 0; }
void     lxr_deserialize_full_kit(const uint8_t *src, uint8_t slot) { (void)src; (void)slot; }
void     lxr_set_kit_slot(uint8_t slot) { (void)slot; }
uint8_t  lxr_get_knob_raw(int8_t page, uint8_t voice, uint8_t knob) { (void)page; (void)voice; (void)knob; return 0; }
void     lxr_set_knob_raw(int8_t page, uint8_t voice, uint8_t knob, uint8_t raw_val, uint8_t shift) { (void)page; (void)voice; (void)knob; (void)raw_val; (void)shift; }
void     lxr_mark_all_dirty(void) {}