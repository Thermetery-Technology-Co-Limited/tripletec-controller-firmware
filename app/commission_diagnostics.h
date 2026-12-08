#ifndef TEC_COMMISSION_DIAGNOSTICS_H
#define TEC_COMMISSION_DIAGNOSTICS_H
#include <stdint.h>

/* Read-only evidence for supervised TEC1 commissioning. These blocks never
 * gate an output: they explain why a PREPARE/START was refused or why a run
 * ended, so a fault code 3 or 7 can be traced to its first cause.
 */
#define COMM_DIAG_MAGIC UINT32_C(0x54454346)
#define COMM_FAULT_MAGIC UINT32_C(0x54454347)
enum commission_phase { CD_NONE, CD_PREPARE, CD_START, CD_RUNNING, CD_STOP };
enum commission_origin { CO_NONE, CO_SWD, CO_USB, CO_USB_SESSION, CO_USB_INVALID, CO_CONTROL_LEASE };
enum commission_reason {
    CD_OK, CD_ACTIVE, CD_LATCHED_FAULT, CD_ZERO_INVALID, CD_ZERO_EXPIRED,
    CD_TRIP_UNVERIFIED, CD_NULL_INPUT, CD_UNLOCKED, CD_CONFIG_INVALID,
    CD_MODE, CD_MARGIN, CD_CHANNEL_ACTIVE, CD_AMBIENT_INVALID, CD_PLATE_INVALID,
    CD_DEW_INVALID, CD_AMBIENT_STALE, CD_PLATE_STALE, CD_PLATE_RANGE,
    CD_FLOOR, CD_TARGET_RANGE, CD_ADC_READ, CD_ZERO_RANGE, CD_ZERO_NOISE,
    CD_STAGE_PREPARE, CD_SELFTEST, CD_PROFILE, CD_STAGE_LOST, CD_PULSE,
    CD_CURRENT_TRIP, CD_VERIFY_FAILED, CD_LEASE, CD_EXTERNAL_STOP
};

/* First refused or failed event since the last successful PREPARE. Published
 * by the main loop only, with an odd seq while the block is being written.
 * START kind is the requested kind. Absent ages/kind/mode are UINT32_MAX;
 * unavailable temperatures are INT32_MIN. stage_flags bits 0..4: prepared,
 * tripped, pin low, timer running, self-test passed. adc_flags is ADC_SR at
 * the first trip; stage_reason is enum commission_stage_reason.
 */
typedef struct {
    uint32_t magic, seq, schema, phase, reason, now_ms, kind, state, flags, fault_code;
    uint32_t bench_locked, config_valid, mode, armed_mask, duty_mask;
    uint32_t ambient_age_ms, plate_age_ms, zero_age_ms, ambient_valid, plate_valid;
    int32_t plate_mc, target_mc, guard_floor_mc;
    uint32_t baseline_adc, low_adc, high_adc, trip_adc, trip_timer_us, adc_flags;
    uint32_t stage_reason, stage_flags, sample_age_ms, pulse_age_ms, last_adc, sample_count, pulses;
} commission_diagnostics_t;
_Static_assert(sizeof(commission_diagnostics_t) == 144U, "commission diagnostic ABI");
extern volatile commission_diagnostics_t g_commission_diagnostics;

/* First actual FAULT (including an external STOP of an active run) since the
 * last successful PREPARE, with the command that caused or started it. A
 * guard-accepted PREPARE of a faulted session clears this block before it
 * samples the zero, so the host must archive a prior fault before retrying.
 * A refused PREPARE/START, heartbeat or STOP of an idle session never erases
 * it. Runtime faults keep the originating TEST command even after heartbeats.
 * adc_index is zero-based; ADC data that was not obtained is UINT32_MAX.
 * adc_variance_numerator is count*sum_of_squares - sum*sum, saturated.
 */
typedef struct {
    commission_diagnostics_t event;
    uint32_t state_after, flags_after, command_source, command_seq, command_opcode;
    int32_t command_arg;
    uint32_t command_entry_state, command_entry_flags, command_at_ms, fault_at_ms;
    uint32_t adc_index, adc_read_ok, adc_code, adc_vref, adc_supply_mv;
    uint32_t adc_valid_count, adc_min, adc_max, adc_variance_numerator;
} commission_fault_t;
_Static_assert(sizeof(commission_fault_t) == 220U, "commission fault ABI");
extern volatile commission_fault_t g_commission_fault;
#endif
