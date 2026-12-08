#include "commissioning.h"
#include "commission_diagnostics.h"
#include "board.h"
#include "commission_stage.h"
#include "dewpoint.h"

#include <limits.h>
#include <math.h>
#include <stdatomic.h>
#include <string.h>

enum { IDLE, PREPARED, TRIP_TEST, TRIP_PASSED, RUNNING, COMPLETE, FAULT };
enum { ZERO_VALID = 1, TRIP_VERIFIED = 2, SELFTEST = 4, DRIVE = 8, NOMINAL_GAIN = 16 };
enum { CONTROL_INACTIVE, CONTROL_COOLING, CONTROL_HOLDING };
#define HOLD_HYSTERESIS_C 0.2f
#define HOLD_MAX_DUTY (5.0f / 12.0f)
static struct {
    uint32_t state, flags, fault, trip_ma, baseline, verified_baseline, zero_at, started, last_pulse;
    uint32_t pulses, kind, elapsed, duration, period, on_us;
    /* zero_expired latches so a uint32 millisecond wrap (~49.7 days of
     * uptime) can never make an old zero look fresh again. */
    bool have_pulse, zero_expired;
    float min_plate, guard_floor, target, plate, integral, demand, pulse_credit;
    uint32_t control_state, last_control, last_opportunity;
    commission_stage_status_t capture;
} session;

volatile commission_diagnostics_t g_commission_diagnostics;
volatile commission_fault_t g_commission_fault;

typedef struct {
    uint32_t source, seq, opcode;
    int32_t arg;
    uint32_t state, flags, at_ms;
} command_origin_t;
static command_origin_t dispatch_origin, running_origin;

typedef struct {
    uint32_t index, read_ok, code, vref, supply_mv;
    uint32_t count, minimum, maximum, sum;
    uint64_t squares;
} zero_samples_t;

typedef struct {
    const tec_inputs_t *in;
    const tec_controller_t *ctrl;
    uint32_t now;
    bool locked;
    const zero_samples_t *zero;
} guard_context_t;

bool commissioning_active(void) { return session.state == TRIP_TEST || session.state == RUNNING; }
bool commissioning_owns_adc(void) { return commissioning_active(); }

static bool regulated_kind(uint32_t kind) { return kind == 5U || kind == 6U; }

static void capture_stage(void)
{
    commission_stage_snapshot(&session.capture);
}

void commissioning_note_command(enum commission_origin source, uint32_t seq, uint32_t opcode,
                                int32_t arg, uint32_t now)
{
    dispatch_origin = (command_origin_t){(uint32_t)source, seq, opcode, arg,
                                         session.state, session.flags, now};
}

/* Main-loop single writer. seq stays odd through the whole payload store,
 * including the struct's own seq word, so an SWD reader that sees the same
 * even seq before and after its block read has a consistent copy. */
static void publish_diagnostics(commission_diagnostics_t *event)
{
    const uint32_t writing = g_commission_diagnostics.seq + 1U;
    event->magic = COMM_DIAG_MAGIC;
    event->seq = writing;
    event->schema = 1U;
    g_commission_diagnostics.seq = writing;
    atomic_thread_fence(memory_order_seq_cst);
    g_commission_diagnostics = *event;
    atomic_thread_fence(memory_order_seq_cst);
    g_commission_diagnostics.seq = writing + 1U;
}

static void clear_diagnostics(void)
{
    commission_diagnostics_t empty = {0};
    publish_diagnostics(&empty);
}

static void publish_fault(commission_fault_t *fault)
{
    const uint32_t writing = g_commission_fault.event.seq + 1U;
    fault->event.magic = COMM_FAULT_MAGIC;
    fault->event.seq = writing;
    fault->event.schema = 1U;
    g_commission_fault.event.seq = writing;
    atomic_thread_fence(memory_order_seq_cst);
    g_commission_fault = *fault;
    atomic_thread_fence(memory_order_seq_cst);
    g_commission_fault.event.seq = writing + 1U;
}

static void clear_fault(void)
{
    commission_fault_t empty = {0};
    publish_fault(&empty);
}

static int32_t millicelsius(float value)
{
    return isfinite(value) ? (int32_t)lroundf(value * 1000.0f) : INT32_MIN;
}

/* Records the first refused/failed event and, separately, the first actual
 * fault. Neither changes session state or any output. */
static void first_event(const guard_context_t *ctx, enum commission_phase phase,
                        enum commission_reason reason, uint32_t kind, uint32_t state,
                        uint32_t flags, uint32_t fault, const commission_stage_status_t *stage)
{
    const bool capture_event = phase != CD_STOP && g_commission_diagnostics.phase == CD_NONE;
    const bool capture_fault = fault != 0U && g_commission_fault.event.phase == CD_NONE;
    if (!capture_event && !capture_fault) { return; }
    const tec_inputs_t *in = ctx->in;
    const tec_controller_t *ctrl = ctx->ctrl;
    float dew = NAN;
    const bool thermal = in != NULL && ctrl != NULL && in->ambient_valid &&
        tec_dewpoint_c(in->ambient_c, in->rh_percent, &dew) &&
        isfinite(ctrl->config.absolute_min_c) && isfinite(ctrl->config.dewpoint_margin_c);
    const bool dew_guard = phase == CD_PREPARE || kind == 1U || regulated_kind(kind);
    const float target = thermal ? fmaxf(ctrl->config.absolute_min_c,
                                         dew + ctrl->config.dewpoint_margin_c) : NAN;
    float floor = thermal && dew_guard ? fmaxf(ctrl->config.absolute_min_c, dew + 0.5f) : target;
    if (!dew_guard) { floor += phase == CD_START ? 1.0f : 0.5f; }
    commission_diagnostics_t event = {
        .phase = phase, .reason = reason, .now_ms = ctx->now, .kind = kind,
        .state = state, .flags = flags, .fault_code = fault,
        .bench_locked = ctx->locked, .config_valid = ctrl != NULL && ctrl->configuration_valid,
        .mode = ctrl != NULL ? (uint32_t)ctrl->mode : UINT32_MAX,
        .ambient_age_ms = in != NULL ? ctx->now - in->ambient_timestamp_ms : UINT32_MAX,
        .plate_age_ms = in != NULL ? ctx->now - in->plate[0].timestamp_ms : UINT32_MAX,
        .zero_age_ms = (flags & ZERO_VALID) ? ctx->now - session.zero_at : UINT32_MAX,
        .ambient_valid = in != NULL && in->ambient_valid,
        .plate_valid = in != NULL && in->plate[0].valid,
        .plate_mc = in != NULL && in->plate[0].valid ? millicelsius(in->plate[0].temperature_c) : INT32_MIN,
        .target_mc = millicelsius(target), .guard_floor_mc = millicelsius(floor),
        .baseline_adc = session.baseline, .pulses = session.pulses,
        .sample_age_ms = UINT32_MAX, .pulse_age_ms = UINT32_MAX
    };
    if (ctrl != NULL) {
        for (size_t i = 0U; i < TEC_CHANNEL_COUNT; ++i) {
            if (ctrl->channel[i].armed) { event.armed_mask |= 1U << i; }
            if (ctrl->channel[i].duty != 0.0f) { event.duty_mask |= 1U << i; }
        }
    }
    if (stage != NULL) {
        event.low_adc = stage->low_adc;
        event.high_adc = stage->high_adc;
        event.trip_adc = stage->trip_adc;
        event.trip_timer_us = stage->trip_timer_us;
        event.adc_flags = stage->adc_flags;
        event.stage_reason = stage->reject_reason;
        event.stage_flags = (uint32_t)stage->prepared | ((uint32_t)stage->tripped << 1) |
            ((uint32_t)stage->pin_low << 2) | ((uint32_t)stage->timer_running << 3) |
            ((uint32_t)stage->selftest_passed << 4);
        event.sample_age_ms = stage->sample_age_ms;
        event.pulse_age_ms = stage->pulse_age_ms;
        event.last_adc = stage->last_adc;
        event.sample_count = stage->samples;
    }
    if (capture_event) { publish_diagnostics(&event); }
    if (capture_fault) {
        const command_origin_t *origin = phase == CD_RUNNING ? &running_origin : &dispatch_origin;
        commission_fault_t record = {
            .event = event, .state_after = session.state, .flags_after = session.flags,
            .command_source = origin->source, .command_seq = origin->seq,
            .command_opcode = origin->opcode, .command_arg = origin->arg,
            .command_entry_state = origin->state, .command_entry_flags = origin->flags,
            .command_at_ms = origin->at_ms, .fault_at_ms = board_millis(),
            .adc_index = UINT32_MAX, .adc_read_ok = UINT32_MAX, .adc_code = UINT32_MAX,
            .adc_vref = UINT32_MAX, .adc_supply_mv = UINT32_MAX, .adc_min = UINT32_MAX,
            .adc_max = UINT32_MAX, .adc_variance_numerator = UINT32_MAX
        };
        if (ctx->zero != NULL) {
            const zero_samples_t *zero = ctx->zero;
            record.adc_index = zero->index;
            record.adc_read_ok = zero->read_ok;
            record.adc_code = zero->code;
            record.adc_vref = zero->vref;
            record.adc_supply_mv = zero->supply_mv;
            record.adc_valid_count = zero->count;
            if (zero->count != 0U) {
                const uint64_t numerator = (uint64_t)zero->count * zero->squares -
                                           (uint64_t)zero->sum * zero->sum;
                record.adc_min = zero->minimum;
                record.adc_max = zero->maximum;
                record.adc_variance_numerator = numerator >= UINT32_MAX ?
                    UINT32_MAX - 1U : (uint32_t)numerator;
            }
        }
        publish_fault(&record);
    }
}

static void reset_session(void)
{
    memset(&session, 0, sizeof(session));
    session.flags = NOMINAL_GAIN;
    session.duration = 1000U;
    session.period = 20U;
    session.on_us = 1000U;
    session.min_plate = NAN;
    session.guard_floor = NAN;
    session.target = NAN;
    session.plate = NAN;
}

void commissioning_init(void)
{
    reset_session();
    clear_diagnostics();
    clear_fault();
    dispatch_origin = (command_origin_t){0};
    running_origin = (command_origin_t){0};
}

static void halt_session(uint32_t reason, uint32_t now)
{
    if (commissioning_active()) {
        session.elapsed = now - session.started;
        capture_stage();
        session.state = reason == 0U ? COMPLETE : FAULT;
        session.fault = reason;
        if (reason != 0U && reason != 8U) { session.flags &= ~TRIP_VERIFIED; }
    }
    commission_stage_stop();
    board_outputs_force_off();
    session.control_state = CONTROL_INACTIVE;
    session.demand = session.integral = session.pulse_credit = 0.0f;
}

static void external_stop(const guard_context_t *ctx, uint32_t reason)
{
    const uint32_t state = session.state, flags = session.flags;
    const bool active = commissioning_active();
    halt_session(reason, ctx->now);
    if (active && reason != 0U) {
        const bool preparing = dispatch_origin.opcode == CONTROL_COMMISSION_PREPARE;
        first_event(ctx, preparing ? CD_PREPARE : CD_STOP,
                    preparing ? CD_ACTIVE : CD_EXTERNAL_STOP,
                    session.kind, state, flags, reason, &session.capture);
    }
}

void commissioning_stop(uint32_t reason, uint32_t now)
{
    const guard_context_t ctx = {.now = now};
    external_stop(&ctx, reason);
}

void commissioning_command_stop(const tec_inputs_t *in, const tec_controller_t *ctrl,
                                bool locked, uint32_t now)
{
    const guard_context_t ctx = {in, ctrl, now, locked, NULL};
    external_stop(&ctx, 8U);
}

static void observe(const tec_inputs_t *in, const tec_controller_t *ctrl)
{
    float dew;
    session.plate = in != NULL && in->plate[0].valid && isfinite(in->plate[0].temperature_c) ?
                    in->plate[0].temperature_c : NAN;
    const bool valid = in != NULL && ctrl != NULL && in->ambient_valid &&
        tec_dewpoint_c(in->ambient_c, in->rh_percent, &dew) &&
        isfinite(ctrl->config.absolute_min_c) && isfinite(ctrl->config.dewpoint_margin_c);
    session.target = valid ? fmaxf(ctrl->config.absolute_min_c, dew + ctrl->config.dewpoint_margin_c) : NAN;
    session.guard_floor = valid ? fmaxf(ctrl->config.absolute_min_c, dew + 0.5f) : NAN;
}

/* Same checks, order and limits as 0.5.2; only the reason is now specific.
 * guard_fault() maps each reason back to the original fault codes 1/5/6. */
static enum commission_reason guard(const guard_context_t *ctx, float extra, bool dew_guard,
                                    float *target)
{
    const tec_inputs_t *in = ctx->in;
    const tec_controller_t *ctrl = ctx->ctrl;
    float dew;
    if (in == NULL || ctrl == NULL) { return CD_NULL_INPUT; }
    if (!ctx->locked) { return CD_UNLOCKED; }
    if (!ctrl->configuration_valid) { return CD_CONFIG_INVALID; }
    if (ctrl->mode != TEC_MODE_REGULATED) { return CD_MODE; }
    if (!isfinite(ctrl->config.dewpoint_margin_c) || ctrl->config.dewpoint_margin_c < 3.0f) {
        return CD_MARGIN;
    }
    for (size_t i = 0U; i < TEC_CHANNEL_COUNT; ++i) {
        if (ctrl->channel[i].armed || ctrl->channel[i].duty != 0.0f) { return CD_CHANNEL_ACTIVE; }
    }
    if (!in->ambient_valid) { return CD_AMBIENT_INVALID; }
    if (!in->plate[0].valid || !isfinite(in->plate[0].temperature_c)) { return CD_PLATE_INVALID; }
    if (!tec_dewpoint_c(in->ambient_c, in->rh_percent, &dew)) { return CD_DEW_INVALID; }
    if (ctx->now - in->ambient_timestamp_ms > 2000U) { return CD_AMBIENT_STALE; }
    if (ctx->now - in->plate[0].timestamp_ms > 400U) { return CD_PLATE_STALE; }
    *target = fmaxf(ctrl->config.absolute_min_c, dew + ctrl->config.dewpoint_margin_c);
    const float stop_floor = dew_guard ? fmaxf(ctrl->config.absolute_min_c, dew + 0.5f) : *target;
    if (!isfinite(*target)) { return CD_TARGET_RANGE; }
    if (in->plate[0].temperature_c < 20.0f || in->plate[0].temperature_c > 45.0f) {
        return CD_PLATE_RANGE;
    }
    if (in->plate[0].temperature_c <= stop_floor + extra) { return CD_FLOOR; }
    return CD_OK;
}

static uint32_t guard_fault(enum commission_reason reason)
{
    switch (reason) {
    case CD_AMBIENT_STALE: case CD_PLATE_STALE: return 6U;
    case CD_PLATE_RANGE: case CD_FLOOR: case CD_TARGET_RANGE: return 5U;
    default: return 1U;
    }
}

/* fault == 0 refuses without changing the session, exactly as before. */
static control_result_t reject_attempt(const guard_context_t *ctx, enum commission_phase phase,
                                       uint32_t kind, enum commission_reason reason, uint32_t fault)
{
    const uint32_t previous = session.state, flags = session.flags;
    const bool stage_event = reason == CD_STAGE_PREPARE || reason == CD_SELFTEST || reason == CD_PROFILE;
    commission_stage_status_t rejected = {0};
    if (stage_event) {
        commission_stage_snapshot(&rejected);
        commission_stage_stop();
        (void)commission_stage_reject_snapshot(&rejected);
    }
    if (fault != 0U) {
        session.state = FAULT;
        session.fault = fault;
        if (phase == CD_START) { session.flags &= ~TRIP_VERIFIED; }
    }
    first_event(ctx, phase, reason, kind, previous, flags, fault, stage_event ? &rejected : NULL);
    return CONTROL_INTERLOCK;
}

control_result_t commissioning_prepare(const tec_inputs_t *in, const tec_controller_t *ctrl,
                                       bool bench_locked, int32_t trip_ma, uint32_t now)
{
    float target;
    if (trip_ma != 15000) { return CONTROL_BAD_VALUE; }
    zero_samples_t samples = {.minimum = 4095U};
    const guard_context_t ctx = {in, ctrl, now, bench_locked, &samples};
    const enum commission_reason reason = commissioning_active() ? CD_ACTIVE :
                                          guard(&ctx, 0.0f, true, &target);
    if (reason != CD_OK) { return reject_attempt(&ctx, CD_PREPARE, UINT32_MAX, reason, 0U); }
    /* A normal stop, settings edit or zero refresh does not undo a demonstrated
     * shutdown. Retain that proof only in this boot, after a successful new
     * OFF-only check, and against the original verified baseline (no drift).
     */
    const bool retain_trip = (session.flags & TRIP_VERIFIED) != 0U &&
        session.trip_ma == 15000U && (session.fault == 0U || session.fault == 8U);
    const uint32_t verified_baseline = session.verified_baseline;
    halt_session(8U, now);
    /* A guard-accepted preparation replaces a faulted session. Clear the old
     * fault record first so this attempt's own failure stays observable. */
    if (session.state == FAULT) { clear_fault(); }
    reset_session();
    observe(in, ctrl);
    session.trip_ma = 15000U;
    for (unsigned i = 0U; i < 128U; ++i) {
        board_adc_diagnostics_t sample;
        samples.index = i;
        samples.read_ok = board_adc_read_diagnostics(&sample, 2U);
        samples.code = samples.read_ok ? sample.current_raw[0] : UINT32_MAX;
        samples.vref = samples.read_ok ? sample.vrefint_raw : UINT32_MAX;
        samples.supply_mv = UINT32_MAX;
        if (!samples.read_ok || samples.vref == 0U) {
            return reject_attempt(&ctx, CD_PREPARE, UINT32_MAX, CD_ADC_READ, 2U);
        }
        samples.supply_mv = 1200U * 4095U / samples.vref;
        const uint32_t code = samples.code;
        if (samples.supply_mv < 2800U || samples.supply_mv > 3600U || code < 1998U || code > 2098U) {
            return reject_attempt(&ctx, CD_PREPARE, UINT32_MAX, CD_ZERO_RANGE, 2U);
        }
        ++samples.count;
        samples.sum += code;
        samples.squares += code * code;
        if (code < samples.minimum) { samples.minimum = code; }
        if (code > samples.maximum) { samples.maximum = code; }
    }
    if (samples.maximum - samples.minimum > 20U ||
        128U * samples.squares - (uint64_t)samples.sum * samples.sum > 25U * 128U * 128U) {
        return reject_attempt(&ctx, CD_PREPARE, UINT32_MAX, CD_ZERO_NOISE, 2U);
    }
    session.baseline = (samples.sum + 64U) / 128U;
    if (!commission_stage_prepare((uint16_t)session.baseline, 491U, false)) {
        return reject_attempt(&ctx, CD_PREPARE, UINT32_MAX, CD_STAGE_PREPARE, 3U);
    }
    capture_stage();
    if (!session.capture.selftest_passed || !session.capture.pin_low) {
        return reject_attempt(&ctx, CD_PREPARE, UINT32_MAX, CD_SELFTEST, 3U);
    }
    commission_stage_stop();
    session.flags |= ZERO_VALID | SELFTEST;
    const uint32_t drift = session.baseline > verified_baseline ?
        session.baseline - verified_baseline : verified_baseline - session.baseline;
    if (retain_trip && drift <= 20U) {
        session.flags |= TRIP_VERIFIED;
        session.verified_baseline = verified_baseline;
    }
    session.zero_at = board_millis();
    session.state = PREPARED;
    session.min_plate = in->plate[0].temperature_c;
    /* A successful preparation starts a fresh evidence capture. */
    clear_diagnostics();
    clear_fault();
    return CONTROL_OK;
}

control_result_t commissioning_start(const tec_inputs_t *in, const tec_controller_t *ctrl,
                                     bool bench_locked, int32_t kind, uint32_t now)
{
    float target;
    if (kind < 0 || kind > 6) { return CONTROL_BAD_VALUE; }
    observe(in, ctrl);
    const bool holding = regulated_kind((uint32_t)kind);
    const bool dew_guard = holding || kind == 1;
    const guard_context_t ctx = {in, ctrl, now, bench_locked, NULL};
    enum commission_reason reason;
    if (commissioning_active()) { reason = CD_ACTIVE; }
    else if (session.state == FAULT) { reason = CD_LATCHED_FAULT; }
    else if (!(session.flags & ZERO_VALID)) { reason = CD_ZERO_INVALID; }
    else if (session.zero_expired || now - session.zero_at > 300000U) { reason = CD_ZERO_EXPIRED; }
    else if ((kind == 2 || kind == 3 || kind == 5) && !(session.flags & TRIP_VERIFIED)) {
        reason = CD_TRIP_UNVERIFIED;
    } else {
        reason = guard(&ctx, dew_guard ? 0.0f : 1.0f, dew_guard, &target);
        if (reason == CD_OK && holding && (target < 20.0f || target > 45.0f)) {
            reason = CD_TARGET_RANGE;
        }
    }
    if (reason != CD_OK) { return reject_attempt(&ctx, CD_START, (uint32_t)kind, reason, 0U); }
    const uint16_t delta = kind == 1 ? 163U : 491U;
    /* Every activation repeats the OFF-only ADC/watchdog self-test. */
    const bool drive = kind != 0 && kind != 4 && kind != 6;
    if (!commission_stage_prepare((uint16_t)session.baseline, delta, drive)) {
        return reject_attempt(&ctx, CD_START, (uint32_t)kind, CD_STAGE_PREPARE, 3U);
    }
    if (kind >= 3 && !commission_stage_set_profile(5000U, 12U)) {
        return reject_attempt(&ctx, CD_START, (uint32_t)kind, CD_PROFILE, 3U);
    }
    session.kind = (uint32_t)kind;
    session.duration = holding ? 300000U : kind >= 3 ? 30000U : 1000U;
    session.period = kind >= 3 ? 12U : 20U;
    session.on_us = kind >= 3 ? 5000U : 1000U;
    session.flags &= ~DRIVE;
    if (drive) { session.flags |= DRIVE; }
    session.started = board_millis();
    session.last_pulse = session.started;
    session.have_pulse = false;
    session.pulses = 0U;
    session.elapsed = 0U;
    session.fault = 0U;
    session.min_plate = in->plate[0].temperature_c;
    session.integral = session.demand = session.pulse_credit = 0.0f;
    session.last_control = session.last_opportunity = session.started;
    session.control_state = holding ? (session.plate <= session.target ? CONTROL_HOLDING : CONTROL_COOLING) :
                                     CONTROL_INACTIVE;
    memset(&session.capture, 0, sizeof(session.capture));
    session.state = kind == 1 ? TRIP_TEST : RUNNING;
    running_origin = dispatch_origin;
    return CONTROL_OK;
}

static void stop_fault(const guard_context_t *ctx, enum commission_reason reason, uint32_t fault)
{
    const uint32_t state = session.state, flags = session.flags;
    halt_session(fault, ctx->now);
    commission_stage_status_t rejected;
    const commission_stage_status_t *stage = &session.capture;
    if (reason == CD_PULSE && commission_stage_reject_snapshot(&rejected)) { stage = &rejected; }
    first_event(ctx, CD_RUNNING, reason, session.kind, state, flags, fault, stage);
}

static void hold_tick(const guard_context_t *ctx)
{
    const uint32_t now = ctx->now;
    const uint32_t elapsed = now - session.last_control;
    session.last_control = now;
    if (session.plate <= session.target ||
        (session.control_state == CONTROL_HOLDING && session.plate < session.target + HOLD_HYSTERESIS_C)) {
        /* Abort an in-flight hardware pulse as soon as a target sample is
         * observed. Keep the ADC monitor prepared so warming can resume safely.
         */
        board_outputs_force_off();
        session.control_state = CONTROL_HOLDING;
        session.integral = session.demand = session.pulse_credit = 0.0f;
        session.last_opportunity = now;
        return;
    }
    const bool resumed = session.control_state == CONTROL_HOLDING;
    if (resumed) { session.last_opportunity = now; }
    session.control_state = CONTROL_COOLING;
    const float seconds = resumed ? 0.0f : (float)elapsed * 0.001f;
    const float error = session.plate - session.target;
    const float proportional = 0.20f * error;
    const float candidate = fminf(HOLD_MAX_DUTY, session.integral + 0.01f * error * seconds);
    const float ceiling = fminf(HOLD_MAX_DUTY, session.demand + 0.05f * seconds);
    /* Conditional integration prevents wind-up against both the cap and the
     * upward slew limit. Reductions take effect on the current iteration.
     */
    if (proportional + candidate <= ceiling) { session.integral = candidate; }
    session.demand = fminf(ceiling, fminf(HOLD_MAX_DUTY, proportional + session.integral));
    if (now - session.last_opportunity < session.period) { return; }
    /* A delayed loop receives one opportunity. It never accumulates a backlog
     * of missed pulse slots, and every emitted pulse has the same 5 ms width.
     */
    session.last_opportunity = now;
    session.pulse_credit += session.demand / HOLD_MAX_DUTY;
    if (session.pulse_credit < 1.0f) { return; }
    session.pulse_credit -= 1.0f;
    if (!commission_stage_pulse()) { stop_fault(ctx, CD_PULSE, 3U); return; }
    /* The stage timestamps the pulse with its own board_millis() read, which
     * can be one tick later than this loop's `now`. Schedule from the later
     * value so the next slot can never fall inside the stage's minimum period
     * and be refused (fault 3). This only ever delays a pulse.
     */
    session.last_pulse = board_millis();
    session.last_opportunity = session.last_pulse;
    session.have_pulse = true;
    ++session.pulses;
}

void commissioning_tick(const tec_inputs_t *in, const tec_controller_t *ctrl,
                        bool bench_locked, uint32_t now, uint32_t last_host_ms)
{
    if ((session.flags & ZERO_VALID) && now - session.zero_at > 300000U) { session.zero_expired = true; }
    if (!commissioning_active()) { return; }
    session.elapsed = now - session.started;
    capture_stage();
    observe(in, ctrl);
    float target;
    const bool regulating = regulated_kind(session.kind);
    const bool dew_guard = regulating || session.kind == 1U;
    const guard_context_t ctx = {in, ctrl, now, bench_locked, NULL};
    enum commission_reason problem = guard(&ctx, dew_guard ? 0.0f : 0.5f, dew_guard, &target);
    if (problem == CD_OK && regulating && (target < 20.0f || target > 45.0f)) {
        problem = CD_TARGET_RANGE;
    }
    if (problem != CD_OK) { stop_fault(&ctx, problem, guard_fault(problem)); return; }
    session.min_plate = fminf(session.min_plate, in->plate[0].temperature_c);
    if (now - last_host_ms > 1500U) { stop_fault(&ctx, CD_LEASE, 7U); return; }
    if (!session.capture.prepared || !session.capture.selftest_passed) {
        stop_fault(&ctx, CD_STAGE_LOST, 3U); return;
    }
    if (session.kind == 1U) {
        if (session.elapsed >= 10U) {
            const uint32_t difference = session.capture.last_adc > session.baseline ?
                session.capture.last_adc - session.baseline : session.baseline - session.capture.last_adc;
            const bool verified = session.pulses == 1U && session.capture.tripped &&
                session.capture.trip_adc >= session.baseline + 163U &&
                session.capture.trip_adc < 4095U && session.capture.trip_timer_us > 0U &&
                session.capture.trip_timer_us < 1000U && difference <= 20U &&
                session.capture.pin_low && !session.capture.timer_running && session.capture.samples >= 8U;
            if (verified) {
                halt_session(0U, now);
                session.flags |= TRIP_VERIFIED;
                session.verified_baseline = session.baseline;
                session.state = TRIP_PASSED;
            } else {
                stop_fault(&ctx, CD_VERIFY_FAILED, 3U);
            }
            return;
        }
    } else {
        if (session.capture.tripped) { stop_fault(&ctx, CD_CURRENT_TRIP, 4U); return; }
        if (session.elapsed >= session.duration) { halt_session(0U, now); return; }
    }
    if (regulating) { hold_tick(&ctx); return; }
    if (session.kind == 1U && session.have_pulse) { return; }
    if (!session.have_pulse && session.elapsed < 2U) { return; }
    if (!session.have_pulse || now - session.last_pulse >= session.period) {
        /* No catch-up loop: a delayed main loop never emits a queued burst. */
        if (!commission_stage_pulse()) { stop_fault(&ctx, CD_PULSE, 3U); return; }
        session.last_pulse = board_millis(); /* See hold_tick(). */
        session.have_pulse = true;
        ++session.pulses;
    }
}

void commissioning_snapshot(commission_telemetry_t *dest, uint32_t now)
{
    if (dest == NULL) { return; }
    if (commissioning_active()) { capture_stage(); }
    uint32_t flags = session.flags;
    /* A start needs a recent zero, but expiry is not a failed shutdown test.
     * The running session retains its zero while continuous ADC monitoring owns it.
     */
    if (!commissioning_active() && (session.zero_expired || now - session.zero_at > 300000U)) {
        flags &= ~ZERO_VALID;
    }
    *dest = (commission_telemetry_t) {
        .magic = UINT32_C(0x5445434d), .schema = 3U, .uptime_ms = now,
        .state = session.state, .flags = flags | (session.capture.prepared && commissioning_active() ? 32U : 0U),
        .trip_ma = session.trip_ma, .baseline_adc = session.baseline,
        .peak_adc = session.capture.peak_adc, .last_adc = session.capture.last_adc,
        .sample_count = session.capture.samples, .pulses = session.pulses,
        .fault_code = session.fault, .duration_ms = session.duration, .on_us = session.on_us, .period_ms = session.period,
        .elapsed_ms = session.elapsed,
        .min_plate_mc = isfinite(session.min_plate) ? (int32_t)lroundf(session.min_plate * 1000.0f) : INT32_MIN,
        .trip_adc = session.capture.trip_adc, .trip_timer_us = session.capture.trip_timer_us,
        .kind = session.kind,
        .control_target_mc = regulated_kind(session.kind) && isfinite(session.target) ?
                             (int32_t)lroundf(session.target * 1000.0f) : INT32_MIN,
        .guard_floor_mc = isfinite(session.guard_floor) ? (int32_t)lroundf(session.guard_floor * 1000.0f) : INT32_MIN,
        .control_duty_milli = (uint32_t)lroundf(session.demand * 1000.0f),
        .control_state = session.control_state,
        .plate_mc = isfinite(session.plate) ? (int32_t)lroundf(session.plate * 1000.0f) : INT32_MIN
    };
}
