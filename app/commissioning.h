#ifndef TEC_COMMISSIONING_H
#define TEC_COMMISSIONING_H
#include "commission_diagnostics.h"
#include "control_protocol.h"
#include "controller.h"
#include "telemetry.h"

void commissioning_init(void);
/* Records which command (and transport) is being dispatched, so a refusal or
 * fault it causes can name its origin. Diagnostic only; changes no state. */
void commissioning_note_command(enum commission_origin source, uint32_t seq, uint32_t opcode,
                                int32_t arg, uint32_t now);
control_result_t commissioning_prepare(const tec_inputs_t *in, const tec_controller_t *ctrl,
                                       bool bench_locked, int32_t trip_ma, uint32_t now);
control_result_t commissioning_start(const tec_inputs_t *in, const tec_controller_t *ctrl,
                                     bool bench_locked, int32_t kind, uint32_t now);
/* Kinds 5/6 regulate the displayed dew-point target for at most 5 minutes, respectively
 * with TEC1 drive or GPIO-LOW dry operation. The control target
 * follows the configured margin. The independent cutoff is dew point + 0.5 C.
 */
void commissioning_stop(uint32_t reason, uint32_t now);
/* STOP (fault 8) with live inputs, so the first-fault record has context. */
void commissioning_command_stop(const tec_inputs_t *in, const tec_controller_t *ctrl,
                                bool locked, uint32_t now);
void commissioning_tick(const tec_inputs_t *in, const tec_controller_t *ctrl,
                        bool bench_locked, uint32_t now, uint32_t last_host_ms);
bool commissioning_active(void);
bool commissioning_owns_adc(void);
void commissioning_snapshot(commission_telemetry_t *dest, uint32_t now);
#endif
