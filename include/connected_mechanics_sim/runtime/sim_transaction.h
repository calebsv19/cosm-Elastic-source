#ifndef CONNECTED_MECHANICS_SIM_RUNTIME_SIM_TRANSACTION_H
#define CONNECTED_MECHANICS_SIM_RUNTIME_SIM_TRANSACTION_H
#include "connected_mechanics_sim/app/app_context.h"

/* CMS frame contract over core_sim cadence. Passes may mutate runtime only;
 * source/session replacement happens before entry. Failed frames restore all
 * runtime buffers and accepted clock; geometry publishes once on success. */
bool connected_mechanics_sim_frame_advance(ConnectedMechanicsAppContext *context,
    double frame_dt_seconds, const CoreSimPassOrder *pass_order);
void connected_mechanics_sim_advance_note_failure(ConnectedMechanicsAppContext *context,
    ConnectedMechanicsAdvanceStage stage, const char *message);
const char *connected_mechanics_sim_advance_stage_name(ConnectedMechanicsAdvanceStage stage);
#endif
