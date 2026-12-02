#ifndef CMS_SESSION_H
#define CMS_SESSION_H
#include "connected_mechanics_sim/app/app_result.h"
#include "connected_mechanics_sim/session/session_types.h"
typedef struct ConnectedMechanicsSessionRequest {
    ConnectedMechanicsSessionOperation operation;
    ConnectedMechanicsSessionIdentity expected;
    uint64_t ticks;
    const ConnectedMechanicsProjectDocument *source; /* synchronous, borrowed input */
} ConnectedMechanicsSessionRequest;
typedef struct ConnectedMechanicsSessionReceipt {
    ConnectedMechanicsSessionCode code;
    ConnectedMechanicsSessionIdentity before, after;
    ConnectedMechanicsOfflineHorizonReceipt horizon;
    char message[CMS_SESSION_TEXT_CAPACITY];
} ConnectedMechanicsSessionReceipt;
void connected_mechanics_sim_session_initialize(ConnectedMechanicsAppContext *);
ConnectedMechanicsSessionIdentity connected_mechanics_sim_session_identity(const ConnectedMechanicsAppContext *);
bool connected_mechanics_sim_session_identity_equal(ConnectedMechanicsSessionIdentity, ConnectedMechanicsSessionIdentity);
void connected_mechanics_sim_session_note_source(ConnectedMechanicsAppContext *);
void connected_mechanics_sim_session_note_accepted(ConnectedMechanicsAppContext *);
ConnectedMechanicsSessionCapability connected_mechanics_sim_session_capability(const ConnectedMechanicsAppContext *);
bool connected_mechanics_sim_session_read(const ConnectedMechanicsAppContext *, ConnectedMechanicsSessionReadback *);
ConnectedMechanicsSessionQueryReceipt connected_mechanics_sim_session_query(const ConnectedMechanicsAppContext *, ConnectedMechanicsSessionCollection,
    size_t offset, ConnectedMechanicsSessionEntity *rows, size_t capacity);
ConnectedMechanicsSessionQueryReceipt connected_mechanics_sim_session_selected(const ConnectedMechanicsAppContext *, ConnectedMechanicsSessionEntityId, ConnectedMechanicsSessionEntity *);
ConnectedMechanicsSessionReceipt connected_mechanics_sim_session_execute(ConnectedMechanicsAppContext *, const ConnectedMechanicsSessionRequest *);
/* Owner hooks used by existing editor/project adapters. No queue or UI pointers move. */
ConnectedMechanicsResult connected_mechanics_sim_session_reset_runtime(ConnectedMechanicsAppContext *);
bool connected_mechanics_sim_session_select_preset(ConnectedMechanicsAppContext *, bool scalable, size_t index);
void connected_mechanics_sim_session_profile_note(ConnectedMechanicsAppContext *, ConnectedMechanicsSessionProfileStage, uint64_t start_ns);
const char *connected_mechanics_sim_session_profile_name(ConnectedMechanicsSessionProfileStage);
#endif
