#ifndef CMS_SESSION_TYPES_H
#define CMS_SESSION_TYPES_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "connected_mechanics_sim/runtime/advance_types.h"
#include "connected_mechanics_sim/runtime/time_types.h"
#include "connected_mechanics_sim/runtime/command_types.h"
#define CMS_SESSION_TEXT_CAPACITY 128u
/* IDs/counters are local to an owning process. Entity IDs expire on source
 * replacement; no index claims stability across topology edits. */
typedef struct ConnectedMechanicsSessionIdentity {
    uint64_t session_id, run_id, source_revision, accepted_revision;
} ConnectedMechanicsSessionIdentity;
typedef enum ConnectedMechanicsSessionBackend { CMS_SESSION_STATIC, CMS_SESSION_SMALL,
    CMS_SESSION_RIGID, CMS_SESSION_MIXED, CMS_SESSION_CLOTH, CMS_SESSION_SURFACE3D, CMS_SESSION_WORLD2D, CMS_SESSION_LIVE3D } ConnectedMechanicsSessionBackend;
typedef enum ConnectedMechanicsSessionCode { CMS_SESSION_OK, CMS_SESSION_INVALID, CMS_SESSION_STALE,
    CMS_SESSION_UNSUPPORTED, CMS_SESSION_BLOCKED, CMS_SESSION_FAILED } ConnectedMechanicsSessionCode;
typedef enum ConnectedMechanicsSessionOperation { CMS_SESSION_PLAY, CMS_SESSION_PAUSE, CMS_SESSION_STEP,
    CMS_SESSION_HORIZON, CMS_SESSION_RESET, CMS_SESSION_APPLY_DRAFT,
    CMS_SESSION_VALIDATE_SOURCE, CMS_SESSION_APPLY_SOURCE } ConnectedMechanicsSessionOperation;
typedef enum ConnectedMechanicsSessionProfileStage { CMS_PROFILE_CHECKPOINT, CMS_PROFILE_SOLVE,
    CMS_PROFILE_PUBLICATION, CMS_PROFILE_UPDATE, CMS_PROFILE_DERIVE,
    CMS_PROFILE_PRESENT, CMS_PROFILE_STAGE_COUNT } ConnectedMechanicsSessionProfileStage;
typedef struct ConnectedMechanicsSessionTiming { uint64_t samples, total_ns, last_ns, maximum_ns; } ConnectedMechanicsSessionTiming;
typedef struct ConnectedMechanicsSessionState {
    uint64_t session_id, run_id, accepted_revision;
    bool initialized;
    char fault[CMS_SESSION_TEXT_CAPACITY];
    ConnectedMechanicsSessionTiming timings[CMS_PROFILE_STAGE_COUNT];
} ConnectedMechanicsSessionState;
typedef struct ConnectedMechanicsSessionCapability {
    ConnectedMechanicsSessionBackend backend;
    bool play, step, reset, apply_source, edit_draft, exact_horizon;
    size_t point_capacity, body_capacity, connection_capacity, constraint_capacity, joint_capacity;
    uint64_t maximum_horizon_ticks;
    uint32_t source_version, contact_mode;
    char backend_name[32], profile[64], restriction[CMS_SESSION_TEXT_CAPACITY];
    char calibration[CMS_SESSION_TEXT_CAPACITY];
} ConnectedMechanicsSessionCapability;
typedef struct ConnectedMechanicsSessionMetric {
    double value;
    bool available;
    char units[16], reason[96];
} ConnectedMechanicsSessionMetric;
typedef struct ConnectedMechanicsSessionReadback {
    ConnectedMechanicsSessionIdentity identity;
    ConnectedMechanicsSessionCapability capability;
    uint64_t accepted_tick, render_sequence, published_cloth_step, draft_token;
    double accepted_time_seconds;
    bool paused, draft_active;
    ConnectedMechanicsRunState run_state;
    ConnectedMechanicsFrameStage presentation_fault;
    ConnectedMechanicsAdvanceDiagnostics advance;
    ConnectedMechanicsTimeDiagnostics time;
    ConnectedMechanicsSessionTiming timings[CMS_PROFILE_STAGE_COUNT];
    ConnectedMechanicsSessionMetric energy, maximum_residual, maximum_penetration, active_contacts;
    ConnectedMechanicsSessionMetric family_residuals[6]; /* cloth: stretch/shear/bend; small: pin/distance/area/tension/angle */
    char fault[CMS_SESSION_TEXT_CAPACITY], recovery[96];
} ConnectedMechanicsSessionReadback;
typedef enum ConnectedMechanicsSessionCollection { CMS_SESSION_ENTITIES, CMS_SESSION_LINKS,
    CMS_SESSION_CONTACTS } ConnectedMechanicsSessionCollection;
typedef enum ConnectedMechanicsSessionEntityKind { CMS_ENTITY_POINT, CMS_ENTITY_BODY, CMS_ENTITY_SPRING,
    CMS_ENTITY_CONSTRAINT, CMS_ENTITY_JOINT, CMS_ENTITY_ATTACHMENT } ConnectedMechanicsSessionEntityKind;
typedef struct ConnectedMechanicsSessionEntityId {
    uint64_t session_id, source_revision;
    ConnectedMechanicsSessionEntityKind kind;
    size_t index;
} ConnectedMechanicsSessionEntityId;
typedef struct ConnectedMechanicsSessionEntity {
    ConnectedMechanicsSessionEntityId id, endpoints[4];
    size_t endpoint_count;
    char name[64], family[32];
    ConnectedMechanicsSessionMetric x, y, z, velocity_x, velocity_y, velocity_z, mass, angle, rest, compliance, residual;
    bool fixed;
} ConnectedMechanicsSessionEntity;
typedef struct ConnectedMechanicsSessionQueryReceipt {
    ConnectedMechanicsSessionCode code;
    ConnectedMechanicsSessionIdentity identity;
    uint64_t accepted_tick;
    double accepted_time_seconds;
    size_t total, returned;
    bool truncated, available;
    char reason[96];
} ConnectedMechanicsSessionQueryReceipt;
#endif
