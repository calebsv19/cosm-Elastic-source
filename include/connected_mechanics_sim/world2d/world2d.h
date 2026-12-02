#ifndef CMS_WORLD2D_H
#define CMS_WORLD2D_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* App-owned, opt-in model. These ceilings bound compilation/storage, not physical
 * qualification. No legacy source/profile selects this backend implicitly. */
#define CMS_WORLD2D_SCHEMA 4U
/* Explicit shared-cap contact model; schema4 retains original edge-cap behavior. */
#define CMS_WORLD2D_SHARED_CAP_SCHEMA 5U
/* Explicit accepted final-microstep observation history; mechanics are v6. */
#define CMS_WORLD2D_HISTORY_SCHEMA 6U
/* Explicit per-object work accounting and counted diagnostic overhead. */
#define CMS_WORLD2D_LEDGER_SCHEMA 7U
#define CMS_WORLD2D_HISTORY_CAPACITY 2048U
#define CMS_WORLD2D_MAX_SUBSTEPS 2048U
#define CMS_WORLD2D_MAX_RIGID 32U
#define CMS_WORLD2D_MAX_SOFT 4U
#define CMS_WORLD2D_MAX_POINTS 1024U
#define CMS_WORLD2D_MAX_CONSTRAINTS 10000U
#define CMS_WORLD2D_MAX_BOUNDARIES 4096U
#define CMS_WORLD2D_MAX_CONTACTS 32768U
#define CMS_WORLD2D_MAX_OBJECTS (CMS_WORLD2D_MAX_RIGID + CMS_WORLD2D_MAX_SOFT)

typedef enum CmsWorld2DKind {
    CMS_WORLD2D_RIGID_DISC = 1, CMS_WORLD2D_RIGID_BOX,
    CMS_WORLD2D_SPRING, CMS_WORLD2D_ROPE, CMS_WORLD2D_STRAND,
    CMS_WORLD2D_CLOTH, CMS_WORLD2D_SOLID
} CmsWorld2DKind;
typedef enum CmsWorld2DConstraintKind {
    CMS_WORLD2D_EDGE = 1, CMS_WORLD2D_TENSION,
    CMS_WORLD2D_BEND, CMS_WORLD2D_TRIANGLE,
    CMS_WORLD2D_PIN, CMS_WORLD2D_ATTACHMENT,
    /* Explicit planar-neo-hookean/v1, not finite-strain 3D plane stress. */
    CMS_WORLD2D_NEO_TRIANGLE
} CmsWorld2DConstraintKind;
typedef struct CmsWorld2DKey { uint64_t object, element; } CmsWorld2DKey;
typedef struct CmsWorld2DObject {
    uint64_t id;
    CmsWorld2DKind kind;
    uint32_t collision_group, collision_mask;
    /* Contact: friction dimensionless, radius in meters. Soft restitution is
     * zero: elastic stored energy owns rebound. Mass kg, inertia kg m^2. */
    double friction, restitution, radius, half_width, half_height, mass;
    double x, y, angle, vx, vy, omega;
    bool fixed, kinematic;
    double force_x_n, force_y_n, torque_nm;
} CmsWorld2DObject;
typedef struct CmsWorld2DPoint {
    CmsWorld2DKey key;
    double x, y, vx, vy, mass;
    bool fixed;
    /* Initial pose and material rest geometry are separate. If omitted, rest
     * coordinates derive from the authored initial pose at compilation. */
    bool explicit_rest;
    double rest_x, rest_y;
    double force_x_n, force_y_n;
} CmsWorld2DPoint;
typedef struct CmsWorld2DBoundary {
    uint64_t object, id;
    CmsWorld2DKey a, b;
} CmsWorld2DBoundary;
typedef struct CmsWorld2DConstraint {
    uint64_t object, id;
    CmsWorld2DConstraintKind kind;
    CmsWorld2DKey point[3];
    uint64_t rigid;
    /* EDGE/TENSION: length m, stiffness N/m, damping N s/m.
     * BEND: rest angle rad, stiffness N m/rad, damping N m s/rad.
     * TRIANGLE: Young modulus Pa, Poisson ratio, thickness m; plane stress, viscosity damping in Pa s.
     * PIN: target world meters. ATTACHMENT: target rigid-local meters.
     * NEO_TRIANGLE: intrinsic 2D logarithmic neo-Hookean energy, same Pa/m
     * coefficient units. E/nu calibrate small-strain plane-stress moduli only;
     * mu=E/(2(1+nu)), lambda=E nu/(1-nu^2), nu>=0. Green-strain viscosity.
     * PIN/ATTACHMENT are exact; no hidden compliance/modulus conversion. */
    double rest, stiffness, damping, young, poisson, thickness, target_x, target_y;
} CmsWorld2DConstraint;
typedef struct CmsWorld2DDefinition {
    uint32_t schema, contact_capacity;
    double gravity_x, gravity_y;
    size_t object_count, point_count, boundary_count, constraint_count;
    const CmsWorld2DObject *objects;
    const CmsWorld2DPoint *points;
    const CmsWorld2DBoundary *boundaries;
    const CmsWorld2DConstraint *constraints;
} CmsWorld2DDefinition;
typedef struct CmsWorld2DStorage {
    size_t source_bytes, state_bytes, rollback_bytes, solver_bytes;
    size_t allocation_bytes, checkpoint_payload_bytes, output_record_capacity;
    size_t dof_count, rigid_count, soft_count;
} CmsWorld2DStorage;
typedef enum CmsWorld2DResult {
    CMS_WORLD2D_OK = 0, CMS_WORLD2D_INVALID, CMS_WORLD2D_CAPACITY,
    CMS_WORLD2D_REFERENCE, CMS_WORLD2D_ALLOCATION, CMS_WORLD2D_UNSUPPORTED,
    CMS_WORLD2D_WORK_LIMIT, CMS_WORLD2D_MOTION_LIMIT, CMS_WORLD2D_NONFINITE,
    CMS_WORLD2D_CONSTRAINT_LIMIT,
    /* Finite geometry outside the declared material domain, not IEEE failure. */
    CMS_WORLD2D_MATERIAL_LIMIT
} CmsWorld2DResult;
typedef struct CmsWorld2DOwner CmsWorld2DOwner;
/* Copied accepted observations from the final microstep of each committed outer
 * tick, not all impacts or all microsteps. Normal points A -> B, tangent is
 * (-ny,nx); impulses are N s, gaps m, velocities m/s. Retention evicts oldest
 * records with an explicit dropped count. Certified heat/work is unavailable. */
typedef struct CmsWorld2DContactRecord {
    uint64_t object_a, object_b, feature_a, feature_b, tick, sequence;
    uint64_t substeps, feature_kind_a, feature_kind_b;
    double normal_x, normal_y, normal_impulse_ns, tangent_impulse_ns, gap_m;
    double normal_velocity_ms, tangent_velocity_ms, target_velocity_ms, friction;
} CmsWorld2DContactRecord;
typedef struct CmsWorld2DContactHistory {
    uint64_t retained, first_sequence, next_sequence, dropped, accepted_tick;
    bool available;
} CmsWorld2DContactHistory;
/* Pages are synchronous copied observations. Unknown schema, offset/capacity
 * and active-frame reads fail without changing output. Max page size is 32. */
bool cms_world2d_contact_history(const CmsWorld2DOwner *,CmsWorld2DContactHistory *);
bool cms_world2d_contact_page(const CmsWorld2DOwner *,size_t,CmsWorld2DContactRecord *,size_t,size_t *);
typedef struct CmsWorld2DStepControls {
    uint32_t substeps;
    uint64_t work_limit;
    double maximum_displacement;
} CmsWorld2DStepControls;
typedef struct CmsWorld2DReport {
    CmsWorld2DResult result;
    uint64_t accepted_tick, attempted_work;
    double accepted_time, kinetic_j, elastic_j, gravity_j, mechanical_j;
    /* Cumulative since compile/restore, in joules; gravity is conservative. */
    double damping_loss_j, integration_defect_j, external_work_j, exact_residual_m;
    /* Signed cumulative discrete contact energy removal, J; not certified heat.
     * Includes inelastic normal loss and Coulomb work. Closure defect separates
     * sampled projection/integration effects, including supported gravity kicks. */
    double contact_loss_j;
    uint64_t contact_count;
    bool energy_available;
} CmsWorld2DReport;
typedef struct CmsWorld2DPointState { double x, y, vx, vy; } CmsWorld2DPointState;
typedef struct CmsWorld2DBodyState {
    double x,y,angle,vx,vy,omega;
    /* Last accepted outer-tick contact/exact-constraint reaction: N s / N m s. */
    double reaction_x_ns,reaction_y_ns,reaction_angular_nms;
} CmsWorld2DBodyState;
/* Instantaneous accepted-state joules. Each soft object owns its nodal kinetic,
 * gravity and authored material terms; rigid objects own translation/rotation
 * kinetic and center gravity. Exact attachments store no elastic energy.
 * No cumulative work/loss partition is inferred. Reads do not allocate or mutate;
 * unknown IDs/nonfinite values preserve output. */
typedef struct CmsWorld2DObjectEnergy {
    double kinetic_j, elastic_j, gravity_j, mechanical_j;
} CmsWorld2DObjectEnergy;
/* Cumulative source-origin accounting, joules. Contact removal is signed and
 * includes inter-object transfer and prescribed-body virtual work, not heat.
 * Exact work is the signed row-applied kinetic change (virtual impulse work for
 * prescribed bodies). The numerical defect excludes that exact work:
 * E-E_initial = external - damping - contact + exact + defect.
 * Summing defect+exact recovers the world integration/projection defect, to
 * floating-point accumulation error. Restore preserves each cumulative field.
 * Failed reads preserve output; active-frame reads reject. */
typedef struct CmsWorld2DObjectLedger {
    double external_work_j, damping_loss_j, contact_loss_j;
    double exact_work_j, integration_defect_j;
} CmsWorld2DObjectLedger;
bool cms_world2d_object_initial_energy(const CmsWorld2DOwner *,uint64_t,double *);
bool cms_world2d_object_ledger(const CmsWorld2DOwner *,uint64_t,CmsWorld2DObjectLedger *);
bool cms_world2d_object_energy(const CmsWorld2DOwner *,uint64_t,CmsWorld2DObjectEnergy *);
/* Last accepted outer-tick generalized impulses applied by contact/exact rows.
 * Excludes material/gravity/authored loads and uncomputed fixed-point holding
 * forces. Soft angular impulse is about the world origin at application;
 * rigid angular impulse is about its instantaneous center. Not a force or a
 * cumulative history. Reads and failures preserve owner/output respectively. */
typedef struct CmsWorld2DObjectReaction {
    double x_ns, y_ns, angular_nms;
} CmsWorld2DObjectReaction;
bool cms_world2d_object_reaction(const CmsWorld2DOwner *,uint64_t,CmsWorld2DObjectReaction *);
bool cms_world2d_body_state(const CmsWorld2DOwner *,uint64_t,CmsWorld2DBodyState *);
/* BE2 implementation entry: materials, exact constraints and external contacts.
 * Unsupported interactions reject, never silently run as
 * disconnected objects. One call consumes one outer core_sim-owned 1/120 tick. */
CmsWorld2DResult cms_world2d_step(CmsWorld2DOwner *, const CmsWorld2DStepControls *, CmsWorld2DReport *);
/* Source7 external instantaneous SI impulse at an accepted boundary. Only a
 * free point outside exact pin/attachment rows is supported. Work is the exact
 * kinetic change in world/object external ledgers; no clock/source/pose change.
 * Unsupported/nonfinite/active-frame calls preserve accepted state. */
/* Atomic velocity/work update for two distinct free points of one object. */
bool cms_world2d_point_pair_external_impulse(CmsWorld2DOwner *,CmsWorld2DKey,
    CmsWorld2DKey,double,double,double,double);
bool cms_world2d_point_external_impulse(CmsWorld2DOwner *,CmsWorld2DKey,double,double);
bool cms_world2d_point_state(const CmsWorld2DOwner *, CmsWorld2DKey, CmsWorld2DPointState *);
bool cms_world2d_report(const CmsWorld2DOwner *, CmsWorld2DReport *);
/* On every failure *output and its accepted contents remain unchanged. Compile
 * returns separately owned data; caller buffers can be released afterwards. */
CmsWorld2DResult cms_world2d_compile(const CmsWorld2DDefinition *, CmsWorld2DOwner **output);
CmsWorld2DResult cms_world2d_replace(const CmsWorld2DDefinition *, CmsWorld2DOwner **owner);
void cms_world2d_destroy(CmsWorld2DOwner *);
/* Single synchronous owner: no allocation at a frame boundary. Step attempts
 * remain observable to that owner until commit; external host readers must run
 * only at its accepted boundary. A later failure rolls back every earlier tick,
 * reaction and cumulative ledger. Attempted-work telemetry remains separate.
 * Nested begin, commit/rollback without begin, source replacement and checkpoint
 * capture/restore during a frame reject without an accepted-state mutation. */
bool cms_world2d_frame_begin(CmsWorld2DOwner *);
bool cms_world2d_frame_commit(CmsWorld2DOwner *);
bool cms_world2d_frame_rollback(CmsWorld2DOwner *);
bool cms_world2d_frame_active(const CmsWorld2DOwner *);
const char *cms_world2d_model(const CmsWorld2DOwner *);
const CmsWorld2DDefinition *cms_world2d_definition(const CmsWorld2DOwner *);
const CmsWorld2DStorage *cms_world2d_storage(const CmsWorld2DOwner *);
bool cms_world2d_point_index(const CmsWorld2DOwner *, CmsWorld2DKey, size_t *);
bool cms_world2d_collision_pair(const CmsWorld2DOwner *, uint64_t, uint64_t);
/* Canonical source persists authored rest; exact checkpoint resumes accepted
 * state only for byte-identical source and build/compiler/model identity. */
bool cms_world2d_source_write(const CmsWorld2DOwner *, unsigned char *, size_t, size_t *);
CmsWorld2DResult cms_world2d_source_read(const unsigned char *, size_t, CmsWorld2DOwner **);
bool cms_world2d_checkpoint_write(CmsWorld2DOwner *, unsigned char *, size_t, size_t *);
bool cms_world2d_checkpoint_restore(CmsWorld2DOwner *, const unsigned char *, size_t);
/* Compile embedded source and restore into a new owner; output unchanged on failure. */
CmsWorld2DResult cms_world2d_checkpoint_open(const unsigned char *,size_t,CmsWorld2DOwner **);
size_t cms_world2d_source_size(const CmsWorld2DOwner *);
bool cms_world2d_source_range(const CmsWorld2DOwner *,size_t,unsigned char *,size_t,size_t *);
#endif
