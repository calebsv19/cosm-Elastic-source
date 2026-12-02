#ifndef CMS_WORLD2D_INTERNAL_H
#define CMS_WORLD2D_INTERNAL_H
#include "connected_mechanics_sim/world2d/world2d.h"
/* One owned allocation, no process-global solver memory. Accepted, candidate and
 * frame rollback have distinct storage. Matrix-free vectors scale with DOFs. */
typedef struct CmsWorld2DKinematics { double x, y, angle, vx, vy, omega; } CmsWorld2DKinematics;
_Static_assert(3U*(CMS_WORLD2D_MAX_POINTS+CMS_WORLD2D_MAX_OBJECTS)<=UINT16_MAX,"Contact DOF carrier must cover every admitted slot");
typedef struct CmsWorld2DRow {
    uint16_t dof[12];
    uint32_t count;
    double normal[12], tangent[12], impulse, tangent_impulse, target, friction, gap;
    uint64_t object_a, object_b, feature_a, feature_b;
    unsigned feature_kind_a, feature_kind_b; /* 0 rigid, 1 edge, 2 vertex */
} CmsWorld2DRow;
typedef struct CmsWorld2DBoundaryVertex {
    size_t neighbor[2];
    unsigned count;
} CmsWorld2DBoundaryVertex;
typedef struct CmsWorld2DCompiledConstraint {
    size_t point[3], rigid;
    double inverse_rest[4], rest_area;
} CmsWorld2DCompiledConstraint;
typedef struct CmsWorld2DHistoryState { uint64_t start, count, next, dropped; } CmsWorld2DHistoryState;
typedef struct CmsWorld2DFrameSnapshot {
    uint64_t tick, contact_count;
    double time, damping_loss_j, integration_defect_j, external_work_j, contact_loss_j;
    double body_impulse[CMS_WORLD2D_MAX_OBJECTS][3];
    CmsWorld2DObjectLedger ledger[CMS_WORLD2D_MAX_OBJECTS];
} CmsWorld2DFrameSnapshot;
struct CmsWorld2DOwner {
    CmsWorld2DDefinition source;
    CmsWorld2DStorage storage;
    CmsWorld2DObject *objects;
    CmsWorld2DPoint *points;
    CmsWorld2DBoundary *boundaries;
    CmsWorld2DConstraint *constraints;
    CmsWorld2DCompiledConstraint *compiled;
    CmsWorld2DBoundaryVertex *boundary_vertex;
    CmsWorld2DKinematics *accepted, *candidate, *rollback;
    /* All-object row impulses; soft angular component is about world origin. */
    double body_impulse[CMS_WORLD2D_MAX_OBJECTS][3], candidate_body_impulse[CMS_WORLD2D_MAX_OBJECTS][3];
    CmsWorld2DObjectLedger ledger[CMS_WORLD2D_MAX_OBJECTS], candidate_ledger[CMS_WORLD2D_MAX_OBJECTS];
    double initial_object_energy[CMS_WORLD2D_MAX_OBJECTS];
    double *vectors;
    unsigned char *source_wire, *checkpoint_wire;
    CmsWorld2DRow *contacts;
    uint64_t accepted_tick, attempted_work, work_limit, contact_count;
    size_t candidate_contact_count;
    bool contact_enabled, frame_active;
    CmsWorld2DFrameSnapshot frame;
    CmsWorld2DContactRecord *history, *history_rollback;
    CmsWorld2DHistoryState history_state, history_frame;
    double contact_loss_j, candidate_contact_loss_j;
    double initial_mechanical_j, accepted_time, damping_loss_j, integration_defect_j, candidate_damping_loss_j;
    double external_work_j, candidate_external_work_j;
};
CmsWorld2DResult cms_world2d_history_prepare(CmsWorld2DOwner *,uint32_t);
void cms_world2d_history_commit(CmsWorld2DOwner *,uint32_t);
bool cms_world2d_history_record_valid(const CmsWorld2DOwner *,const CmsWorld2DContactRecord *,uint64_t);
bool cms_world2d_object_energies(const CmsWorld2DOwner *,const CmsWorld2DKinematics *,double *);
bool cms_world2d_material_energies(const CmsWorld2DOwner *,const CmsWorld2DKinematics *,double *);
void cms_world2d_ledger_contact_begin(CmsWorld2DOwner *);
void cms_world2d_ledger_contact_end(CmsWorld2DOwner *);
bool cms_world2d_ledger_prepare(CmsWorld2DOwner *);
bool cms_world2d_ledger_valid(const CmsWorld2DOwner *,const CmsWorld2DKinematics *,const CmsWorld2DObjectLedger *,double,double,double,double);
size_t cms_world2d_object_index(const CmsWorld2DOwner *, uint64_t);
bool cms_world2d_material_object_energy(const CmsWorld2DOwner *, const CmsWorld2DKinematics *, uint64_t, double *);
CmsWorld2DResult cms_world2d_material_failure(const CmsWorld2DOwner *,const CmsWorld2DKinematics *);
bool cms_world2d_material_supported(const CmsWorld2DOwner *);
bool cms_world2d_material_energy(const CmsWorld2DOwner *, const CmsWorld2DKinematics *, double *);
bool cms_world2d_material_forces(CmsWorld2DOwner *);
bool cms_world2d_material_damp(CmsWorld2DOwner *, double, bool);
/* Transient topology lookup for exact-coordinate viscous channels. */
typedef struct CmsWorld2DDampingMap { size_t exact[CMS_WORLD2D_MAX_POINTS]; unsigned attachments[CMS_WORLD2D_MAX_OBJECTS]; } CmsWorld2DDampingMap;
bool cms_world2d_exact_damping_map(CmsWorld2DOwner *,CmsWorld2DDampingMap *);
bool cms_world2d_exact_damping_channel(CmsWorld2DOwner *,const CmsWorld2DDampingMap *,size_t,size_t,const double [3][2],double,double,bool *);
size_t cms_world2d_source_bytes(const CmsWorld2DDefinition *);
bool cms_world2d_source_encode(CmsWorld2DOwner *);
double cms_world2d_exact_residual(const CmsWorld2DOwner *,const CmsWorld2DKinematics *,bool);
bool cms_world2d_exact_project(CmsWorld2DOwner *,double,bool);
/* Fixed232-byte checkpoint identity; overlong model refuses before output writes. */
bool cms_world2d_checkpoint_identity(const CmsWorld2DOwner *,const char *,unsigned char *);
#endif
