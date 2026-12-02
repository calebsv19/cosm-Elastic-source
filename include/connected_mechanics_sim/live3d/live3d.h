#ifndef CMS_LIVE3D_H
#define CMS_LIVE3D_H
#include "connected_mechanics_sim/worker/contact3d.h"
#include "connected_mechanics_sim/review/review3d_types.h"
#include "core_sim.h"
struct ConnectedMechanicsAppContext;
struct ConnectedMechanicsRenderPipelineState;
typedef struct CmsLive3dMaterial { double stretch_n_m,shear_n_m,bending_nm,damping_per_s; } CmsLive3dMaterial;
typedef struct CmsLive3dParams {double speed,stiffness;bool contact,cloth_only;bool adjacent;double offset_m,tangent_mps;bool patch;double gravity_mps2,drop_height_m;bool supported;double placement_x_m,placement_z_m;unsigned contact_substeps;bool material_explicit;CmsLive3dMaterial material;unsigned material_demo;} CmsLive3dParams;
typedef struct CmsLive3dView {bool active,failed;size_t preset;uint64_t windows;CmsLive3dParams params;CmsReview3dSample sample;unsigned triangle,nodes[3],candidates;char feature_key[48];double closing_before,closing_after;double stretch_strain,shear_strain,bend_rad,tip_displacement_m,damping_loss_j,rigid_energy_j,gravity_work_j,support_force_n,penetration_m,correction_work_j,pair_loss_j,system_ledger_j,centre_distance_m;unsigned low_node;char notice[160];} CmsLive3dView;
typedef struct CmsLive3d CmsLive3d;
#define CMS_LIVE3D_BASE_PRESETS 17u
#define CMS_LIVE3D_MATERIAL_PRESETS 12u
#define CMS_LIVE3D_PRESETS (CMS_LIVE3D_BASE_PRESETS+CMS_LIVE3D_MATERIAL_PRESETS)
const char *cms_live3d_stability(CmsLive3dParams);
const char *cms_live3d_demo_purpose(unsigned);
#define CMS_LIVE3D_SUPPORT_MAX 8u
unsigned cms_live3d_support(CmsLive3dParams,unsigned [CMS_LIVE3D_SUPPORT_MAX]);
#define CMS_LIVE3D_EDITS 18u
CmsLive3dMaterial cms_live3d_material(CmsLive3dParams);
void cms_live3d_materialize(CmsLive3dParams *);
bool cms_live3d_material_valid(CmsLive3dParams);
bool cms_live3d_edit_enabled(CmsLive3dParams,unsigned);
unsigned cms_live3d_edit_slot(unsigned);
bool cms_live3d_params_valid(CmsLive3dParams);
bool cms_live3d_initial_save(CmsLive3dParams,const char *);
size_t cms_live3d_library_index(size_t);
const char *cms_live3d_label(size_t);
CmsLive3dParams cms_live3d_params(size_t);
CmsLive3d *cms_live3d_create(CmsLive3dParams);
void cms_live3d_destroy(CmsLive3d *);
bool cms_live3d_tick(CmsLive3d *,int inject);
void cms_live3d_view(const CmsLive3d *,CmsLive3dView *);
bool cms_live3d_save(const CmsLive3d *,const char *);
CmsLive3d *cms_live3d_load(const char *);
bool cms_live3d_select(struct ConnectedMechanicsAppContext *,size_t);
bool cms_live3d_reset(struct ConnectedMechanicsAppContext *);
void cms_live3d_close(struct ConnectedMechanicsAppContext *);
void cms_live3d_advance(struct ConnectedMechanicsAppContext *);
bool cms_live3d_reconfigure(struct ConnectedMechanicsAppContext *,CmsLive3dParams);
void cms_live3d_edit(struct ConnectedMechanicsAppContext *,unsigned);
bool cms_live3d_open(struct ConnectedMechanicsAppContext *,const char *);
#endif
