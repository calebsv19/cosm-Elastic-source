#ifndef CMS_LIVE3D_INTERNAL_H
#define CMS_LIVE3D_INTERNAL_H
#include "connected_mechanics_sim/live3d/live3d.h"
#include "core_sim_progress.h"
typedef struct CmsLive3dSupportStats {double correction_work_j,pair_loss_j,upward_impulse_ns,penetration_m,gap_m;unsigned responses;} CmsLive3dSupportStats;
struct CmsLive3d {
 CmsLive3dParams params;CmsCloth3dWorld cloth;CmsContact3dSphere sphere;CmsContact3dResult contact;
 char contact_failure[120];unsigned triangle,candidates;char feature_key[48];
 CmsContact3dStatus (*query)(const CmsContact3dSphere *,const CmsContact3dTriangle *,CmsContact3dGeometry *);
 void *library;CmsContact3dStatus (*exchange)(CmsContact3dSphere *,CmsCloth3dWorld *,uint32_t,bool,int,CmsContact3dResult *);
 CoreSimParticipantSchedule participants[2];CoreSimSchedule schedule;uint64_t order[2];CoreSimChannelDesc channel;CoreSimJointPlan plan;CoreSimJointProgress progress;
 double correction_work_j,pair_loss_j;CmsLive3dSupportStats support_stats;
 bool failed;char notice[160];
};
CmsContact3dStatus cms_live3d_contact(CmsLive3d *,CmsContact3dSphere *,CmsCloth3dWorld *,int,bool,CmsContact3dResult *,unsigned *,unsigned *,char [48]);
void cms_live3d_feature(const CmsCloth3dWorld *,unsigned,const CmsContact3dGeometry *,char [48]);
bool cms_live3d_boundary_valid(const CmsCloth3dWorld *);
bool cms_live3d_boundary(CmsCloth3dWorld *,bool);
bool cms_live3d_cloth_write(const CmsLive3d *,unsigned char *,size_t,size_t *);
bool cms_live3d_supported_step(CmsLive3d *,CmsContact3dSphere *,CmsCloth3dWorld *,int,CmsContact3dResult *,unsigned *,unsigned *,char [48],CmsLive3dSupportStats *);
bool cms_live3d_example_boundary(CmsCloth3dWorld *,bool);
void cms_live3d_example_source(CmsLive3dParams,CmsCloth3dSource *);
CmsLive3dParams cms_live3d_example_params(size_t);
struct cJSON;
bool cms_live3d_decode_params(const struct cJSON *,bool,bool,bool,bool,bool,bool,CmsLive3dParams *);
bool cms_live3d_unique_keys(const struct cJSON *);
CoreSimJointCandidate cms_live3d_candidate(const CmsLive3d *,uint64_t);
bool cms_live3d_flight(const CmsContact3dSphere *,double,double,CmsContact3dSphere *);
double cms_live3d_system_ledger(const CmsLive3d *);
bool cms_live3d_valid(const CmsLive3d *);
#endif
