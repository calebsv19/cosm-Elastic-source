#ifndef CMS_S3_INTERNAL_H
#define CMS_S3_INTERNAL_H
#include "connected_mechanics_sim/worker/scheduled3d.h"
#include "core_sim_progress.h"
typedef struct CmsS3 {
 uint64_t ball_steps,cms_ticks;
 int enabled;unsigned windows;const char *failure;
 CmsContact3dSphere sphere;CmsCloth3dWorld cloth;
 CoreSimParticipantSchedule participants[2];CoreSimSchedule schedule;
 uint64_t order[2];CoreSimChannelDesc channel;CoreSimJointPlan plan;
 CoreSimJointProgress progress;
} CmsS3;
int cms_s3_next_progress(CmsS3 *,CoreSimJointProgress *,int corrupt);
int cms_s3_clocks_valid(const CmsS3 *);
#endif
