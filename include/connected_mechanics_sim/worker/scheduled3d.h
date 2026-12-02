#ifndef CMS_SCHEDULED3D_H
#define CMS_SCHEDULED3D_H
#include "connected_mechanics_sim/worker/contact3d.h"
#define CMS_SCHEDULED3D_PROFILE "sphere_patch_scheduled_v1"
/* Serialized, single-owner API. Failure preserves accepted state and outputs.
 * Clock domain 3, 120 ticks/s; Ball 60Hz, CMS 120Hz, exchange 60Hz.
 * One nominated triangle (10), zero gravity and a maximum 0.2s horizon. */
void *cms_s3_create(int enabled,unsigned windows);
void cms_s3_destroy(void *);
int cms_s3_advance(void *,int fail_phase,CmsContact3dResult *out);
const char *cms_s3_failure(void *);
int cms_s3_read(void *,char *,size_t);
int cms_s3_state(void *,CmsContact3dSphere *,unsigned *accepted);
size_t cms_s3_checkpoint(void *,void *,size_t);
/* Host must verify the whole recovery envelope digest and exact build identity.
 * Native admission validates fixed source, clocks and bounded physical state.
 * Restores progress metadata without replaying physics. Output owner unchanged
 * on refusal. Not a sealed or independently verified result format. */
int cms_s3_restore(void *,unsigned accepted,const CmsContact3dSphere *,const void *,size_t);
#endif
