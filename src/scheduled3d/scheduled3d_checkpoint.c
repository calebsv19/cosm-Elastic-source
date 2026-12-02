#include "scheduled3d_internal.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
size_t cms_s3_checkpoint(void *p,void *bytes,size_t capacity)
{
 CmsS3 *o=p;size_t n=0;
 unsigned char scratch[32768];
 if(!o||!cms_s3_clocks_valid(o)||!cms_c3_checkpoint_write(&o->cloth,bytes?bytes:scratch,bytes?capacity:sizeof(scratch),&n))return 0;
 return n;
}
int cms_s3_restore(void *p,unsigned accepted,const CmsContact3dSphere *s,const void *bytes,size_t n)
{
 CmsS3 *o=p;if(!o||!s||!bytes||accepted>o->windows||n>32768||
  !cms_c3_finite(s->position)||!cms_c3_finite(s->velocity)||cms_c3_length(s->velocity)>5||
  fabs(s->position.x)>10||fabs(s->position.y)>10||fabs(s->position.z)>10||s->mass!=1||s->radius!=.05)return 0;
 CmsS3 *candidate=cms_s3_create(o->enabled,o->windows);if(!candidate)return 0;
 size_t length=0;int ok=0;char source[4096],restored[4096];
 if(!cms_c3_source_write(&candidate->cloth.source,source,sizeof(source),&length)||
 !cms_c3_checkpoint_read(bytes,n,&candidate->cloth)||
 !cms_c3_source_write(&candidate->cloth.source,restored,sizeof(restored),&length)||strcmp(source,restored))goto done;
 candidate->sphere=*s;candidate->ball_steps=accepted;candidate->cms_ticks=(uint64_t)accepted*2;
 for(unsigned i=0;i<accepted;i++){
  CoreSimJointProgress progress;if(!cms_s3_next_progress(candidate,&progress,0))goto done;
  candidate->progress=progress;
 }
 if(!cms_s3_clocks_valid(candidate))goto done;
 o->ball_steps=candidate->ball_steps;o->cms_ticks=candidate->cms_ticks;
 o->sphere=candidate->sphere;o->cloth=candidate->cloth;o->progress=candidate->progress;o->failure="none";ok=1;
done:cms_s3_destroy(candidate);return ok;
}
int cms_s3_state(void *p,CmsContact3dSphere *sphere,unsigned *accepted)
{
 CmsS3 *o=p;if(!o||!sphere||!accepted||!cms_s3_clocks_valid(o))return 0;
 *sphere=o->sphere;*accepted=(unsigned)o->progress.completed_windows;return 1;
}
int cms_s3_read(void *p,char *out,size_t capacity)
{
 CmsS3 *o=p;if(!o||!out||!cms_s3_clocks_valid(o))return 0;
 char buffer[16384];size_t used=0;
#define ADD(...) do{int n=snprintf(buffer+used,sizeof(buffer)-used,__VA_ARGS__);if(n<0||(size_t)n>=sizeof(buffer)-used)return 0;used+=(size_t)n;}while(0)
 uint64_t w=o->progress.completed_windows;
 ADD("{\"accepted_windows\":%llu,\"accepted_tick\":%llu,\"ticks_per_second\":120,\"ball_steps\":%llu,\"cms_ticks\":%llu,\"cms_substeps\":%llu,\"cms_time_s\":%.17g,\"sphere\":{\"position_m\":[%.17g,%.17g,%.17g],\"velocity_mps\":[%.17g,%.17g,%.17g],\"mass_kg\":1,\"radius_m\":0.05},\"joint\":{\"candidate_id\":%llu,\"predecessor_id\":%llu,\"ball_checkpoint_ref\":%llu,\"cms_checkpoint_ref\":%llu,\"transfer_count\":%llu},\"cloth\":{\"positions_m\":[",
 (unsigned long long)w,(unsigned long long)(w*2),(unsigned long long)o->ball_steps,(unsigned long long)o->cms_ticks,
 (unsigned long long)o->cloth.steps,o->cloth.time_s,o->sphere.position.x,o->sphere.position.y,o->sphere.position.z,
 o->sphere.velocity.x,o->sphere.velocity.y,o->sphere.velocity.z,
 (unsigned long long)o->progress.accepted.candidate_id,(unsigned long long)o->progress.accepted.expected_predecessor_id,
 (unsigned long long)o->progress.accepted.checkpoints[0].checkpoint_ref,(unsigned long long)o->progress.accepted.checkpoints[1].checkpoint_ref,
 (unsigned long long)o->progress.accepted.transfer_count);
 for(unsigned i=0;i<o->cloth.point_count;i++){CmsVec3 v=o->cloth.position[i];ADD("%s[%.17g,%.17g,%.17g]",i?",":"",v.x,v.y,v.z);}
 ADD("],\"velocities_mps\":[");
 for(unsigned i=0;i<o->cloth.point_count;i++){CmsVec3 v=o->cloth.velocity[i];ADD("%s[%.17g,%.17g,%.17g]",i?",":"",v.x,v.y,v.z);}
 ADD("],\"external_work_j\":%.17g,\"energy_j\":%.17g,\"ledger_residual_j\":%.17g}}",o->cloth.diagnostics.external_work_j,o->cloth.diagnostics.total_j,o->cloth.diagnostics.ledger_residual_j);
 if(used+1>capacity)return 0;memcpy(out,buffer,used+1);return 1;
#undef ADD
}
