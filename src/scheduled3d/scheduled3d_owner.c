#include "scheduled3d_internal.h"
#include "physics/rigid3d/rigid_body_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"
#include <math.h>
#include <stdlib.h>
int cms_s3_clocks_valid(const CmsS3 *o)
{
 uint64_t n=o->progress.completed_windows,t=n*2;
 return n<=o->windows&&o->ball_steps==n&&o->cms_ticks==t&&o->cloth.steps==t*o->cloth.source.substeps&&
  fabs(o->cloth.time_s-(double)t/120)<1e-12&&
  o->progress.accepted.checkpoints[0].time.ticks==t&&
  o->progress.accepted.checkpoints[1].time.ticks==t&&
  core_sim_joint_progress_validate(&o->plan,&o->progress)==CORE_SIM_JOINT_OK;
}
void *cms_s3_create(int enabled,unsigned windows)
{
 if((enabled!=0&&enabled!=1)||windows<1||windows>12)return NULL;
 CmsS3 *o=calloc(1,sizeof(*o));if(!o)return NULL;
 o->enabled=enabled;o->windows=windows;o->failure="none";
 CoreSimTimebase b;if(core_sim_timebase_make(3,120,&b)!=CORE_SIM_TIME_OK)goto fail;
 o->participants[0]=(CoreSimParticipantSchedule){1,{b,2}};
 o->participants[1]=(CoreSimParticipantSchedule){2,{b,1}};
 if(core_sim_schedule_init(3,(CoreSimTimeInterval){{b,0},{b,windows*2}},
  (CoreSimDuration){b,2},o->participants,2,&o->schedule)!=CORE_SIM_SCHEDULE_OK)goto fail;
 o->order[0]=1;o->order[1]=2;
 o->channel=(CoreSimChannelDesc){.semantic_version=1,.plan_id=3,.channel_id=1,
  .producer_id=1,.consumer_id=2,.quantity_id=1,.unit_id=1,.spatial_support_id=10,
  .adapter_id=3,.profile_id=3,.kind=CORE_SIM_TEMPORAL_DISCRETE,
  .policy=CORE_SIM_POLICY_EXACT,.max_age={b,0}};
 o->plan=(CoreSimJointPlan){1,0,3,&o->schedule,enabled?&o->channel:NULL,
  enabled?1:0,o->order,2};
 CoreSimCheckpoint initial[2]={{1,1,{b,0},1},{2,2,{b,0},2}};
 if(core_sim_joint_init(&o->plan,1,1,initial,2,&o->progress)!=CORE_SIM_JOINT_OK)goto fail;
 CmsCloth3dSource s;cms_c3_source_default(&s,0);s.grid=5;s.orientation=1;s.anchors=2;
 s.wave_m=0;s.span_m=1;s.density_kg_m2=8;s.drag_per_s=0;s.gravity_m_s2=(CmsVec3){0};
 if(!cms_c3_compile(&s,&o->cloth))goto fail;
 CmsVec3 p={0};for(unsigned i=0;i<3;i++)p=cms_c3_add(p,cms_c3_scale(o->cloth.position[o->cloth.triangles[10].v[i]],1.0/3));
 o->sphere=(CmsContact3dSphere){.position=cms_c3_add(p,(CmsVec3){0,.0535,0}),
  .velocity={0,-.1,0},.mass=1,.radius=.05};
 return o;
fail:free(o);return NULL;
}
void cms_s3_destroy(void *p){free(p);}
const char *cms_s3_failure(void *p){return p?((CmsS3 *)p)->failure:"owner_unavailable";}
int cms_s3_next_progress(CmsS3 *o,CoreSimJointProgress *out,int corrupt)
{
 uint64_t w=o->progress.completed_windows;CoreSimWindowSteps a,b;
 if(core_sim_schedule_window_steps(&o->schedule,1,w,&a)!=CORE_SIM_SCHEDULE_OK||
 core_sim_schedule_window_steps(&o->schedule,2,w,&b)!=CORE_SIM_SCHEDULE_OK)return 0;
 CoreSimJointCandidate c={.semantic_version=1,.plan_id=3,.plan_ref=3,
 .candidate_id=w+2,.expected_predecessor_id=o->progress.accepted.candidate_id,
 .window_index=w,.validation_ref=w+2,.checkpoint_count=2};
 c.checkpoints[0]=(CoreSimCheckpoint){1,3+2*w,a.window.end,3+2*w};
 c.checkpoints[1]=(CoreSimCheckpoint){2,4+2*w,b.window.end,4+2*w};
 if(o->enabled){
  c.transfer_count=1;CoreSimJointTransfer *t=&c.transfers[0];
  t->lower=(CoreSimExchangeRecord){.semantic_version=1,.plan_id=3,.channel_id=1,
   .window_index=w,.sequence=w+1,.checkpoint_ref=c.checkpoints[0].checkpoint_ref,
   .payload_ref=w+1,.kind=CORE_SIM_TEMPORAL_DISCRETE,.checkpoint_time=a.window.end,
   .support.point=a.window.end};
  t->request=a.window.end;t->consumer_checkpoint_ref=c.checkpoints[1].checkpoint_ref;t->validation_ref=w+1;
 }
 if(corrupt)c.validation_ref=0;
 return core_sim_joint_accept(&o->plan,&o->progress,&c,out)==CORE_SIM_JOINT_OK;
}
int cms_s3_advance(void *p,int fail,CmsContact3dResult *out)
{
 CmsS3 *o=p;if(!o||!out||fail<0||fail>6)return 0;
 o->failure="window_unavailable";
 if(!cms_s3_clocks_valid(o)||o->progress.completed_windows>=o->windows)return 0;
 /* No pointer-bearing owner copy: candidate contains physical participant values
  * only. Borrowed core_sim schedule/plan stay frozen in the original owner. */
 CmsCloth3dWorld *cloth=malloc(sizeof(*cloth));if(!cloth){o->failure="allocation_refused";return 0;}
 *cloth=o->cloth;CmsContact3dSphere sphere=o->sphere;CmsContact3dResult result={.enabled=o->enabled!=0};
 CoreSimWindowSteps a,b;CoreSimJointProgress progress;
 if(core_sim_schedule_window_steps(&o->schedule,1,o->progress.completed_windows,&a)!=CORE_SIM_SCHEDULE_OK||
 core_sim_schedule_window_steps(&o->schedule,2,o->progress.completed_windows,&b)!=CORE_SIM_SCHEDULE_OK)goto done;
 o->failure="ball_stage_refused";
 for(uint64_t i=0;i<a.step_count;i++){
  BallRigidBody3D body;
  if(!ball_rigid_body_init_dynamic_3d(&body,1,ball_collision_shape_3d_sphere(sphere.radius),
   (BallCollisionVec3){sphere.position.x,sphere.position.y,sphere.position.z},
   (BallCollisionVec3){sphere.velocity.x,sphere.velocity.y,sphere.velocity.z},sphere.mass,
   ball_rigid_body_material_3d(0,0)))goto done;
  /* App adapter's explicit zero-force flight; native Ball geometry/body guards.
   * No CMS equation enters this participant and no angular motion is enabled. */
  body.position_m=ball_collision_geometry_vec3_add(body.position_m,
   ball_collision_geometry_vec3_scale(body.velocity_mps,1.0/60));
  if(!ball_rigid_body_validate_3d(&body))goto done;
  sphere.position=(CmsVec3){body.position_m.x,body.position_m.y,body.position_m.z};
 }
 if(fail==1){o->failure="injected_after_ball_stage";goto done;}
 o->failure="cms_stage_refused";
 for(uint64_t i=0;i<b.step_count;i++)if(!cms_c3_tick(cloth,1.0/120))goto done;
 if(fail==2){o->failure="injected_after_cms_stage";goto done;}
 o->failure="contact_bridge_refused";
 if(o->enabled){
  CmsContact3dStatus status=cms_contact3d_world_exchange(&sphere,cloth,10,true,fail==6?3:0,&result);
  if(status!=CMS_CONTACT3D_OK){
   static const char *const notices[]={"none","contact_input_refused","contact_degenerate_triangle","contact_ambiguous_normal","contact_native_response_refused","contact_motion_or_evidence_limit","injected_inside_contact_stage"};
   o->failure=notices[(unsigned)status<=6?(unsigned)status:4];goto done;
  }
 }
 if(fail==3||fail==6){o->failure="injected_after_contact_stage";goto done;}
 o->failure="joint_acceptance_refused";
 if(!cms_s3_next_progress(o,&progress,fail==5)||fail==4)goto done;
 /* Every operation that can fail precedes these value commits. */
 o->sphere=sphere;o->cloth=*cloth;o->ball_steps+=a.step_count;o->cms_ticks+=b.step_count;o->progress=progress;*out=result;o->failure="none";free(cloth);return 1;
done:free(cloth);return 0;
}
