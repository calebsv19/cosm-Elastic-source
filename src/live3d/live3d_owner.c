#include "live3d_internal.h"
#include "connected_mechanics_sim/surface/surface.h"
#include <dlfcn.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if !defined(CMS_LIVE3D_LIBRARY) || !defined(CMS_LIVE3D_NATIVE_SHA)
#error "The Elastic build must bind its source-built Live 3D library."
#endif
size_t cms_live3d_library_index(size_t row){return row>=CMS_LIVE3D_PRESETS?CMS_LIVE3D_PRESETS:row<CMS_LIVE3D_BASE_PRESETS?(row<3?14+row:row-3):row;}
const char *cms_live3d_label(size_t i){static const char *const labels[]={"Sphere + cloth: contact on","Sphere + cloth: contact off","Sphere + cloth: faster impact","Sphere + cloth: softer patch","Hanging cloth: gravity + settling","Adjacent faces: cross seam +","Adjacent faces: cross seam -","Adjacent faces: contact off","Small patch: cross +","Small patch: cross -","Small patch: contact off","Gravity limit: Earth","Gravity limit: contact off","Gravity limit: gentle","Supported ball: centre","Supported ball: offset","Supported ball: contact off","Stretch: compliant tension","Stretch: firm tension","Shear: compliant racking","Shear: firm racking","Bending: flexible cantilever","Bending: firm cantilever","Damping: free motion / zero","Damping: free motion / drag","Support: material baseline","Support: firmer shear","Limit: softer stretch","Limit: zero damping"};return i<CMS_LIVE3D_PRESETS?labels[i]:NULL;}
CmsLive3dParams cms_live3d_params(size_t i){
 if(i>=17&&i<CMS_LIVE3D_PRESETS)return cms_live3d_example_params(i);
 if(i>=14)return (CmsLive3dParams){.speed=.02,.stiffness=1,.contact=i!=16,.patch=true,.gravity_mps2=9.81,.drop_height_m=.01,.supported=true,.placement_x_m=i==15?.04:0,.placement_z_m=0,.contact_substeps=64};
 if(i>=11)return (CmsLive3dParams){.speed=.02,.stiffness=1,.contact=i!=12,.patch=true,.gravity_mps2=i==13?1.62:9.81,.drop_height_m=.01};
 return (CmsLive3dParams){.speed=i>=5?.02:i==2?.3:.1,.stiffness=i==3?.5:1,.contact=i!=1&&i!=7&&i!=10,.cloth_only=i==4,.adjacent=i>=5&&i<8,.offset_m=i>=8?(i==9?.18:-.18):i>=5?(i==6?.04:-.04):0,.tangent_mps=i>=5?(i==6||i==9?-.15:.15):0,.patch=i>=8};
}
static bool native(CmsLive3d *o){
 const char *path=getenv("CONNECTED_MECHANICS_LIVE3D_LIBRARY");if(!path)path=CMS_LIVE3D_LIBRARY;
 FILE *f=fopen(path,"rb");if(!f)return false;unsigned char *data=malloc(4194305);if(!data){fclose(f);return false;}
 size_t n=fread(data,1,4194305,f);bool ok=n>0&&n<=4194304&&!ferror(f)&&feof(f);fclose(f);char sha[65];cms_surface_sha256(data,n,sha);free(data);if(!ok||strcmp(sha,CMS_LIVE3D_NATIVE_SHA))return false;
 o->library=dlopen(path,RTLD_NOW|RTLD_LOCAL);if(!o->library)return false;
 void *symbol=dlsym(o->library,"cms_contact3d_world_exchange");_Static_assert(sizeof(symbol)==sizeof(o->exchange),"native function pointer size");memcpy(&o->exchange,&symbol,sizeof(symbol));symbol=dlsym(o->library,"cms_contact3d_query");memcpy(&o->query,&symbol,sizeof(symbol));return o->exchange!=NULL&&o->query!=NULL;
}
CmsLive3d *cms_live3d_create(CmsLive3dParams p){
 if(!cms_live3d_params_valid(p))return NULL;
 CmsLive3d *o=calloc(1,sizeof(*o));if(!o)return NULL;o->params=p;
 if(!p.cloth_only&&!native(o))goto fail;
 CmsCloth3dSource s;cms_c3_source_default(&s,0);
 if(!p.cloth_only){s.grid=5;s.orientation=1;s.anchors=2;s.wave_m=0;s.span_m=1;s.density_kg_m2=8;s.drag_per_s=0;s.gravity_m_s2=(CmsVec3){0};}
 if(p.supported){s.drag_per_s=1;s.substeps=p.contact_substeps/2;}
 cms_live3d_example_source(p,&s);
 CmsLive3dMaterial m=cms_live3d_material(p);s.warp_n_m=m.stretch_n_m;s.weft_n_m=m.stretch_n_m;s.shear_n_m=m.shear_n_m;s.bend_nm=m.bending_nm;s.drag_per_s=m.damping_per_s;
 if(!cms_c3_compile(&s,&o->cloth)||(p.material_demo==3&&!cms_live3d_example_boundary(&o->cloth,true))||(p.supported&&!cms_live3d_boundary(&o->cloth,true)))goto fail;
 CmsVec3 center={0};for(unsigned i=0;i<3;i++)center=cms_c3_add(center,cms_c3_scale(o->cloth.position[o->cloth.triangles[10].v[i]],1./3));
 if(p.supported)center=cms_c3_add(o->cloth.position[12],(CmsVec3){p.placement_x_m,0,p.placement_z_m});
 else if(p.patch&&p.gravity_mps2==0)center=o->cloth.position[12];
 else if(p.adjacent)center=cms_c3_scale(cms_c3_add(o->cloth.position[6],o->cloth.position[12]),.5);
 center=cms_c3_add(center,(CmsVec3){p.offset_m/sqrt(2),0,p.offset_m/sqrt(2)});
 o->sphere=(CmsContact3dSphere){cms_c3_add(center,(CmsVec3){0,.05+(p.gravity_mps2>0?p.drop_height_m:.0035),0}),{p.tangent_mps/sqrt(2),-p.speed,p.tangent_mps/sqrt(2)},1,.05};o->triangle=10;
 CoreSimTimebase b;if(core_sim_timebase_make(4,120,&b)!=CORE_SIM_TIME_OK)goto fail;
 o->participants[0]=(CoreSimParticipantSchedule){1,{b,2}};o->participants[1]=(CoreSimParticipantSchedule){2,{b,1}};
 /* A capacity boundary, not a diagnostic run duration: >500 years at60Hz. */
 if(core_sim_schedule_init(4,(CoreSimTimeInterval){{b,0},{b,UINT64_C(1)<<42}},(CoreSimDuration){b,2},o->participants,2,&o->schedule)!=CORE_SIM_SCHEDULE_OK)goto fail;
 o->order[0]=1;o->order[1]=2;o->channel=(CoreSimChannelDesc){.semantic_version=1,.plan_id=4,.channel_id=1,.producer_id=1,.consumer_id=2,.quantity_id=1,.unit_id=1,.spatial_support_id=p.patch?8:p.adjacent?1011:10,.adapter_id=p.supported?5:4,.profile_id=p.supported?5:4,.kind=CORE_SIM_TEMPORAL_DISCRETE,.policy=CORE_SIM_POLICY_EXACT,.max_age={b,0}};
 bool contact=p.contact&&!p.cloth_only;o->plan=(CoreSimJointPlan){1,0,4,&o->schedule,contact?&o->channel:NULL,contact?1:0,o->order,2};
 CoreSimCheckpoint cp[2]={{1,1,{b,0},1},{2,2,{b,0},2}};if(core_sim_joint_init(&o->plan,1,1,cp,2,&o->progress)!=CORE_SIM_JOINT_OK)goto fail;
 snprintf(o->notice,sizeof(o->notice),"Live solver ready; no fixed-duration stop");return o;
fail:cms_live3d_destroy(o);return NULL;
}
void cms_live3d_destroy(CmsLive3d *o){if(o){if(o->library)dlclose(o->library);free(o);}}
CoreSimJointCandidate cms_live3d_candidate(const CmsLive3d *o,uint64_t w){
 CoreSimTimebase b=o->participants[0].step.timebase;CoreSimTimePoint end={b,(w+1)*2};
 CoreSimJointCandidate c={.semantic_version=1,.plan_id=4,.plan_ref=4,.candidate_id=w+2,.expected_predecessor_id=w+1,.window_index=w,.validation_ref=w+2,.checkpoint_count=2};
 c.checkpoints[0]=(CoreSimCheckpoint){1,3+2*w,end,3+2*w};c.checkpoints[1]=(CoreSimCheckpoint){2,4+2*w,end,4+2*w};
 if(o->plan.channel_count){c.transfer_count=1;CoreSimJointTransfer *t=&c.transfers[0];t->lower=(CoreSimExchangeRecord){.semantic_version=1,.plan_id=4,.channel_id=1,.window_index=w,.sequence=w+1,.checkpoint_ref=c.checkpoints[0].checkpoint_ref,.payload_ref=w+1,.kind=CORE_SIM_TEMPORAL_DISCRETE,.checkpoint_time=end,.support.point=end};t->request=end;t->consumer_checkpoint_ref=c.checkpoints[1].checkpoint_ref;t->validation_ref=w+1;}
 return c;
}
double cms_live3d_system_ledger(const CmsLive3d *o){
 if(!o->params.supported)return 0;
 const CmsCloth3dDiagnostics *d=&o->cloth.diagnostics;double initial=.5*o->sphere.mass*(o->params.speed*o->params.speed+o->params.tangent_mps*o->params.tangent_mps)+o->sphere.mass*o->params.gravity_mps2*(.37+o->params.drop_height_m);
 return .5*o->sphere.mass*cms_c3_dot(o->sphere.velocity,o->sphere.velocity)+o->sphere.mass*o->params.gravity_mps2*o->sphere.position.y+d->total_j-initial+o->pair_loss_j+d->damping_loss_j-o->correction_work_j-d->integration_defect_j-d->projection_position_work_j-d->projection_velocity_work_j;
}
bool cms_live3d_valid(const CmsLive3d *o){uint64_t n=o->progress.completed_windows;return core_sim_joint_progress_validate(&o->plan,&o->progress)==CORE_SIM_JOINT_OK&&o->cloth.steps==n*2*o->cloth.source.substeps&&fabs(o->cloth.time_s-(double)n/60)<1e-9*fmax(1,(double)n/60)&&cms_c3_world_valid(&o->cloth)&&(!o->params.supported||(cms_live3d_boundary_valid(&o->cloth)&&o->cloth.source.substeps==o->params.contact_substeps/2&&isfinite(o->correction_work_j)&&o->correction_work_j>=0&&isfinite(o->pair_loss_j)&&o->pair_loss_j>=-1e-8&&isfinite(cms_live3d_system_ledger(o))&&fabs(cms_live3d_system_ledger(o))<=1e-8));}
bool cms_live3d_tick(CmsLive3d *o,int inject){
 if(!o||o->failed||inject<0||inject>3)return false;
 if(!cms_live3d_valid(o)){o->failed=true;snprintf(o->notice,sizeof(o->notice),"State or shared-time validation refused; accepted state retained");return false;}
 CmsCloth3dWorld *cloth=malloc(sizeof(*cloth));if(!cloth){o->failed=true;snprintf(o->notice,sizeof(o->notice),"Step allocation refused; accepted state retained");return false;}*cloth=o->cloth;CmsContact3dSphere sphere=o->sphere;CmsContact3dResult contact={0};unsigned triangle=10,candidates=0;char feature[48]={0};CmsLive3dSupportStats stats={0};const char *why="Cloth step refused; last accepted state retained";
 if(o->params.supported){if(!cms_live3d_supported_step(o,&sphere,cloth,inject,&contact,&triangle,&candidates,feature,&stats)){why=o->contact_failure;goto fail;}goto participants_ready;}
 if(!o->params.cloth_only){
  /* Exact constant-force rigid flight over the shared window. Contact remains
   * the separate native rigid response and native CMS nodal impulse owner. */
  if(!cms_live3d_flight(&o->sphere,o->params.gravity_mps2,1./60,&sphere)){why="Sphere flight/speed exceeds supported bounds; accepted state retained";goto fail;}
  if(o->params.gravity_mps2>0&&o->params.contact&&cms_c3_length(cms_c3_sub(sphere.position,o->sphere.position))>.01){why="Drop motion exceeds 1cm/window; accepted state retained (no CCD)";goto fail;}
 }
 if(!cms_c3_finite(sphere.position)||cms_c3_length(sphere.position)>10){why="Sphere left the supported10m region; Reset or choose another preset";goto fail;}
 if(!cms_c3_tick(cloth,1./120)||!cms_c3_tick(cloth,1./120))goto fail;
 if(inject==1){why="Injected refusal after participant stepping";goto fail;}
 if(!o->params.cloth_only){CmsContact3dStatus status=cms_live3d_contact(o,&sphere,cloth,inject==2?3:0,false,&contact,&triangle,&candidates,feature);if(status!=CMS_CONTACT3D_OK){why=status==CMS_CONTACT3D_INJECTED?"Injected refusal inside contact":o->contact_failure;goto fail;}}
participants_ready:
 if(o->params.supported){CmsLive3d staged=*o;staged.sphere=sphere;staged.cloth=*cloth;staged.correction_work_j+=stats.correction_work_j;staged.pair_loss_j+=stats.pair_loss_j;if(!isfinite(staged.correction_work_j)||!isfinite(staged.pair_loss_j)||fabs(cms_live3d_system_ledger(&staged))>1e-8){why="Supported energy ledger refused; accepted state retained";goto fail;}}
 if(inject==3){why="Injected refusal before joint commit";goto fail;}
 CoreSimJointCandidate candidate=cms_live3d_candidate(o,o->progress.completed_windows);CoreSimJointProgress progress;
 if(core_sim_joint_accept(&o->plan,&o->progress,&candidate,&progress)!=CORE_SIM_JOINT_OK){why="Joint progress refused; last accepted state retained";goto fail;}
 o->sphere=sphere;o->cloth=*cloth;o->contact=contact;o->triangle=triangle;o->candidates=candidates;memcpy(o->feature_key,feature,sizeof(feature));o->progress=progress;o->correction_work_j+=stats.correction_work_j;o->pair_loss_j+=stats.pair_loss_j;o->support_stats=stats;snprintf(o->notice,sizeof(o->notice),"Live solve; exact steps; no dropped simulation time");free(cloth);return true;
fail:o->failed=true;snprintf(o->notice,sizeof(o->notice),"%s",why);free(cloth);return false;
}
void cms_live3d_view(const CmsLive3d *o,CmsLive3dView *v){
 memset(v,0,sizeof(*v));if(!o)return;v->active=true;v->failed=o->failed;v->params=o->params;v->windows=o->progress.completed_windows;snprintf(v->notice,sizeof(v->notice),"%s",o->notice);
 v->triangle=o->triangle;v->candidates=o->candidates;memcpy(v->feature_key,o->feature_key,sizeof(v->feature_key));v->closing_before=o->contact.closing_before;v->closing_after=o->contact.closing_after;for(unsigned i=0;i<3;i++)v->nodes[i]=o->cloth.triangles[o->triangle].v[i];
 if(o->params.gravity_mps2>0){double initial_y=.32+.05+o->params.drop_height_m;v->gravity_work_j=o->sphere.mass*o->params.gravity_mps2*(initial_y-o->sphere.position.y);v->rigid_energy_j=.5*o->sphere.mass*cms_c3_dot(o->sphere.velocity,o->sphere.velocity)+o->sphere.mass*o->params.gravity_mps2*o->sphere.position.y;}
 v->centre_distance_m=hypot(o->sphere.position.x,o->sphere.position.z+.5);v->low_node=6;for(unsigned i=6;i<=18;i++)if(i%5!=0&&i%5!=4&&o->cloth.position[i].y<o->cloth.position[v->low_node].y)v->low_node=i;
 v->stretch_strain=fmax(o->cloth.diagnostics.warp_strain,o->cloth.diagnostics.weft_strain);v->shear_strain=o->cloth.diagnostics.shear_strain;v->bend_rad=o->cloth.diagnostics.bend_rad;
 for(unsigned i=20;i<25;i++){CmsVec3 delta=cms_c3_sub(o->cloth.position[i],o->cloth.rest[i]);v->tip_displacement_m+=(o->params.material_demo==1?-delta.y:o->params.material_demo==2?delta.x:o->params.material_demo==3?delta.y:delta.z)/5;}
 v->damping_loss_j=o->cloth.diagnostics.damping_loss_j;v->support_force_n=o->support_stats.upward_impulse_ns*60;v->penetration_m=o->support_stats.penetration_m;v->correction_work_j=o->correction_work_j;v->pair_loss_j=o->pair_loss_j;v->system_ledger_j=cms_live3d_system_ledger(o);
 CmsReview3dSample *s=&v->sample;memcpy(s->sphere,&o->sphere.position,sizeof(s->sphere));memcpy(s->sphere_velocity,&o->sphere.velocity,sizeof(s->sphere_velocity));s->radius=o->params.cloth_only?0:o->sphere.radius;
 for(unsigned i=0;i<25;i++){memcpy(s->positions[i],&o->cloth.position[i],sizeof(s->positions[i]));memcpy(s->velocities[i],&o->cloth.velocity[i],sizeof(s->velocities[i]));}
 s->energy=o->cloth.diagnostics.total_j;s->external_work=o->cloth.diagnostics.external_work_j;s->ledger=o->cloth.diagnostics.ledger_residual_j;s->impulse=o->contact.impulse;s->window_work=o->contact.cms_work;
 s->recorded=v->windows>0;s->geometry=s->recorded&&!o->params.cloth_only;s->applied=o->contact.applied;s->feature=(unsigned)o->contact.geometry.feature;
 if(s->geometry){memcpy(s->closest,&o->contact.geometry.closest,sizeof(s->closest));memcpy(s->normal,&o->contact.geometry.normal,sizeof(s->normal));memcpy(s->weights,o->contact.geometry.weight,sizeof(s->weights));s->gap=o->params.supported?o->support_stats.gap_m:o->contact.geometry.gap;for(unsigned i=0;i<3;i++)memcpy(s->impulses[i],&o->contact.impulses[i],sizeof(s->impulses[i]));}
}
