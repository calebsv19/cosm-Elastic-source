#include "live3d_internal.h"
#include "core_time.h"
#include "connected_mechanics_sim/review/review.h"
#include "connected_mechanics_sim/app/app_context.h"
#include "connected_mechanics_sim/control/control.h"
#include "connected_mechanics_sim/session/session.h"
#include "connected_mechanics_sim/viewport/viewport.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
static bool install(ConnectedMechanicsAppContext *c,CmsLive3d *owner,size_t preset){
 if(!owner)return false;
 cms_live3d_editor_cancel(c);
 if(!c->live3d){c->live3d_parked_loop=c->sim_loop;c->project_session.current_path[0]=0;}
 c->project_session.dirty=true;
 cms_live3d_destroy(c->live3d);c->live3d=owner;c->live3d_preset=preset;
 cms_review_close(c);c->experiment_ui.visible=false;c->command_system.applied_revision++;
 connected_mechanics_sim_session_note_source(c);c->sim_loop.policy.fixed_dt_seconds=1./120;
 c->sim_loop.tick_index=owner->progress.completed_windows*2;c->sim_loop.simulation_time_seconds=(double)owner->progress.completed_windows/60;
 c->command_system.run_state=CONNECTED_MECHANICS_RUN_PAUSED;c->command_system.frame_stage=CONNECTED_MECHANICS_FRAME_STAGE_NONE;
 snprintf(c->command_system.message,sizeof(c->command_system.message),"Live 3D ready. Play computes; Step advances1/60s; Reset rebuilds. Save keeps restart state.");
 if(c->viewport.initialized){c->viewport.inspection_3d_active=true;(void)core_viewport3d_state_init(&c->viewport.inspection_camera,(CoreViewport3DVec3d){0,owner->params.cloth_only?0:.5,owner->params.cloth_only?.17:.32},(CoreViewport3DOrientation){.7,2.441592653589793},owner->params.cloth_only?900:400,20,10000);c->viewport.camera=c->viewport.inspection_camera;c->viewport.reset_camera=c->viewport.inspection_camera;}
 return true;
}
bool cms_live3d_select(ConnectedMechanicsAppContext *c,size_t preset){
 if(!c||preset>=CMS_LIVE3D_PRESETS||!c->sim_loop.paused||c->dynamic_edit_mode||c->rigid_edit_mode||!cms_control_native_source_available(c)||cms_control_busy(c))return false;
 CmsLive3d *owner=cms_live3d_create(cms_live3d_params(preset));if(!install(c,owner,preset)){snprintf(c->command_system.message,sizeof(c->command_system.message),"Live3D unavailable: native identity or source admission failed; scene retained");return false;}return true;
}
bool cms_live3d_reset(ConnectedMechanicsAppContext *c){return c&&c->live3d&&install(c,cms_live3d_create(c->live3d->params),c->live3d_preset);}
void cms_live3d_close(ConnectedMechanicsAppContext *c){if(c&&c->live3d){cms_live3d_editor_cancel(c);cms_live3d_destroy(c->live3d);c->live3d=NULL;c->project_session.current_path[0]=0;c->sim_loop=c->live3d_parked_loop;c->sim_loop.paused=true;c->command_system.run_state=CONNECTED_MECHANICS_RUN_PAUSED;c->session.fault[0]=0;}}
void cms_live3d_advance(ConnectedMechanicsAppContext *c){
 if(!c||!c->live3d||c->review.active)return;
 if(c->sim_loop.paused&&!c->sim_loop.single_step_requested)return;
 c->sim_loop.single_step_requested=false;uint64_t started=core_time_now_ns();
 if(!cms_live3d_tick(c->live3d,0)){c->sim_loop.paused=true;c->command_system.run_state=CONNECTED_MECHANICS_RUN_FAULTED;snprintf(c->session.fault,sizeof(c->session.fault),"%.127s",c->live3d->notice);}
 else {c->sim_loop.tick_index=c->live3d->progress.completed_windows*2;c->sim_loop.simulation_time_seconds=(double)c->live3d->progress.completed_windows/60;connected_mechanics_sim_session_note_accepted(c);c->project_session.dirty=true;}
 connected_mechanics_sim_session_profile_note(c,CMS_PROFILE_SOLVE,started);c->sim_loop.accumulator_seconds=0;
 snprintf(c->command_system.message,sizeof(c->command_system.message),"%.159s",c->live3d->notice);
}
bool cms_live3d_reconfigure(ConnectedMechanicsAppContext *c,CmsLive3dParams p){
 if(!c||!c->live3d||!c->sim_loop.paused||cms_control_busy(c)||!cms_control_native_source_available(c))return false;
 return install(c,cms_live3d_create(p),c->live3d_preset);
}
void cms_live3d_edit(ConnectedMechanicsAppContext *c,unsigned action){
 if(!c||!c->live3d||!c->sim_loop.paused)return;CmsLive3dParams p=c->live3d->params;
 if(!cms_live3d_edit_enabled(p,action))return;
 if(action==3||action==4||action>=13){cms_live3d_materialize(&p);if(action==3)p.material.stretch_n_m*=.5;else if(action==4)p.material.stretch_n_m*=2;else if(action==13)p.material.shear_n_m*=.5;else if(action==14)p.material.shear_n_m*=2;else if(action==15)p.material.bending_nm*=.5;else if(action==16)p.material.bending_nm*=2;else if(action==17)p.material.damping_per_s=fmax(0,p.material.damping_per_s-.25);else if(action==18)p.material.damping_per_s+=.25;}
 else
 if(action==1)p.speed*=.5;else if(action==2)p.speed*=2;else if(action==5)p.contact=!p.contact;else if(action==6){if(p.supported)p.placement_x_m-=.01;else p.offset_m-=.01;}else if(action==7){if(p.supported)p.placement_x_m+=.01;else p.offset_m+=.01;}else if(action==8)p.tangent_mps=p.tangent_mps==0?.15:-p.tangent_mps;else if(action==9&&p.gravity_mps2>0)p.drop_height_m=fmax(.0035,p.drop_height_m-.002);else if(action==10&&p.gravity_mps2>0)p.drop_height_m=fmin(.02,p.drop_height_m+.002);else if(action==11&&p.supported)p.placement_z_m-=.01;else if(action==12&&p.supported)p.placement_z_m+=.01;else return;
 if(p.supported){if(fabs(p.placement_x_m)>.18&&fabs(p.placement_x_m)<.18+1e-11)p.placement_x_m=copysign(.18,p.placement_x_m);if(fabs(p.placement_z_m)>.18&&fabs(p.placement_z_m)<.18+1e-11)p.placement_z_m=copysign(.18,p.placement_z_m);}
 double bound=p.patch?.24:.06;if(fabs(p.offset_m)>bound&&fabs(p.offset_m)<bound+1e-11)p.offset_m=copysign(bound,p.offset_m);
 if(!cms_live3d_reconfigure(c,p))snprintf(c->command_system.message,sizeof(c->command_system.message),"Initial state refused: material or placement/flight bounds exceeded; run retained. See material ranges in the guide.");
}
bool cms_live3d_open(ConnectedMechanicsAppContext *c,const char *path){
 if(!c||!c->sim_loop.paused||c->dynamic_edit_mode||c->rigid_edit_mode||!cms_control_native_source_available(c))return false;
 bool ok=install(c,cms_live3d_load(path),CMS_LIVE3D_PRESETS);if(ok){c->project_session.dirty=false;snprintf(c->project_session.current_path,sizeof(c->project_session.current_path),"%s",path);}return ok;
}
