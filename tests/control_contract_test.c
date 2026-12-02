#include "test_support/test_harness.h"
#include "connected_mechanics_sim/control/control.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include "../src/control/control_internal.h"
#include "core_time.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>
#include <sys/un.h>
#define identity connected_mechanics_sim_session_identity
static void init(CmsTestSuite *s,ConnectedMechanicsAppContext *c){connected_mechanics_sim_app_context_init(c);CMS_TEST_REQUIRE(s,connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_initialize(c)));}
static void release(ConnectedMechanicsAppContext *c){cms_control_stop(c);connected_mechanics_sim_scalable_cloth_session_shutdown(c);core_trace_session_reset(&c->sim_trace);}
static void ticks(CmsTestSuite *s,ConnectedMechanicsAppContext *c,uint64_t n){ConnectedMechanicsSessionRequest q={CMS_SESSION_HORIZON,identity(c),n,NULL};CMS_TEST_REQUIRE(s,connected_mechanics_sim_session_execute(c,&q).code==CMS_SESSION_OK);}
static size_t preset(const char *id){for(size_t i=0;i<connected_mechanics_sim_mechanics_preset_count();i++)if(strcmp(connected_mechanics_sim_mechanics_preset_at(i)->id,id)==0)return i;return SIZE_MAX;}
static void compare(CmsTestSuite *s,const ConnectedMechanicsAppContext *a,const ConnectedMechanicsAppContext *b){
#define SAME(f) CMS_TEST_CHECK(s,memcmp(&a->f,&b->f,sizeof(a->f))==0)
 SAME(sim_loop);SAME(dynamic_runtime);SAME(dynamic_world_state);SAME(dynamic_world_scratch);SAME(dynamic_world_diagnostics);SAME(rigid_world_state);SAME(rigid_world_diagnostics);SAME(mechanics_comparison);SAME(time_diagnostics);SAME(advance_diagnostics);SAME(mechanics_substeps_executed);SAME(mechanics_substeps_per_tick);SAME(trace_finalized);
 CMS_TEST_CHECK(s,a->sim_trace.sample_count==b->sim_trace.sample_count && a->sim_trace.marker_count==b->sim_trace.marker_count);
 CMS_TEST_CHECK(s,memcmp(a->sim_trace.samples,b->sim_trace.samples,a->sim_trace.sample_count*sizeof(*a->sim_trace.samples))==0);
 CMS_TEST_CHECK(s,memcmp(a->sim_trace.markers,b->sim_trace.markers,a->sim_trace.marker_count*sizeof(*a->sim_trace.markers))==0);
 if(a->scalable_cloth_active){const ConnectedMechanicsScalableClothWorld *x=&a->scalable_cloth_world,*y=&b->scalable_cloth_world;
#define BUFFER(f,n) CMS_TEST_CHECK(s,memcmp(x->f,y->f,x->n*sizeof(*x->f))==0)
 BUFFER(points,point_count);BUFFER(inverse_masses_per_kg,point_count);BUFFER(solver_delta_x_m,point_count);BUFFER(solver_delta_y_m,point_count);BUFFER(constraints,constraint_count);BUFFER(excluded_pair_keys,constraint_count);BUFFER(cell_entries,point_count);BUFFER(cell_sort_scratch,point_count);BUFFER(cell_runs,point_count);
 CMS_TEST_CHECK(s,x->step_count==y->step_count && x->maximum_constraint_residual_m==y->maximum_constraint_residual_m && memcmp(&x->contact_diagnostics,&y->contact_diagnostics,sizeof(x->contact_diagnostics))==0);
#undef BUFFER
 }
#undef SAME
}
static void checkpoints(CmsTestSuite *s){
 const char *ids[]={"vertical_spring_weight_v1","rigid_pulley_counterweight_v1","rope_rigid_load_v1",NULL};
 char path[512];(void)snprintf(path,sizeof(path),"%s/cms-exact-%ld.pack",cms_test_temporary_root(),(long)getpid());
 for(size_t i=0;i<4;i++){
  ConnectedMechanicsAppContext a,b,before;init(s,&a);init(s,&b);
  CMS_TEST_REQUIRE(s,connected_mechanics_sim_session_select_preset(&a,i==3,i==3?0:preset(ids[i])));
  a.sim_loop.policy.fixed_dt_seconds=1.0/240.0;ticks(s,&a,3);
  CMS_TEST_REQUIRE(s,cms_checkpoint_write(&a,path));
  ConnectedMechanicsSessionIdentity old=identity(&b);
  CMS_TEST_REQUIRE(s,cms_checkpoint_restore(&b,path));
  CMS_TEST_CHECK(s,identity(&b).session_id==old.session_id && identity(&b).run_id==old.run_id+1 && identity(&b).accepted_revision>old.accepted_revision);
  compare(s,&a,&b);ticks(s,&a,9);ticks(s,&b,9);compare(s,&a,&b);
  before=b;FILE *f=fopen(path,"r+b");CMS_TEST_REQUIRE(s,f!=NULL);CMS_TEST_REQUIRE(s,fseek(f,32,SEEK_SET)==0);int ch=fgetc(f);CMS_TEST_REQUIRE(s,ch!=EOF);CMS_TEST_REQUIRE(s,fseek(f,32,SEEK_SET)==0);CMS_TEST_REQUIRE(s,fputc(ch^1,f)!=EOF);fclose(f);
  CMS_TEST_CHECK(s,!cms_checkpoint_restore(&b,path));CMS_TEST_CHECK(s,memcmp(&before,&b,sizeof(b))==0);
  a.sim_loop.single_step_requested=true;CMS_TEST_CHECK(s,!cms_checkpoint_write(&a,path));a.sim_loop.single_step_requested=false;
  release(&a);release(&b);CMS_TEST_CHECK(s,unlink(path)==0);
 }
}
static void put64(unsigned char *p,uint64_t n){for(unsigned i=0;i<8;i++)p[i]=(unsigned char)(n>>(i*8));}
static void packet(unsigned char *p,ConnectedMechanicsAppContext *c,uint32_t op,uint64_t id,uint64_t a,uint64_t b){memset(p,0,CMS_CTL_HEADER);memcpy(p,"CMQ1",4);p[4]=(unsigned char)op;put64(p+8,id);ConnectedMechanicsSessionIdentity n=identity(c);put64(p+16,n.session_id);put64(p+24,n.run_id);put64(p+32,n.source_revision);put64(p+40,n.accepted_revision);put64(p+48,a);put64(p+56,b);memcpy(p+72,c->control_host->instance,32);}
static void dispatch(ConnectedMechanicsAppContext *c,unsigned char *p,char *out,size_t n){CmsOutput o={out,0,n,true};cms_control_dispatch(c,p,CMS_CTL_HEADER,&o);if(!o.valid)abort();}
static void ownership(CmsTestSuite *s){
 ConnectedMechanicsAppContext c,other;init(s,&c);init(s,&other);char root[512];(void)snprintf(root,sizeof(root),"%s/cms-owner-XXXXXX",cms_test_temporary_root());CMS_TEST_REQUIRE(s,mkdtemp(root)!=NULL);
 (void)snprintf(c.roots.values[CONNECTED_MECHANICS_ROOT_RUNTIME],sizeof(c.roots.values[0]),"%s",root);c.control_headless=true;
 (void)snprintf(other.roots.values[CONNECTED_MECHANICS_ROOT_RUNTIME],sizeof(other.roots.values[0]),"%s",root);other.control_headless=true;
 CMS_TEST_REQUIRE(s,cms_control_start(&c));
 struct stat directory,socket;CMS_TEST_CHECK(s,lstat(c.control_host->socket_dir,&directory)==0 && S_ISDIR(directory.st_mode) && directory.st_uid==getuid() && (directory.st_mode&0777)==0700);
 CMS_TEST_CHECK(s,lstat(c.control_host->socket_path,&socket)==0 && S_ISSOCK(socket.st_mode) && socket.st_uid==getuid() && (socket.st_mode&0777)==0600);
 const char *socket_root=getenv("CONNECTED_MECHANICS_CONTROL_SOCKET_ROOT");
 CMS_TEST_CHECK(s,!socket_root || (strncmp(c.control_host->socket_dir,socket_root,strlen(socket_root))==0 && c.control_host->socket_dir[strlen(socket_root)]=='/'));
 CMS_TEST_CHECK(s,!cms_control_start(&other));CMS_TEST_CHECK(s,access(c.control_host->descriptor,F_OK)==0);
 unsigned char p[CMS_CTL_HEADER];char out[16384],first[16384];packet(p,&c,100,1,CMS_SESSION_HORIZON,2);dispatch(&c,p,out,sizeof(out));CMS_TEST_CHECK(s,strstr(out,"\"code\":\"ok\"") && c.sim_loop.tick_index==2);(void)snprintf(first,sizeof(first),"%s",out);
 dispatch(&c,p,out,sizeof(out));CMS_TEST_CHECK(s,strcmp(out,first)==0 && c.sim_loop.tick_index==2);put64(p+56,3);dispatch(&c,p,out,sizeof(out));CMS_TEST_CHECK(s,strstr(out,"conflict") && c.sim_loop.tick_index==2);
 CMS_TEST_REQUIRE(s,connected_mechanics_sim_command_enqueue_current_revision(&c,CONNECTED_MECHANICS_COMMAND_RESET));packet(p,&c,100,2,CMS_SESSION_HORIZON,1);dispatch(&c,p,out,sizeof(out));CMS_TEST_CHECK(s,strstr(out,"ui_conflict") && c.sim_loop.tick_index==2);connected_mechanics_sim_command_drain(&c);
 packet(p,&c,106,3,65536,60000);dispatch(&c,p,out,sizeof(out));CMS_TEST_REQUIRE(s,strstr(out,"\"code\":\"ok\"") && cms_control_busy(&c));
 CMS_TEST_REQUIRE(s,cms_job_tick(&c));CMS_TEST_CHECK(s,c.control_host->active->completed==1);
 CMS_TEST_REQUIRE(s,connected_mechanics_sim_command_enqueue_current_revision(&c,CONNECTED_MECHANICS_COMMAND_PLAY_TOGGLE));connected_mechanics_sim_command_drain(&c);CMS_TEST_CHECK(s,!cms_control_busy(&c) && c.sim_loop.paused && c.sim_loop.tick_index==1 && strcmp(c.control_host->jobs[0].state,"cancelled")==0);
 packet(p,&c,106,4,65536,60000);dispatch(&c,p,out,sizeof(out));CMS_TEST_REQUIRE(s,cms_control_busy(&c));c.control_host->active->deadline_ns=core_time_now_ns()-1;CMS_TEST_CHECK(s,cms_job_tick(&c) && !cms_control_busy(&c) && c.sim_loop.tick_index==1 && strcmp(c.control_host->jobs[1].state,"deadline")==0);
 packet(p,&c,106,5,65536,60000);dispatch(&c,p,out,sizeof(out));CMS_TEST_REQUIRE(s,cms_control_busy(&c));ConnectedMechanicsSessionRequest q={CMS_SESSION_RESET,identity(&c),0,NULL};CMS_TEST_REQUIRE(s,connected_mechanics_sim_session_execute(&c,&q).code==CMS_SESSION_OK);CMS_TEST_CHECK(s,cms_job_tick(&c) && !cms_control_busy(&c) && c.sim_loop.tick_index==0 && strcmp(c.control_host->jobs[2].state,"conflict")==0);
 CMS_TEST_CHECK(s,c.control_host->artifacts[8].tick==1 && connected_mechanics_sim_session_identity_equal(c.control_host->artifacts[8].origin,c.control_host->jobs[2].current));
 packet(p,&c,106,6,4,60000);dispatch(&c,p,out,sizeof(out));CMS_TEST_REQUIRE(s,cms_control_busy(&c));CMS_TEST_REQUIRE(s,cms_job_tick(&c));
 connected_mechanics_sim_command_record_frame_failure(&c,CONNECTED_MECHANICS_FRAME_STAGE_SUBMIT,"audit fault after one accepted job tick");
 CMS_TEST_REQUIRE(s,cms_job_tick(&c));CMS_TEST_CHECK(s,!cms_control_busy(&c) && c.sim_loop.tick_index==1 && c.control_host->jobs[3].completed==1 && strcmp(c.control_host->jobs[3].state,"failed")==0);
 CMS_TEST_CHECK(s,c.control_host->artifacts[10].ready && c.control_host->artifacts[11].ready && c.control_host->artifacts[11].tick==1);
 packet(p,&c,100,7,CMS_SESSION_RESET,0);dispatch(&c,p,out,sizeof(out));CMS_TEST_REQUIRE(s,strstr(out,"\"code\":\"ok\""));
 packet(p,&c,106,8,4,60000);dispatch(&c,p,out,sizeof(out));CMS_TEST_REQUIRE(s,cms_control_busy(&c));CMS_TEST_REQUIRE(s,cms_job_tick(&c));
 char blocked[1024];cms_artifact_path(c.control_host,c.control_host->active->terminal_artifact,"data",blocked,sizeof(blocked));FILE *existing=fopen(blocked,"wb");CMS_TEST_REQUIRE(s,existing!=NULL);CMS_TEST_REQUIRE(s,fputs("operator occupied terminal path",existing)>=0);CMS_TEST_REQUIRE(s,fclose(existing)==0);
 cms_job_finish(&c,"cancelled","audit cancellation");CMS_TEST_CHECK(s,!cms_control_busy(&c) && c.sim_loop.tick_index==1 && c.control_host->jobs[4].completed==1 && strcmp(c.control_host->jobs[4].state,"cancelled")==0);
 CMS_TEST_CHECK(s,strstr(c.control_host->jobs[4].reason,"checkpoint delivery failed") && !c.control_host->artifacts[13].ready && c.control_host->artifacts[14].ready);
 uint64_t retained_tick=c.sim_loop.tick_index;
 for(uint64_t i=9;i<=128;i++){packet(p,&c,100,i,CMS_SESSION_PAUSE,0);dispatch(&c,p,out,sizeof(out));CMS_TEST_CHECK(s,strstr(out,"\"code\":\"ok\""));}
 packet(p,&c,100,129,CMS_SESSION_HORIZON,1);dispatch(&c,p,out,sizeof(out));CMS_TEST_CHECK(s,strstr(out,"quota") && c.sim_loop.tick_index==retained_tick);
 char control[1024];(void)snprintf(control,sizeof(control),"%s",c.control_host->root);release(&c);release(&other);
 for(unsigned i=1;i<=15;i++){char f[1200];(void)snprintf(f,sizeof(f),"%s/artifact-%u.meta",control,i);(void)unlink(f);(void)snprintf(f,sizeof(f),"%s/artifact-%u.data",control,i);(void)unlink(f);}char lock[1200];(void)snprintf(lock,sizeof(lock),"%s/owner.lock",control);(void)unlink(lock);CMS_TEST_CHECK(s,rmdir(control)==0 && rmdir(root)==0);
}
static void socket_root_refusals(CmsTestSuite *s){
 const char *configured=getenv("CONNECTED_MECHANICS_CONTROL_SOCKET_ROOT");char *saved=configured?strdup(configured):NULL;
 CMS_TEST_REQUIRE(s,!configured || saved);
 const char *invalid[]={"","relative/socket/root"};
 for(size_t i=0;i<2;i++){
  ConnectedMechanicsAppContext c;init(s,&c);
  CMS_TEST_CHECK(s,setenv("CONNECTED_MECHANICS_CONTROL_SOCKET_ROOT",invalid[i],1)==0);
  CMS_TEST_CHECK(s,!cms_control_start(&c) && c.control_host==NULL);
  release(&c);
 }
 char root[512];(void)snprintf(root,sizeof(root),"%s/cms-socket-root-XXXXXX",cms_test_temporary_root());
 CMS_TEST_REQUIRE(s,mkdtemp(root));CMS_TEST_CHECK(s,chmod(root,0755)==0);
 ConnectedMechanicsAppContext c;init(s,&c);
 CMS_TEST_CHECK(s,setenv("CONNECTED_MECHANICS_CONTROL_SOCKET_ROOT",root,1)==0);
 CMS_TEST_CHECK(s,!cms_control_start(&c) && c.control_host==NULL);
 CMS_TEST_CHECK(s,chmod(root,0700)==0);
 char link[768];(void)snprintf(link,sizeof(link),"%s/link",root);
 CMS_TEST_CHECK(s,symlink(root,link)==0);
 CMS_TEST_CHECK(s,setenv("CONNECTED_MECHANICS_CONTROL_SOCKET_ROOT",link,1)==0);
 CMS_TEST_CHECK(s,!cms_control_start(&c) && c.control_host==NULL);
 CMS_TEST_CHECK(s,unlink(link)==0);
 /* A private but overlong root must fail before binding or truncation cleanup. */
 char longroot[768];(void)snprintf(longroot,sizeof(longroot),"%s/abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789",root);
 CMS_TEST_CHECK(s,mkdir(longroot,0700)==0);
 CMS_TEST_CHECK(s,setenv("CONNECTED_MECHANICS_CONTROL_SOCKET_ROOT",longroot,1)==0);
 CMS_TEST_CHECK(s,!cms_control_start(&c) && c.control_host==NULL);
 CMS_TEST_CHECK(s,access(longroot,F_OK)==0);
 CMS_TEST_CHECK(s,rmdir(longroot)==0 && rmdir(root)==0);
 CMS_TEST_CHECK(s,saved?setenv("CONNECTED_MECHANICS_CONTROL_SOCKET_ROOT",saved,1)==0:unsetenv("CONNECTED_MECHANICS_CONTROL_SOCKET_ROOT")==0);
 if(saved){
  char runtime[512];(void)snprintf(runtime,sizeof(runtime),"%s/cms-boundary-XXXXXX",cms_test_temporary_root());
  CMS_TEST_CHECK(s,mkdtemp(runtime)!=NULL);
  (void)snprintf(c.roots.values[CONNECTED_MECHANICS_ROOT_RUNTIME],sizeof(c.roots.values[0]),"%s",runtime);
  char uid[32];(void)snprintf(uid,sizeof(uid),"%lu",(unsigned long)getuid());
  const size_t suffix=strlen("/cms-")+strlen(uid)+1u+32u+strlen("/owner.sock");
  const size_t largest_root=sizeof(((struct sockaddr_un *)0)->sun_path)-1u-suffix;
  if(strlen(saved)+2u<=largest_root && largest_root+2u<sizeof(longroot)){
   for(size_t extra=0;extra<2;extra++){
    const size_t length=largest_root+extra;size_t prefix=strlen(saved);
    memcpy(longroot,saved,prefix);longroot[prefix++]='/';
    memset(longroot+prefix,'b',length-prefix);longroot[length]=0;
    CMS_TEST_CHECK(s,mkdir(longroot,0700)==0);
    CMS_TEST_CHECK(s,setenv("CONNECTED_MECHANICS_CONTROL_SOCKET_ROOT",longroot,1)==0);
    bool started=cms_control_start(&c);
    CMS_TEST_CHECK(s,extra==0u?started:!started);
    if(started)CMS_TEST_CHECK(s,strlen(c.control_host->socket_path)==sizeof(((struct sockaddr_un *)0)->sun_path)-1u);
    cms_control_stop(&c);
    CMS_TEST_CHECK(s,access(longroot,F_OK)==0 && rmdir(longroot)==0);
   }
   puts("CMS_SOCKET_BOUNDARY last_fitting=accepted one_byte_over=refused");
  }
  char lock[1024],control[1024];(void)snprintf(lock,sizeof(lock),"%s/Control/owner.lock",runtime);
  (void)snprintf(control,sizeof(control),"%s/Control",runtime);
  CMS_TEST_CHECK(s,unlink(lock)==0 && rmdir(control)==0 && rmdir(runtime)==0);
 }
 CMS_TEST_CHECK(s,saved?setenv("CONNECTED_MECHANICS_CONTROL_SOCKET_ROOT",saved,1)==0:unsetenv("CONNECTED_MECHANICS_CONTROL_SOCKET_ROOT")==0);
 free(saved);release(&c);
}
int main(void){CmsTestSuite s;cms_test_suite_init(&s,"CMS P3 control and exact checkpoint contracts");socket_root_refusals(&s);checkpoints(&s);ownership(&s);return cms_test_suite_finish(&s);}
