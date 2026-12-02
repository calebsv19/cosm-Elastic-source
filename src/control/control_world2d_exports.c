#include "control_internal.h"
#include "connected_mechanics_sim/session/session.h"
#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <unistd.h>
static bool source_digest(const CmsWorld2DOwner *w,uint64_t *digest)
{
    unsigned char data[4096];size_t total=cms_world2d_source_size(w);uint64_t h=UINT64_C(14695981039346656037);
    for(size_t offset=0;offset<total;){size_t n=0;if(!cms_world2d_source_range(w,offset,data,sizeof(data),&n)||!n)return false;
        for(size_t i=0;i<n;i++){h^=data[i];h*=UINT64_C(1099511628211);}offset+=n;}
    *digest=h;return true;
}
bool cms_world2d_source_artifact_write(const ConnectedMechanicsAppContext *c,const char *path)
{
    if(!c->world2d_owner||cms_world2d_source_size(c->world2d_owner)>CMS_CTL_FILE_LIMIT)return false;
    int fd=open(path,O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW,0600);if(fd<0)return false;
    unsigned char data[4096];size_t total=cms_world2d_source_size(c->world2d_owner);bool ok=true;
    for(size_t offset=0;ok&&offset<total;){size_t n=0;ok=cms_world2d_source_range(c->world2d_owner,offset,data,sizeof(data),&n)&&n>0;
        for(size_t at=0;ok&&at<n;){ssize_t count=write(fd,data+at,n-at);if(count<0&&errno==EINTR)continue;if(count<=0){ok=false;break;}at+=(size_t)count;}offset+=n;}
    if(ok)ok=fsync(fd)==0;if(close(fd)!=0)ok=false;return ok;
}
void cms_world2d_export(ConnectedMechanicsAppContext *c,CmsOutput *o)
{
    CmsControlHost *h=c->control_host;
    if(!c->world2d_owner||cms_world2d_frame_active(c->world2d_owner)){cms_error(o,"unsupported","World export requires an accepted world boundary");return;}
    if(h->draft||h->world_draft||h->active){cms_error(o,"draft_conflict","Finish pending candidates/jobs before world export");return;}
    if(CMS_CTL_ARTIFACTS-h->artifact_count<2){cms_error(o,"quota","Two artifact slots required before world export effects");return;}
    uint64_t digest=0;CmsWorld2DReport r;
    if(!source_digest(c->world2d_owner,&digest)||!cms_world2d_report(c->world2d_owner,&r)||!r.energy_available){cms_error(o,"invalid","Accepted world/source readback unavailable");return;}
    char *text=malloc(CMS_CTL_FILE_LIMIT+1);if(!text){cms_error(o,"failed","Bounded result buffer unavailable before artifact effects");return;}
    CmsOutput result={text,0,CMS_CTL_FILE_LIMIT+1,true};const CmsWorld2DDefinition *d=cms_world2d_definition(c->world2d_owner);
    uint32_t source_id=(uint32_t)h->artifact_count+1;
    cms_out(&result,"{\"schema\":\"cms-world2d-result/v1\",\"model\":\"%s\",\"units\":\"SI; XY +Y up; meters kilograms seconds radians\",\"identity\":",cms_world2d_model(c->world2d_owner));cms_identity_json(&result,connected_mechanics_sim_session_identity(c));
    cms_out(&result,",\"source\":{\"artifact_id\":%u,\"kind\":\"cms_world2d_source_v%u\",\"bytes\":%zu,\"digest_algorithm\":\"fnv1a64\",\"digest\":\"%016llx\"},\"topology\":\"canonical source artifact\",\"tick\":\"%llu\",\"time_s\":%.17g,\"host_time_s\":%.17g,\"controls\":{\"substeps\":%u,\"work_limit\":\"%llu\",\"maximum_displacement_m\":%.17g},\"world_energy_ledger\":{\"kinetic_j\":%.17g,\"elastic_j\":%.17g,\"gravity_j\":%.17g,\"mechanical_j\":%.17g,\"material_loss_j\":%.17g,\"contact_energy_removed_j\":%.17g,\"external_work_j\":%.17g,\"integration_defect_j\":%.17g},\"ledger_origin\":\"source compilation; restored continuation preserves totals; mechanical energy is instantaneous\",\"objects\":[",source_id,d->schema,cms_world2d_source_size(c->world2d_owner),(unsigned long long)digest,(unsigned long long)r.accepted_tick,r.accepted_time,c->sim_loop.simulation_time_seconds,c->world2d_controls.substeps,(unsigned long long)c->world2d_controls.work_limit,c->world2d_controls.maximum_displacement,r.kinetic_j,r.elastic_j,r.gravity_j,r.mechanical_j,r.damping_loss_j,r.contact_loss_j,r.external_work_j,r.integration_defect_j);
    for(size_t i=0;i<d->object_count;i++){const CmsWorld2DObject *a=&d->objects[i];if(i)cms_out(&result,",");cms_out(&result,"{\"object\":\"%llu\",\"kind\":%u,\"per_object_energy_j\":",(unsigned long long)a->id,(unsigned)a->kind);
        CmsWorld2DObjectEnergy energy;if(!cms_world2d_object_energy(c->world2d_owner,a->id,&energy)){result.valid=false;break;}
            cms_out(&result,"%.17g,\"energy_components_j\":{\"kinetic_j\":%.17g,\"elastic_j\":%.17g,\"gravity_j\":%.17g,\"mechanical_j\":%.17g},\"cumulative_ledger\":",energy.mechanical_j,energy.kinetic_j,energy.elastic_j,energy.gravity_j,energy.mechanical_j);
            cms_world2d_object_ledger_json(c->world2d_owner,a->id,&result);cms_out(&result,",\"last_tick_row_reaction\":");CmsWorld2DObjectReaction reaction;if(!cms_world2d_object_reaction(c->world2d_owner,a->id,&reaction)){result.valid=false;break;}
            cms_out(&result,"{\"linear_ns\":[%.17g,%.17g],\"angular_nms\":%.17g,\"angular_reference\":\"%s\",\"scope\":\"contact and exact constraint applied impulses; excludes material/gravity/authored loads and uncomputed holding forces\"},\"state\":",reaction.x_ns,reaction.y_ns,reaction.angular_nms,a->kind>CMS_WORLD2D_RIGID_BOX?"world_origin":"instantaneous_rigid_center");
            CmsWorld2DBodyState b;if(cms_world2d_body_state(c->world2d_owner,a->id,&b))cms_out(&result,"{\"x_m\":%.17g,\"y_m\":%.17g,\"angle_rad\":%.17g,\"vx_m_s\":%.17g,\"vy_m_s\":%.17g,\"omega_rad_s\":%.17g,\"last_tick_reaction_ns\":[%.17g,%.17g],\"last_tick_angular_reaction_nms\":%.17g}",b.x,b.y,b.angle,b.vx,b.vy,b.omega,b.reaction_x_ns,b.reaction_y_ns,b.reaction_angular_nms);
        else cms_out(&result,"null");cms_out(&result,"}");}
    cms_out(&result,"],\"points\":[");
    for(size_t i=0;i<d->point_count;i++){const CmsWorld2DPoint *a=&d->points[i];CmsWorld2DPointState b;if(!cms_world2d_point_state(c->world2d_owner,a->key,&b)){result.valid=false;break;}
        if(i)cms_out(&result,",");cms_out(&result,"{\"key\":{\"object\":\"%llu\",\"element\":\"%llu\"},\"x_m\":%.17g,\"y_m\":%.17g,\"vx_m_s\":%.17g,\"vy_m_s\":%.17g}",(unsigned long long)a->key.object,(unsigned long long)a->key.element,b.x,b.y,b.vx,b.vy);}
    cms_out(&result,"],\"last_tick_interval_s\":");if(r.accepted_tick)cms_out(&result,"[%.17g,%.17g]",(double)(r.accepted_tick-1)/120.0,r.accepted_time);else cms_out(&result,"null");
    if(d->schema>=CMS_WORLD2D_HISTORY_SCHEMA){cms_out(&result,",\"contact_history\":");cms_world2d_history_json(c->world2d_owner,0,CMS_WORLD2D_HISTORY_CAPACITY,&result);}
    cms_out(&result,",\"not_a_checkpoint\":true,\"unavailable\":[%s%s\"certified_friction_heat\"]}",d->schema==CMS_WORLD2D_LEDGER_SCHEMA?"":"\"per_object_cumulative_work_loss_partition\",",d->schema>=CMS_WORLD2D_HISTORY_SCHEMA?"":"\"accepted_contact_feature_history\",");
    if(!result.valid||result.length>CMS_CTL_FILE_LIMIT){free(text);cms_error(o,"quota","Result exceeded bounded file output; no artifacts published");return;}
    uint32_t a=cms_artifact_reserve(c,d->schema==CMS_WORLD2D_LEDGER_SCHEMA?11:d->schema==CMS_WORLD2D_HISTORY_SCHEMA?10:d->schema==CMS_WORLD2D_SHARED_CAP_SCHEMA?9:7),b=0;if(a)b=cms_artifact_reserve(c,8);
    bool ok=a&&b&&a==source_id&&cms_artifact_save(c,a,NULL)&&cms_artifact_save(c,b,text);free(text);
    if(!ok){cms_error(o,"failed","World export incomplete; inspect retained artifact slots; accepted mechanics unchanged");return;}
    cms_out(o,"{\"code\":\"ok\",\"source\":");cms_artifact_json(&h->artifacts[a-1],o);cms_out(o,",\"result\":");cms_artifact_json(&h->artifacts[b-1],o);cms_out(o,"}");
}
