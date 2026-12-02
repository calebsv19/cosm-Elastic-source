#include "connected_mechanics_sim/surface/surface.h"
#include "connected_mechanics_sim/project/project.h"
#include <CommonCrypto/CommonDigest.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
void cms_surface_sha256(const void *data,size_t bytes,char out[65]) {
    unsigned char digest[32];CC_SHA256(data,(CC_LONG)bytes,digest);
    for(size_t i=0;i<32;i++)snprintf(out+2*i,3,"%02x",digest[i]);out[64]=0;
}
bool cms_surface_preflight(const ConnectedMechanicsAppContext *c,char *message,size_t size) {
    if(c && c->cloth3d_active)return cms_c3_surface_preflight(c,message,size);
    const char *why="Ready: 5x5 open planar cloth; meters; 25 vertices / 32 triangles; accepted-copy only.";
    bool ok=c && c->scalable_cloth_active && c->scalable_cloth_world.compiled &&
        c->project_session.document.scalable_cloth_source_present && c->project_session.document.active_system==CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH;
    if(!ok)why="Unsupported: export requires the accepted 5x5 hanging cloth, not rigid/rope/hair.";
    else {
        const ConnectedMechanicsScalableClothWorld *w=&c->scalable_cloth_world;
        const ConnectedMechanicsScalableClothSource *s=&w->source;
        ok=c->sim_loop.paused && c->sim_loop.accumulator_seconds==0 && c->command_system.run_state!=CONNECTED_MECHANICS_RUN_FAULTED &&
            w->step_count==c->sim_loop.tick_index*c->mechanics_substeps_per_tick &&
            c->mechanics_substeps_per_tick==s->solve_profile.substeps_per_core_tick && !c->dynamic_edit_mode && !c->rigid_edit_mode &&
            w->points && w->point_count==25 && s->rows==5 && s->columns==5 &&
            s->anchor_count==2 && s->anchors[0].row==0 && s->anchors[0].column==0 &&
            s->anchors[1].row==0 && s->anchors[1].column==4 && fabs(s->spacing_m-.075)<1e-15 &&
            c->sim_loop.tick_index<=120 && fabs(c->sim_loop.policy.fixed_dt_seconds-1./120)<1e-15 &&
            fabs(c->sim_loop.simulation_time_seconds-(double)c->sim_loop.tick_index/120)<1e-12 &&
            c->scalable_cloth_source_digest==connected_mechanics_sim_scalable_cloth_source_digest(s) &&
            c->scalable_cloth_source_digest==connected_mechanics_sim_scalable_cloth_source_digest(&c->project_session.document.scalable_cloth_source);
        if(!ok)why="Blocked: pause accepted 5x5 / 0.3m / two-corner cloth within ticks 0..120, with no native draft.";
        if(ok)for(size_t i=0;i<25;i++)if(!isfinite(w->points[i].x_m)||!isfinite(w->points[i].y_m)){ok=false;why="Invalid: nonfinite accepted cloth coordinates.";break;}
        if(ok)for(size_t row=0;row<4;row++)for(size_t col=0;col<4;col++){
            size_t a=row*5+col,z=a+6,b=a+1,d=a+5;
            size_t ids[2][3]={{a,z,b},{a,d,z}};
            for(size_t j=0;j<2;j++){
                const ConnectedMechanicsScalableClothPoint *p=&w->points[ids[j][0]],*q=&w->points[ids[j][1]],*r=&w->points[ids[j][2]];
                double area=(q->x_m-p->x_m)*(r->y_m-p->y_m)-(q->y_m-p->y_m)*(r->x_m-p->x_m);
                if(!isfinite(area)||area<=1e-15){ok=false;why="Invalid: degenerate or inverted accepted triangle.";}
            }
        }
    }
    if(message && size)snprintf(message,size,"%s",why);return ok;
}
bool cms_surface_write(const ConnectedMechanicsAppContext *c,const char *path,char *manifest,size_t capacity) {
    if(c && c->cloth3d_active)return cms_c3_surface_write(c,path,manifest,capacity);
    char why[160];if(!cms_surface_preflight(c,why,sizeof(why)))return false;
    const ConnectedMechanicsScalableClothWorld *w=&c->scalable_cloth_world;
    CoreMeshAssetRuntimeDocument mesh;core_mesh_asset_runtime_document_init(&mesh);
    bool ok=core_mesh_asset_runtime_document_set_vertex_count(&mesh,25).code==CORE_OK &&
        core_mesh_asset_runtime_document_set_triangle_count(&mesh,32).code==CORE_OK &&
        core_mesh_asset_runtime_document_set_surface_group_count(&mesh,1).code==CORE_OK;
    if(!ok){core_mesh_asset_runtime_document_free(&mesh);return false;}
    strcpy(mesh.contract.asset_id,"cms_cloth_surface_v1");strcpy(mesh.contract.source_asset_id,"cms_cloth_surface_v1");
    mesh.contract.asset_type=CORE_MESH_ASSET_TYPE_SOLID_MESH;
    mesh.contract.pivot.axis_u=(CoreObjectVec3){1,0,0};mesh.contract.pivot.axis_v=(CoreObjectVec3){0,1,0};mesh.contract.pivot.normal=(CoreObjectVec3){0,0,1};
    mesh.contract.topology_closed_volume=false;mesh.contract.topology_manifold_expected=true;
    mesh.vertex_normal_count=25;mesh.normal_provenance=CORE_MESH_ASSET_RUNTIME_NORMAL_PROVENANCE_GENERATED_SMOOTH;
    for(size_t i=0;i<25;i++){
        CoreObjectVec3 v={w->points[i].x_m,w->points[i].y_m,0};mesh.vertices[i].position=v;mesh.vertices[i].normal=(CoreObjectVec3){0,0,1};
        if(i==0)mesh.contract.local_bounds.min=mesh.contract.local_bounds.max=v;
        else {mesh.contract.local_bounds.min.x=fmin(mesh.contract.local_bounds.min.x,v.x);mesh.contract.local_bounds.min.y=fmin(mesh.contract.local_bounds.min.y,v.y);mesh.contract.local_bounds.max.x=fmax(mesh.contract.local_bounds.max.x,v.x);mesh.contract.local_bounds.max.y=fmax(mesh.contract.local_bounds.max.y,v.y);}
    }
    char topology[2048]={0};size_t used=0,n=0;
    for(size_t row=0;row<4;row++)for(size_t col=0;col<4;col++){
        size_t a=row*5+col,ids[2][3]={{a,a+6,a+1},{a,a+5,a+6}};
        for(size_t j=0;j<2;j++){
            mesh.triangles[n].a=ids[j][0];mesh.triangles[n].b=ids[j][1];mesh.triangles[n].c=ids[j][2];strcpy(mesh.triangles[n++].surface_group_id,"cloth_front");
            int count=snprintf(topology+used,sizeof(topology)-used,"%zu,%zu,%zu;",ids[j][0],ids[j][1],ids[j][2]);if(count<0 || (size_t)count>=sizeof(topology)-used)ok=false;else used+=(size_t)count;
        }
    }
    strcpy(mesh.surface_groups[0].group_id,"cloth_front");mesh.surface_groups[0].triangle_count=32;
    if(ok)ok=core_mesh_asset_runtime_document_validate(&mesh).code==CORE_OK && core_mesh_asset_runtime_document_save_file(&mesh,path).code==CORE_OK;
    core_mesh_asset_runtime_document_free(&mesh);if(!ok)return false;
    char source[65536],source_sha[65],mesh_sha[65],topology_sha[65];size_t bytes=0;
    if(connected_mechanics_sim_project_serialize(&c->project_session.document,source,sizeof(source),&bytes).code!=CONNECTED_MECHANICS_PROJECT_OK)return false;
    cms_surface_sha256(source,bytes,source_sha);cms_surface_sha256(topology,used,topology_sha);
    FILE *f=fopen(path,"rb");if(!f)return false;char data[32768];size_t size=fread(data,1,sizeof(data),f);ok=!ferror(f) && feof(f) && size>0;fclose(f);if(!ok)return false;cms_surface_sha256(data,size,mesh_sha);
    /* Deterministic envelope: source text is a separate JSON string, escaped by cJSON. */
    char *text=cms_surface_manifest(c,source,source_sha,mesh_sha,topology_sha);if(!text)return false;
    size_t len=strlen(text);ok=len<capacity;if(ok)memcpy(manifest,text,len+1);free(text);return ok;
}
