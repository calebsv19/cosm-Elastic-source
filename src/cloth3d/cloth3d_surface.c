#include "connected_mechanics_sim/surface/surface.h"
#include "connected_mechanics_sim/project/project.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
bool cms_c3_surface_preflight(const ConnectedMechanicsAppContext *c,char *message,size_t cap){
 bool ok=c && c->cloth3d_active && c->project_session.document.active_system==CONNECTED_MECHANICS_ACTIVE_SYSTEM_SURFACE3D &&
 c->project_session.document.cloth3d_source_present && c->sim_loop.paused && !c->sim_loop.single_step_requested && c->sim_loop.accumulator_seconds==0 &&
 !c->dynamic_edit_mode && !c->rigid_edit_mode && c->command_system.run_state!=CONNECTED_MECHANICS_RUN_FAULTED &&
 c->sim_loop.tick_index<=cms_c3_export_horizon(&c->cloth3d_world.source) && c->cloth3d_world.steps==c->sim_loop.tick_index*c->cloth3d_world.source.substeps &&
 fabs(c->sim_loop.policy.fixed_dt_seconds-1./120)<1e-15 && fabs(c->cloth3d_world.time_s-c->sim_loop.simulation_time_seconds)<1e-10 &&
 !memcmp(&c->cloth3d_world.source,&c->project_session.document.cloth3d_source,sizeof(CmsCloth3dSource)) && cms_c3_world_valid(&c->cloth3d_world);
 if(message&&cap)snprintf(message,cap,"%s",ok?"Ready: accepted 5/9 grid 3D open cloth; computed normals; meters; frame v2.":"Pause accepted 3D cloth within its qualified export horizon; finish drafts; source, clock and state must agree.");return ok;
}
bool cms_c3_surface_write(const ConnectedMechanicsAppContext *c,const char *path,char *manifest,size_t cap){
 if(!path||!manifest||!cms_c3_surface_preflight(c,NULL,0))return false;const CmsCloth3dWorld *w=&c->cloth3d_world;
 CoreMeshAssetRuntimeDocument mesh;core_mesh_asset_runtime_document_init(&mesh);
 bool ok=core_mesh_asset_runtime_document_set_vertex_count(&mesh,w->point_count).code==CORE_OK && core_mesh_asset_runtime_document_set_triangle_count(&mesh,w->triangle_count).code==CORE_OK && core_mesh_asset_runtime_document_set_surface_group_count(&mesh,1).code==CORE_OK;
 if(!ok){core_mesh_asset_runtime_document_free(&mesh);return false;}
 strcpy(mesh.contract.asset_id,"cms_cloth_surface_v1");strcpy(mesh.contract.source_asset_id,"cms_cloth_surface_v1");mesh.contract.asset_type=CORE_MESH_ASSET_TYPE_SOLID_MESH;
 mesh.contract.pivot.axis_u=(CoreObjectVec3){1,0,0};mesh.contract.pivot.axis_v=(CoreObjectVec3){0,1,0};mesh.contract.pivot.normal=(CoreObjectVec3){0,0,1};mesh.contract.topology_closed_volume=false;mesh.contract.topology_manifold_expected=true;
 mesh.vertex_normal_count=w->point_count;mesh.normal_provenance=CORE_MESH_ASSET_RUNTIME_NORMAL_PROVENANCE_GENERATED_SMOOTH;
 /* Derive normals from a private accepted copy; never trust a mutable cache. */
 CmsCloth3dWorld copy=*w;if(!cms_c3_measure(&copy)){core_mesh_asset_runtime_document_free(&mesh);return false;}
 for(unsigned i=0;i<w->point_count;i++){
   CmsVec3 p=w->position[i],n=copy.normal[i];mesh.vertices[i].position=(CoreObjectVec3){p.x,p.y,p.z};mesh.vertices[i].normal=(CoreObjectVec3){n.x,n.y,n.z};
   if(i==0)mesh.contract.local_bounds.min=mesh.contract.local_bounds.max=mesh.vertices[i].position;
#define BOUNDS(axis) mesh.contract.local_bounds.min.axis=fmin(mesh.contract.local_bounds.min.axis,p.axis);mesh.contract.local_bounds.max.axis=fmax(mesh.contract.local_bounds.max.axis,p.axis)
   BOUNDS(x);BOUNDS(y);BOUNDS(z);
#undef BOUNDS
 }
 char topology[8192];size_t used=0;
 for(unsigned i=0;i<w->triangle_count;i++){const uint32_t *v=w->triangles[i].v;mesh.triangles[i].a=v[0];mesh.triangles[i].b=v[1];mesh.triangles[i].c=v[2];strcpy(mesh.triangles[i].surface_group_id,"cloth_front");int n=snprintf(topology+used,sizeof(topology)-used,"%u,%u,%u;",v[0],v[1],v[2]);if(n<0||(size_t)n>=sizeof(topology)-used){ok=false;break;}used+=(size_t)n;}
 strcpy(mesh.surface_groups[0].group_id,"cloth_front");mesh.surface_groups[0].triangle_count=w->triangle_count;
 if(ok)ok=core_mesh_asset_runtime_document_validate(&mesh).code==CORE_OK&&core_mesh_asset_runtime_document_save_file(&mesh,path).code==CORE_OK;core_mesh_asset_runtime_document_free(&mesh);if(!ok)return false;
 char source[65536],source_sha[65],mesh_sha[65],topology_sha[65],data[65536];size_t bytes;
 if(connected_mechanics_sim_project_serialize(&c->project_session.document,source,sizeof(source),&bytes).code!=CONNECTED_MECHANICS_PROJECT_OK)return false;
 cms_surface_sha256(source,bytes,source_sha);cms_surface_sha256(topology,used,topology_sha);FILE *f=fopen(path,"rb");if(!f)return false;bytes=fread(data,1,sizeof(data),f);ok=!ferror(f)&&feof(f)&&bytes>0;fclose(f);if(!ok)return false;cms_surface_sha256(data,bytes,mesh_sha);
 char *text=cms_surface_manifest(c,source,source_sha,mesh_sha,topology_sha);if(!text)return false;size_t n=strlen(text);ok=n<cap;if(ok)memcpy(manifest,text,n+1);free(text);return ok;
}
