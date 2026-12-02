#include "connected_mechanics_sim/surface/surface.h"
#include "../../third_party/codework_shared/shape/external/cjson/cJSON.h"
#include <stdio.h>
static void identity(cJSON *o,const char *key,uint64_t value){char text[24];snprintf(text,sizeof(text),"%llu",(unsigned long long)value);cJSON_AddStringToObject(o,key,text);}
char *cms_surface_manifest(const ConnectedMechanicsAppContext *c,const char *source,const char *source_sha,const char *mesh_sha,const char *topology_sha) {
    cJSON *o=cJSON_CreateObject();if(!o)return NULL;
    bool c3=c->cloth3d_active;
    cJSON_AddStringToObject(o,"schema",c3?"cms_accepted_surface_frame/v2":"cms_accepted_surface_frame/v1");
    if(c3)cJSON_AddStringToObject(o,"mechanics_model",CMS_C3_PROFILE);
    cJSON_AddStringToObject(o,"object_id","cms_cloth_surface_v1");cJSON_AddStringToObject(o,"source_text",source);
    cJSON_AddStringToObject(o,"source_sha256",source_sha);cJSON_AddStringToObject(o,"mesh_sha256",mesh_sha);cJSON_AddStringToObject(o,"topology_sha256",topology_sha);
    cJSON_AddStringToObject(o,"coordinate_system","right_handed_y_up_meters");cJSON_AddStringToObject(o,"canonical_coordinate_system","right_handed_z_up_meters");
    cJSON_AddStringToObject(o,"canonical_transform","core_space_frame_3d_y_up_to_z_up: (x,y,z)->(x,-z,y)");
    cJSON_AddStringToObject(o,"units","meters");cJSON_AddStringToObject(o,"normals",c3?"per_vertex_area_weighted_current_surface":"per_vertex_planar_front_positive_z");cJSON_AddStringToObject(o,"uv_tangents","absent");
    cJSON_AddStringToObject(o,"surface_policy","open_two_sided_no_thickness_no_volume");cJSON_AddStringToObject(o,"continuation","geometry_only_not_checkpoint");
    unsigned grid=c3?c->cloth3d_world.source.grid:5u;
    cJSON_AddNumberToObject(o,"vertex_count",grid*grid);cJSON_AddNumberToObject(o,"triangle_count",2*(grid-1)*(grid-1));
    cJSON *ids=cJSON_AddArrayToObject(o,"vertex_ids");for(unsigned i=0;i<grid*grid;i++){char id[40];snprintf(id,sizeof(id),"cms_cloth_surface_v1:r%uc%u",i/grid,i%grid);cJSON_AddItemToArray(ids,cJSON_CreateString(id));}
    ConnectedMechanicsSessionIdentity s=connected_mechanics_sim_session_identity(c);cJSON *origin=cJSON_AddObjectToObject(o,"origin");
    identity(origin,"session_id",s.session_id);identity(origin,"run_id",s.run_id);identity(origin,"source_revision",s.source_revision);identity(origin,"accepted_revision",s.accepted_revision);
    identity(o,"tick",c->sim_loop.tick_index);cJSON_AddNumberToObject(o,"time_s",c->sim_loop.simulation_time_seconds);cJSON_AddNumberToObject(o,"fixed_dt_s",c->sim_loop.policy.fixed_dt_seconds);
    cJSON_AddStringToObject(o,"solver_profile",c3?CMS_C3_PROFILE:c->scalable_cloth_world.source.solve_profile.profile_id);
    cJSON_AddNumberToObject(o,"solver_substeps",c3?c->cloth3d_world.source.substeps:c->scalable_cloth_world.source.solve_profile.substeps_per_core_tick);
    cJSON_AddNumberToObject(o,"solver_iterations",c3?c->cloth3d_world.source.iterations:c->scalable_cloth_world.source.solve_profile.projection_iterations_per_substep);
    cJSON_AddStringToObject(o,"optical_material","unbound_separate_scene_policy");
    char *text=cJSON_PrintUnformatted(o);cJSON_Delete(o);return text;
}
