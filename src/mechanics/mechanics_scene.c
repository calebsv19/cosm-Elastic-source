#include <math.h>
#include "connected_mechanics_sim/mechanics/mechanics_mixed_contact.h"
#include "connected_mechanics_sim/mechanics/mechanics_scene.h"

#include "connected_mechanics_sim/mechanics/mechanics.h"

#include <stdio.h>
#include <string.h>

static bool valid_id(const char *id) { return id != NULL && id[0] != '\0'; }

bool connected_mechanics_sim_scene2d_from_assembly(const char *scene_id,
    const ConnectedMechanicsDynamicAssembly *assembly, ConnectedMechanicsScene2D *scene) {
    if (!valid_id(scene_id) || assembly == NULL || scene == NULL ||
        !connected_mechanics_sim_dynamic_assembly_validate(assembly) || assembly->contact_materials.version) return false;
    memset(scene, 0, sizeof(*scene));
    scene->version = assembly->mass_decay_per_s>0 ? 2u : CONNECTED_MECHANICS_SCENE_2D_VERSION;
    (void)snprintf(scene->scene_id, sizeof(scene->scene_id), "%s", scene_id);
    memcpy(scene->particles, assembly->nodes, sizeof(scene->particles));
    memcpy(scene->connections, assembly->connectors, sizeof(scene->connections));
    memcpy(scene->constraints, assembly->constraints, sizeof(scene->constraints));
    memcpy(scene->colliders, assembly->static_colliders, sizeof(scene->colliders));
    memcpy(scene->kinematic_actors, assembly->kinematic_bodies, sizeof(scene->kinematic_actors));
    scene->particle_count = assembly->node_count; scene->connection_count = assembly->connector_count;
    scene->constraint_count = assembly->constraint_count; scene->collider_count = assembly->static_collider_count;
    scene->kinematic_actor_count = assembly->kinematic_body_count;
    scene->linear_damping_n_s_per_m = assembly->linear_damping_n_s_per_m;
    scene->particle_contact_radius_m = assembly->particle_contact_radius_m;
    scene->momentum_policy = assembly->momentum_policy;
    scene->friction_policy = assembly->friction_policy;
    scene->surface_material = assembly->surface_material;
    scene->constraint_iterations = assembly->constraint_iterations;
    scene->contact_iterations = assembly->contact_iterations;
    scene->self_contact_enabled = assembly->self_contact_enabled;
    scene->field_count = 2u;
    (void)snprintf(scene->fields[0].id, sizeof(scene->fields[0].id), "%s", "gravity");
    scene->fields[0].kind = CONNECTED_MECHANICS_SCENE_FIELD_GRAVITY;
    scene->fields[0].x = assembly->gravity_x_m_per_s2; scene->fields[0].y = assembly->gravity_y_m_per_s2;
    (void)snprintf(scene->fields[1].id, sizeof(scene->fields[1].id), "%s", "wind");
    scene->fields[1].kind = CONNECTED_MECHANICS_SCENE_FIELD_WIND;
    scene->fields[1].x = assembly->wind_amplitude_n; scene->fields[1].frequency_rad_per_s = assembly->wind_frequency_rad_per_s;
    if(assembly->mass_decay_per_s>0) {
        scene->field_count=3;
        snprintf(scene->fields[2].id,sizeof(scene->fields[2].id),"mass_decay");
        scene->fields[2].kind=CONNECTED_MECHANICS_SCENE_FIELD_MASS_DECAY;
        scene->fields[2].x=assembly->mass_decay_per_s;
    }
    scene->probe_count = 1u;
    (void)snprintf(scene->probes[0].id, sizeof(scene->probes[0].id), "%s", "primary_particle");
    scene->probes[0].kind = CONNECTED_MECHANICS_SCENE_PROBE_PARTICLE;
    return connected_mechanics_sim_scene2d_validate(scene);
}

bool connected_mechanics_sim_scene2d_validate(const ConnectedMechanicsScene2D *scene) {
    ConnectedMechanicsDynamicAssembly assembly;
    size_t index;
    if (scene == NULL || (scene->version != 1u && scene->version != 2u) || !valid_id(scene->scene_id) ||
        (scene->field_count != (scene->version==2u?3u:2u)) || scene->probe_count > CONNECTED_MECHANICS_SCENE_PROBE_CAPACITY) return false;
    for (index = 0u; index < scene->field_count; ++index)
        if (!valid_id(scene->fields[index].id) || scene->fields[index].kind < CONNECTED_MECHANICS_SCENE_FIELD_GRAVITY ||
            scene->fields[index].kind > (scene->version==2u?CONNECTED_MECHANICS_SCENE_FIELD_MASS_DECAY:CONNECTED_MECHANICS_SCENE_FIELD_WIND)) return false;
    for (index = 0u; index < scene->probe_count; ++index) {
        const ConnectedMechanicsSceneProbe *probe = &scene->probes[index];
        if (!valid_id(probe->id) || probe->kind < CONNECTED_MECHANICS_SCENE_PROBE_PARTICLE ||
            probe->kind > CONNECTED_MECHANICS_SCENE_PROBE_CONSTRAINT) return false;
        if ((probe->kind == CONNECTED_MECHANICS_SCENE_PROBE_PARTICLE && probe->source_index >= scene->particle_count) ||
            (probe->kind == CONNECTED_MECHANICS_SCENE_PROBE_CONSTRAINT && probe->source_index >= scene->constraint_count) ||
            (probe->kind == CONNECTED_MECHANICS_SCENE_PROBE_CONTACT && probe->source_index != 0u)) return false;
    }
    return connected_mechanics_sim_scene2d_compile(scene, &assembly);
}

bool connected_mechanics_sim_scene2d_compile(const ConnectedMechanicsScene2D *scene,
    ConnectedMechanicsDynamicAssembly *assembly) {
    size_t index;
    if (scene == NULL || assembly == NULL || (scene->version != 1u && scene->version != 2u) ||
        scene->particle_count > CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY ||
        scene->connection_count > CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY ||
        scene->constraint_count > CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY ||
        scene->collider_count > CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY ||
        scene->kinematic_actor_count > CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY || (scene->field_count != (scene->version==2u?3u:2u))) return false;
    if(scene->version==2u && (scene->fields[0].kind!=CONNECTED_MECHANICS_SCENE_FIELD_GRAVITY ||
       scene->fields[1].kind!=CONNECTED_MECHANICS_SCENE_FIELD_WIND ||
       scene->fields[2].kind!=CONNECTED_MECHANICS_SCENE_FIELD_MASS_DECAY ||
       !isfinite(scene->fields[2].x) || scene->fields[2].x<=0 || scene->fields[2].x>10 ||
       scene->fields[2].y!=0 || scene->fields[2].frequency_rad_per_s!=0))return false;
    memset(assembly, 0, sizeof(*assembly));
    (void)snprintf(assembly->fixture_id, sizeof(assembly->fixture_id), "%s", scene->scene_id);
    memcpy(assembly->nodes, scene->particles, sizeof(assembly->nodes));
    memcpy(assembly->connectors, scene->connections, sizeof(assembly->connectors));
    memcpy(assembly->constraints, scene->constraints, sizeof(assembly->constraints));
    memcpy(assembly->static_colliders, scene->colliders, sizeof(assembly->static_colliders));
    memcpy(assembly->kinematic_bodies, scene->kinematic_actors, sizeof(assembly->kinematic_bodies));
    assembly->node_count = scene->particle_count; assembly->connector_count = scene->connection_count;
    assembly->constraint_count = scene->constraint_count; assembly->static_collider_count = scene->collider_count;
    assembly->kinematic_body_count = scene->kinematic_actor_count;
    assembly->linear_damping_n_s_per_m = scene->linear_damping_n_s_per_m;
    assembly->particle_contact_radius_m = scene->particle_contact_radius_m;
    assembly->momentum_policy = scene->momentum_policy;
    assembly->friction_policy = scene->friction_policy;
    assembly->surface_material = scene->surface_material;
    assembly->constraint_iterations = scene->constraint_iterations; assembly->contact_iterations = scene->contact_iterations;
    assembly->self_contact_enabled = scene->self_contact_enabled;
    for (index = 0u; index < scene->field_count; ++index) {
        if(scene->fields[index].kind==CONNECTED_MECHANICS_SCENE_FIELD_MASS_DECAY && scene->version==2u)assembly->mass_decay_per_s=scene->fields[index].x;
        else if (scene->fields[index].kind == CONNECTED_MECHANICS_SCENE_FIELD_GRAVITY) {
            assembly->gravity_x_m_per_s2 = scene->fields[index].x; assembly->gravity_y_m_per_s2 = scene->fields[index].y;
        } else if (scene->fields[index].kind == CONNECTED_MECHANICS_SCENE_FIELD_WIND) {
            assembly->wind_amplitude_n = scene->fields[index].x; assembly->wind_frequency_rad_per_s = scene->fields[index].frequency_rad_per_s;
        }
    }
    return connected_mechanics_sim_dynamic_assembly_validate(assembly);
}

uint64_t connected_mechanics_sim_scene2d_digest(const ConnectedMechanicsScene2D *scene) {
    const unsigned char *bytes = (const unsigned char *)scene; uint64_t hash = UINT64_C(1469598103934665603); size_t index;
    if (!connected_mechanics_sim_scene2d_validate(scene)) return 0u;
    for (index = 0u; index < sizeof(*scene); ++index) { hash ^= bytes[index]; hash *= UINT64_C(1099511628211); }
    return hash;
}

bool connected_mechanics_sim_mixed_scene2d_from_domains(const char *scene_id,
    const char *label, const ConnectedMechanicsDynamicAssembly *assembly,
    const ConnectedMechanicsRigidWorld *rigid, ConnectedMechanicsMixedScene2D *scene) {
    if (!valid_id(scene_id) || !valid_id(label) || assembly == NULL || scene == NULL ||
        (rigid != NULL && !connected_mechanics_sim_rigid_world_validate(rigid))) return false;
    memset(scene, 0, sizeof(*scene));
    scene->version = CONNECTED_MECHANICS_MIXED_SCENE_VERSION;
    (void)snprintf(scene->scene_id, sizeof(scene->scene_id), "%s", scene_id);
    (void)snprintf(scene->label, sizeof(scene->label), "%s", label);
    if (!connected_mechanics_sim_scene2d_from_assembly(scene_id, assembly, &scene->deformable)) return false;
    scene->rigid_present = rigid != NULL;
    if (rigid != NULL) scene->rigid = *rigid;
    return connected_mechanics_sim_mixed_scene2d_validate(scene);
}

bool connected_mechanics_sim_mixed_scene2d_from_preset(const char *preset_id,
    const char *label, const ConnectedMechanicsDynamicAssembly *assembly,
    const ConnectedMechanicsRigidWorld *rigid, ConnectedMechanicsMixedScene2D *scene) {
    if (!valid_id(preset_id) || !connected_mechanics_sim_mixed_scene2d_from_domains(
            preset_id, label, assembly, rigid, scene)) return false;
    (void)snprintf(scene->derived_from_preset_id, sizeof(scene->derived_from_preset_id), "%s", preset_id);
    return true;
}

bool connected_mechanics_sim_mixed_scene2d_validate(const ConnectedMechanicsMixedScene2D *scene) {
    if (scene == NULL || (scene->version != CONNECTED_MECHANICS_MIXED_SCENE_VERSION && scene->version != 2u && scene->version != 3u && scene->version != 4u && scene->version != 5u && scene->version != 6u) ||
        !valid_id(scene->scene_id) || !valid_id(scene->label) ||
        (scene->derived_from_preset_id[0] != '\0' && !valid_id(scene->derived_from_preset_id)) ||
        strcmp(scene->scene_id, scene->deformable.scene_id) != 0 ||
        !connected_mechanics_sim_scene2d_validate(&scene->deformable)) return false;
    /* Mixed-domain momentum accounting is not yet admitted by policy v1. */
    if(scene->deformable.version!=1u || scene->deformable.momentum_policy || scene->deformable.friction_policy)return false;
    if(scene->coupling_count>CONNECTED_MECHANICS_COUPLING_CAPACITY ||
        (scene->version==1u && scene->coupling_count!=0) || (scene->coupling_count && !scene->rigid_present))return false;
    if(scene->rigid.body_count>CONNECTED_MECHANICS_RIGID_BODY_CAPACITY || scene->contact_mode>3 || scene->boundary_edge_count>24 ||
       (scene->version<3 && (scene->contact_mode || scene->boundary_edge_count)) ||
       (scene->version>=3 && (!scene->contact_mode || !scene->rigid_present ||
         scene->deformable.particle_contact_radius_m<=0 || scene->rigid.joint_count || scene->deformable.kinematic_actor_count)))return false;
    if(scene->contact_mode<2 && scene->boundary_edge_count)return false;
    if(scene->contact_mode>=2 && !scene->boundary_edge_count)return false;
    if(!isfinite(scene->edge_friction) || scene->edge_friction<0 ||
       (scene->version<4 && (scene->edge_friction!=0 || scene->contact_mode==3)) ||
       (scene->version==4 && scene->contact_mode!=3))return false;
    for(size_t i=0;i<24;++i) {
        uint32_t a=scene->boundary_edges[i][0],b=scene->boundary_edges[i][1];
        if(i>=scene->boundary_edge_count) {if(a || b)return false;continue;}
        if(a>=scene->deformable.particle_count || b>=scene->deformable.particle_count || a==b)return false;
        for(size_t j=0;j<i;++j)if((a==scene->boundary_edges[j][0] && b==scene->boundary_edges[j][1]) ||
            (b==scene->boundary_edges[j][0] && a==scene->boundary_edges[j][1]))return false;
    }
    if(scene->contact_mode && (scene->deformable.constraint_iterations!=20 || scene->deformable.self_contact_enabled))return false;
    if(scene->contact_mode)for(size_t i=0;i<scene->deformable.collider_count;++i)
        if(scene->deformable.colliders[i].friction!=0 || scene->deformable.colliders[i].restitution!=0)return false;
    if(scene->contact_mode)for(size_t i=0;i<scene->rigid.body_count;++i) {
        const ConnectedMechanicsRigidBodyDefinition *b=&scene->rigid.bodies[i];
        if(b->material.friction!=0 || b->material.restitution!=0 ||
          (b->mode!=CONNECTED_MECHANICS_RIGID_BODY_STATIC && b->mode!=CONNECTED_MECHANICS_RIGID_BODY_DYNAMIC) ||
          (b->shape.kind!=CORE_COLLISION2D_SHAPE_CIRCLE && b->shape.kind!=CORE_COLLISION2D_SHAPE_BOX))return false;
    }
    if(scene->version==6u){
        for(size_t i=0;i<scene->deformable.field_count;++i)if(scene->deformable.fields[i].kind==CONNECTED_MECHANICS_SCENE_FIELD_WIND && scene->deformable.fields[i].x!=0)return false;
        for(size_t i=0;i<scene->deformable.constraint_count;++i)if(scene->deformable.constraints[i].kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION && scene->deformable.constraints[i].compliance_m_per_n==0)return false;
    }
    const ConnectedMechanicsCoupling empty={0};
    for(size_t i=scene->coupling_count;i<CONNECTED_MECHANICS_COUPLING_CAPACITY;++i)
        if(memcmp(&scene->couplings[i],&empty,sizeof(empty))!=0)return false;
    for(size_t i=0;i<scene->coupling_count;++i) {
        const ConnectedMechanicsCoupling *c=&scene->couplings[i];
        if(memchr(c->id,'\0',sizeof(c->id))==NULL || !valid_id(c->id) || strchr(c->id,',') || strchr(c->id,'\n') || c->particle_index>=scene->deformable.particle_count || c->body_index>=scene->rigid.body_count ||
            !isfinite(c->local_x_m) || !isfinite(c->local_y_m) || !isfinite(c->compliance_m_per_n) || c->compliance_m_per_n<0 || c->compliance_m_per_n>1)return false;
        for(size_t j=0;j<i;++j)if(strcmp(c->id,scene->couplings[j].id)==0 || c->particle_index==scene->couplings[j].particle_index)return false;
    }
    return connected_mechanics_sim_mixed_material_validate(scene) &&
        (!scene->rigid_present || connected_mechanics_sim_rigid_world_validate(&scene->rigid));
}

bool connected_mechanics_sim_mixed_scene2d_compile(const ConnectedMechanicsMixedScene2D *scene,
    ConnectedMechanicsDynamicAssembly *assembly, ConnectedMechanicsRigidWorld *rigid,
    bool *rigid_present) {
    ConnectedMechanicsDynamicAssembly candidate_assembly;
    ConnectedMechanicsRigidWorld candidate_rigid;
    ConnectedMechanicsDynamicRuntime dynamic_state;
    ConnectedMechanicsRigidWorldState rigid_state;
    ConnectedMechanicsRigidWorldDiagnostics rigid_diagnostics;
    if (scene == NULL || assembly == NULL || rigid == NULL || rigid_present == NULL ||
        !connected_mechanics_sim_mixed_scene2d_validate(scene) ||
        !connected_mechanics_sim_scene2d_compile(&scene->deformable, &candidate_assembly)) return false;
    candidate_assembly.contact_materials=scene->contact_materials;
    if(!connected_mechanics_sim_dynamic_runtime_reset(&candidate_assembly, &dynamic_state))return false;
    memset(&candidate_rigid, 0, sizeof(candidate_rigid));
    if (scene->rigid_present) {
        candidate_rigid = scene->rigid;
        if (!connected_mechanics_sim_rigid_world_reset(&candidate_rigid, &rigid_state, &rigid_diagnostics)) return false;
    }
    *assembly = candidate_assembly;
    *rigid = candidate_rigid;
    *rigid_present = scene->rigid_present;
    return true;
}

uint64_t connected_mechanics_sim_mixed_scene2d_digest(const ConnectedMechanicsMixedScene2D *scene) {
    const unsigned char *bytes = (const unsigned char *)scene;
    uint64_t hash = UINT64_C(1469598103934665603);
    size_t index, byte_count;
    if (!connected_mechanics_sim_mixed_scene2d_validate(scene)) return 0u;
    /* Historical identities are native-layout hashes. Keep each version's
     * original extent explicit: future appended fields must not enter v4. */
    switch (scene->version) {
        case 1u: byte_count = offsetof(ConnectedMechanicsMixedScene2D, coupling_count); break;
        case 2u: byte_count = offsetof(ConnectedMechanicsMixedScene2D, contact_mode); break;
        case 3u: byte_count = offsetof(ConnectedMechanicsMixedScene2D, edge_friction); break;
        case 4u: byte_count = offsetof(ConnectedMechanicsMixedScene2D, edge_friction)
            + sizeof(scene->edge_friction); break;
        case 6u:
        case 5u: byte_count = sizeof(*scene); break;
        default: return 0u;
    }
    for (index = 0u; index < byte_count; ++index) {
        hash ^= bytes[index];
        hash *= UINT64_C(1099511628211);
    }
    return hash;
}

void connected_mechanics_sim_mixed_scene2d_readback(
    const ConnectedMechanicsMixedScene2D *scene, bool candidate,
    bool compiled_current, ConnectedMechanicsMixedSceneReadback *out_readback) {
    size_t index;
    if (out_readback == NULL) return;
    memset(out_readback, 0, sizeof(*out_readback));
    out_readback->point_capacity = CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY;
    out_readback->connection_capacity = CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY;
    out_readback->constraint_capacity = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY;
    if (scene == NULL) return;
    out_readback->source_present = true;
    out_readback->candidate = candidate;
    (void)snprintf(out_readback->scene_id, sizeof(out_readback->scene_id), "%s", scene->scene_id);
    (void)snprintf(out_readback->derived_from_preset_id,
        sizeof(out_readback->derived_from_preset_id), "%s", scene->derived_from_preset_id);
    if (!connected_mechanics_sim_mixed_scene2d_validate(scene)) return;
    out_readback->source_valid = true;
    out_readback->compiled_current = !candidate && compiled_current;
    out_readback->source_digest = connected_mechanics_sim_mixed_scene2d_digest(scene);
    out_readback->point_count = scene->deformable.particle_count;
    out_readback->spring_connection_count = scene->deformable.connection_count;
    for (index = 0u; index < scene->deformable.constraint_count; ++index) {
        const ConnectedMechanicsDynamicConstraint *constraint =
            &scene->deformable.constraints[index];
        switch (constraint->family) {
            case CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH:
                out_readback->stretch_count += 1u;
                out_readback->generated_connection_count += 1u;
                break;
            case CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_SHEAR:
                out_readback->shear_count += 1u;
                out_readback->generated_connection_count += 1u;
                break;
            case CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_BEND:
                out_readback->bend_count += 1u;
                out_readback->generated_connection_count += 1u;
                break;
            case CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_AREA:
                out_readback->area_count += 1u;
                break;
            case CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_ATTACHMENT:
                out_readback->attachment_count += 1u;
                break;
            default:
                break;
        }
    }
    out_readback->generated_connection_count += out_readback->spring_connection_count;
}
