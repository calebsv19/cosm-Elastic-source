#include "connected_mechanics_sim/mechanics/mechanics_mixed_contact.h"
#include "connected_mechanics_sim/mechanics/mechanics_preset.h"

#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_cloth.h"
#include "connected_mechanics_sim/mechanics/mechanics_strand.h"
#include "connected_mechanics_sim/mechanics/mechanics_world.h"

#include "connected_mechanics_sim/mechanics/mechanics_deformable.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static bool rename_fixture(ConnectedMechanicsDynamicAssembly *assembly, const char *id) {
    int written;
    if (assembly == NULL || id == NULL) return false;
    written = snprintf(assembly->fixture_id, sizeof(assembly->fixture_id), "%s", id);
    return written >= 0 && (size_t)written < sizeof(assembly->fixture_id) &&
        connected_mechanics_sim_dynamic_assembly_validate(assembly);
}

static bool seed_rope_self_contact(ConnectedMechanicsDynamicAssembly *assembly) {
    if (!connected_mechanics_sim_strand_seed_hanging_rope(assembly)) return false;
    assembly->particle_contact_radius_m = 0.045;
    assembly->contact_iterations = 4u;
    assembly->self_contact_enabled = true;
    return rename_fixture(assembly, "rope_self_contact_v1");
}

static bool seed_hair_crosswind(ConnectedMechanicsDynamicAssembly *assembly) {
    if (!connected_mechanics_sim_strand_seed_hair_wind(assembly)) return false;
    assembly->wind_amplitude_n = 0.32;
    assembly->wind_frequency_rad_per_s = 3.20;
    assembly->constraint_iterations = 16u;
    return rename_fixture(assembly, "hair_crosswind_v1");
}

static bool seed_cloth_wind_drapery(ConnectedMechanicsDynamicAssembly *assembly) {
    if (!connected_mechanics_sim_cloth_seed_hanging_patch(assembly)) return false;
    assembly->wind_amplitude_n = 0.18;
    assembly->wind_frequency_rad_per_s = 1.37;
    assembly->particle_contact_radius_m = 0.035;
    assembly->contact_iterations = 4u;
    assembly->self_contact_enabled = true;
    return rename_fixture(assembly, "cloth_wind_drapery_v1");
}

static bool seed_cloth_obstacle_push(ConnectedMechanicsDynamicAssembly *assembly) {
    ConnectedMechanicsDynamicKinematicBody *body;
    if (!connected_mechanics_sim_cloth_seed_hanging_patch_floor_box(assembly)) return false;
    assembly->kinematic_body_count = 1u;
    body = &assembly->kinematic_bodies[0];
    (void)snprintf(body->id, sizeof(body->id), "%s", "obstacle_push_disc");
    body->authored_x_m = -0.72;
    body->authored_y_m = 0.88;
    body->velocity_x_m_per_s = 0.50;
    body->radius_m = 0.085;
    body->friction = 0.30;
    return rename_fixture(assembly, "cloth_obstacle_push_v1");
}

static bool seed_long_rope(ConnectedMechanicsDynamicAssembly *assembly) {
    /* This capacity fixture uses all 16 bounded particle slots with a real
     * fixed root plus complete stretch and bend topology. */
    {
        size_t i, index = 0u;
        memset(assembly, 0, sizeof(*assembly));
        (void)snprintf(assembly->fixture_id, sizeof(assembly->fixture_id), "%s", "rope_long_contact_v1");
        assembly->gravity_y_m_per_s2 = -9.81; assembly->linear_damping_n_s_per_m = 0.14;
        assembly->particle_contact_radius_m = 0.035; assembly->constraint_iterations = 14u;
        assembly->contact_iterations = 4u; assembly->self_contact_enabled = true; assembly->node_count = 16u;
        for (i = 0u; i < 16u; ++i) {
            (void)snprintf(assembly->nodes[i].id, sizeof(assembly->nodes[i].id), "long_rope_%02zu", i);
            assembly->nodes[i].authored_x_m = 0.10 * sin((double)i * 0.45);
            assembly->nodes[i].authored_y_m = 1.35 - (double)i * 0.095;
            assembly->nodes[i].mass_kg = 0.045;
            assembly->nodes[i].fixed = i == 0u;
            if (i > 0u) { ConnectedMechanicsDynamicConstraint *c = &assembly->constraints[index++];
                (void)snprintf(c->id, sizeof(c->id), "long_stretch_%02zu", i); c->kind = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE; c->family = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH; c->node_a_index = (uint32_t)(i - 1u); c->node_b_index = (uint32_t)i; c->rest_length_m = hypot(assembly->nodes[i].authored_x_m - assembly->nodes[i-1u].authored_x_m, assembly->nodes[i].authored_y_m - assembly->nodes[i-1u].authored_y_m); c->compliance_m_per_n = 0.02; }
            if (i > 1u) { ConnectedMechanicsDynamicConstraint *c = &assembly->constraints[index++];
                (void)snprintf(c->id, sizeof(c->id), "long_bend_%02zu", i); c->kind = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE; c->family = CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_BEND; c->node_a_index = (uint32_t)(i - 2u); c->node_b_index = (uint32_t)i; c->rest_length_m = hypot(assembly->nodes[i].authored_x_m - assembly->nodes[i-2u].authored_x_m, assembly->nodes[i].authored_y_m - assembly->nodes[i-2u].authored_y_m); c->compliance_m_per_n = 0.002; }
        }
        assembly->constraint_count = index;
    }
    return connected_mechanics_sim_dynamic_assembly_validate(assembly);
}

#define DYNAMIC_PRESET(id, label, group, summary, seed) {id, label, group, summary, seed, NULL}
#define RIGID_PRESET(id, label, summary, seed) {id, label, "Rigid 2D", summary, NULL, seed}
static const ConnectedMechanicsMechanicsPreset PRESETS[] = {
    DYNAMIC_PRESET("vertical_spring_weight_v1", "Vertical Spring + Weight", "Foundations", "Single spring-damper baseline", connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight),
    DYNAMIC_PRESET("two_mass_chain_v1", "Two-Mass Chain", "Foundations", "Coupled spring-damper baseline", connected_mechanics_sim_dynamic_assembly_seed_two_mass_chain),
    DYNAMIC_PRESET("rope_hanging_v1", "Hanging Rope", "Strands", "Pinned stretch and bend chain", connected_mechanics_sim_strand_seed_hanging_rope),
    DYNAMIC_PRESET("hair_tuft_wind_v1", "Wind Hair Tuft", "Strands", "Pinned strand under deterministic wind", connected_mechanics_sim_strand_seed_hair_wind),
    DYNAMIC_PRESET("rope_self_contact_v1", "Rope Self Contact", "Strands", "Self-contact policy and topology exclusions", seed_rope_self_contact),
    DYNAMIC_PRESET("hair_crosswind_v1", "Hair Crosswind Stress", "Strands", "Higher-amplitude deterministic wind", seed_hair_crosswind),
    DYNAMIC_PRESET("cloth_hanging_patch_v1", "Hanging Cloth Patch", "Cloth", "Pinned 3x3 stretch, shear, bend, area", connected_mechanics_sim_cloth_seed_hanging_patch),
    DYNAMIC_PRESET("cloth_hanging_patch_floor_v1", "Cloth on Static Floor", "Cloth", "Static floor contact and settling", connected_mechanics_sim_cloth_seed_hanging_patch_on_floor),
    DYNAMIC_PRESET("cloth_kinematic_impact_v1", "Cloth Kinematic Impact", "Cloth", "Swept disc impact", connected_mechanics_sim_cloth_seed_hanging_patch_kinematic_impact),
    DYNAMIC_PRESET("cloth_kinematic_anchor_block_v1", "Kinematic Anchor Stop", "Cloth", "Attachment-held point blocking", connected_mechanics_sim_cloth_seed_hanging_patch_kinematic_anchor_block),
    DYNAMIC_PRESET("cloth_hanging_patch_floor_box_v", "Cloth Floor + Box", "Cloth", "Static floor and obstacle", connected_mechanics_sim_cloth_seed_hanging_patch_floor_box),
    DYNAMIC_PRESET("cloth_folded_self_contact_v1", "Folded Cloth Self Contact", "Cloth", "Layer separation proof", connected_mechanics_sim_cloth_seed_folded_strip_self_contact),
    DYNAMIC_PRESET("strand_pair_kinematic_push_v1", "Hanging Strand Pair Push", "Strands", "Two pinned strands contacted by a swept disc", connected_mechanics_sim_strand_seed_hanging_pair_kinematic_push),
    DYNAMIC_PRESET("cloth_wind_drapery_v1", "Cloth Wind Drapery", "Cloth", "Wind, self-contact, and cloth constraints", seed_cloth_wind_drapery),
    DYNAMIC_PRESET("cloth_obstacle_push_v1", "Cloth Obstacle Push", "Cloth", "Floor, box, and swept disc", seed_cloth_obstacle_push),
    DYNAMIC_PRESET("rope_long_contact_v1", "Long Rope Contact", "Strands", "16-particle rope capacity proof", seed_long_rope),
    DYNAMIC_PRESET("cloth_dense_grid_v1", "Dense Cloth Grid", "Cloth", "16-particle stretch-grid capacity proof", connected_mechanics_sim_cloth_seed_dense_stretch_grid),
    RIGID_PRESET("rigid_rotor_contact_v1", "Rigid Rotor + Hinge", "Torque-driven hinged rigid bodies", connected_mechanics_sim_rigid_seed_rotor_contact),
    RIGID_PRESET("rigid_pulley_counterweight_v1", "Fixed-Axis Pulley", "Massless rope-length counterweight", connected_mechanics_sim_rigid_seed_pulley_counterweight),
    DYNAMIC_PRESET("tension_rope_v1", "Tension Rope - Slack Drop", "Deformables", "Slack-to-taut unilateral links", connected_mechanics_sim_seed_tension_rope),
    DYNAMIC_PRESET("bending_strand_v1", "Bending Strand - Cantilever", "Deformables", "Signed rest-angle recovery under gravity", connected_mechanics_sim_seed_bending_strand),
    DYNAMIC_PRESET("soft_patch_drop_v1", "Soft Patch - Area Drop", "Deformables", "Closed triangulated elastic patch on floor", connected_mechanics_sim_seed_soft_patch),
    {"rope_rigid_load_v1","Rope + Rigid Load","Coupled 2D","Offset bidirectional attachment",connected_mechanics_sim_seed_coupled_rope,connected_mechanics_sim_seed_coupled_body},
    {"mixed_circle_patch_v1","Circle Hits Suspended Patch","Mixed contact","Two-way circle impact",connected_mechanics_sim_seed_contact_patch,connected_mechanics_sim_seed_contact_circle},
    {"mixed_patch_box_v1","Patch on Moving Box","Mixed contact","Two-way box impact",connected_mechanics_sim_seed_contact_drop,connected_mechanics_sim_seed_contact_box},
    {"mixed_rope_floor_v1","Attached Load Meets Floor","Mixed contact","Contact and attachment",connected_mechanics_sim_seed_contact_rope,connected_mechanics_sim_seed_contact_load_floor},
    {"mixed_edge_rope_v1","Disc Between Rope Nodes","Boundary contact","Edge interior contact",connected_mechanics_sim_seed_edge_rope,connected_mechanics_sim_seed_edge_circle},
    {"mixed_edge_patch_v1","Patch Boundary on Box","Boundary contact","Explicit exterior edges",connected_mechanics_sim_seed_edge_patch,connected_mechanics_sim_seed_contact_box}
};
#undef DYNAMIC_PRESET
#undef RIGID_PRESET

static const ConnectedMechanicsMechanicsProofSpec PROOFS[] = {
    {"spring baseline", 120u, 1.0 / 480.0, 2u, 0u, 0u, 2.0}, {"coupled spring baseline",120u,1.0/480.0,3u,0u,0u,2.0},
    {"rope sag",240u,1.0/480.0,8u,13u,0u,0.5}, {"wind strand",240u,1.0/480.0,6u,9u,0u,0.5},
    {"rope topology self contact",240u,1.0/480.0,8u,13u,0u,0.5}, {"hair wind stress",240u,1.0/480.0,6u,9u,0u,0.5},
    {"cloth hang",240u,1.0/480.0,9u,32u,0u,0.5}, {"cloth floor",240u,1.0/480.0,9u,32u,0u,0.5},
    {"cloth impact",360u,1.0/480.0,9u,32u,1u,0.5}, {"anchor block",360u,1.0/480.0,9u,32u,0u,0.5},
    {"cloth obstacle",64u,1.0/480.0,9u,32u,0u,10.0}, {"fold separation",120u,1.0/480.0,4u,4u,1u,10.0},
    {"strand pair push",360u,1.0/480.0,4u,4u,1u,0.5}, {"wind drapery",360u,1.0/480.0,9u,32u,0u,0.5},
    {"obstacle push",360u,1.0/480.0,9u,32u,0u,0.5}, {"long rope capacity",360u,1.0/480.0,16u,30u,0u,1.0},
    {"dense cloth capacity",360u,1.0/480.0,16u,26u,0u,0.5},
    {"rigid hinge rotation",240u,1.0/480.0,2u,1u,0u,0.08},
    {"fixed-axis pulley",360u,1.0/480.0,3u,1u,0u,0.08},
    {"slack to taut rope",960u,1.0/480.0,8u,7u,0u,0.02},
    {"rest angle cantilever",960u,1.0/480.0,7u,11u,0u,0.2},
    {"closed area floor drop",960u,1.0/480.0,9u,24u,1u,0.2},
    {"two-way rigid attachment",960u,1.0/480.0,9u,8u,0u,0.03},
    {"circle patch",960u,1.0/480.0,9u,24u,1u,.2},
    {"patch box",960u,1.0/480.0,9u,24u,1u,.2},
    {"load floor",960u,1.0/480.0,8u,7u,0u,.1},
    {"edge rope",960u,1.0/480.0,8u,7u,0u,.1},
    {"edge patch",960u,1.0/480.0,9u,24u,1u,.2}
};

size_t connected_mechanics_sim_mechanics_preset_count(void) {
    return sizeof(PRESETS) / sizeof(PRESETS[0]);
}

const ConnectedMechanicsMechanicsPreset *connected_mechanics_sim_mechanics_preset_at(size_t index) {
    return index < connected_mechanics_sim_mechanics_preset_count() ? &PRESETS[index] : NULL;
}

const ConnectedMechanicsMechanicsPreset *connected_mechanics_sim_mechanics_preset_find(const char *id) {
    size_t index;
    if (id == NULL) return NULL;
    for (index = 0u; index < connected_mechanics_sim_mechanics_preset_count(); ++index) {
        if (strcmp(PRESETS[index].id, id) == 0) return &PRESETS[index];
    }
    return NULL;
}

bool connected_mechanics_sim_mechanics_preset_seed(
    const ConnectedMechanicsMechanicsPreset *preset,
    ConnectedMechanicsDynamicAssembly *assembly) {
    return preset != NULL && preset->seed != NULL && preset->seed(assembly) &&
        strcmp(preset->id, assembly->fixture_id) == 0;
}

bool connected_mechanics_sim_mechanics_preset_seed_rigid(
    const ConnectedMechanicsMechanicsPreset *preset, ConnectedMechanicsRigidWorld *world) {
    return preset != NULL && preset->rigid_seed != NULL && preset->rigid_seed(world);
}

const ConnectedMechanicsMechanicsProofSpec *connected_mechanics_sim_mechanics_preset_proof_at(size_t index) {
    return index < connected_mechanics_sim_mechanics_preset_count() ? &PROOFS[index] : NULL;
}

static uint64_t digest_bytes(const void *state, size_t byte_count) {
    const unsigned char *bytes = (const unsigned char *)state; uint64_t hash = UINT64_C(1469598103934665603); size_t i;
    for (i = 0u; i < byte_count; ++i) { hash ^= bytes[i]; hash *= UINT64_C(1099511628211); } return hash;
}

bool connected_mechanics_sim_mechanics_preset_run_proof(const ConnectedMechanicsMechanicsPreset *preset,
    const ConnectedMechanicsMechanicsProofSpec *spec, ConnectedMechanicsMechanicsProofResult *result) {
    ConnectedMechanicsDynamicAssembly assembly; ConnectedMechanicsCompiledWorld world; ConnectedMechanicsWorldState state; ConnectedMechanicsWorldScratch scratch; ConnectedMechanicsDynamicRuntime published; ConnectedMechanicsWorldDiagnostics diagnostics; size_t step; size_t peak = 0u;
    if (result == NULL || preset == NULL || spec == NULL) return false;
    if(preset->rigid_seed && preset->seed) {
        ConnectedMechanicsMixedScene2D scene;ConnectedMechanicsRigidWorld rigid;ConnectedMechanicsRigidWorldState rs;ConnectedMechanicsRigidWorldDiagnostics rd;
        if(!preset->seed(&assembly)||!preset->rigid_seed(&rigid)||!connected_mechanics_sim_mixed_scene2d_from_preset(preset->id,preset->label,&assembly,&rigid,&scene))return false;
        if(!connected_mechanics_sim_coupling_configure_preset(&scene))return false;
        if(!connected_mechanics_sim_world_runtime_reset(&assembly,&world,&state,&scratch,&published,&diagnostics)||!connected_mechanics_sim_rigid_world_reset(&rigid,&rs,&rd))return false;
        for(step=0;step<spec->horizon_steps;++step)if(!connected_mechanics_sim_coupled_step(&scene,&world,&state,&scratch,&published,&rs,spec->fixed_dt_seconds))return false;
        memset(result,0,sizeof(*result));result->replay_digest=digest_bytes(&state,sizeof(state))^digest_bytes(&rs,sizeof(rs));
        result->maximum_residual_m=state.constraint_diagnostics.maximum_residual_m;result->finite=true;
        result->accepted=result->maximum_residual_m<=spec->maximum_residual_m;return result->accepted;
    }
    if (preset->rigid_seed != NULL) {
        ConnectedMechanicsRigidWorld rigid_world;
        ConnectedMechanicsRigidWorldState rigid_state;
        ConnectedMechanicsRigidWorldDiagnostics rigid_diagnostics;
        if (!connected_mechanics_sim_mechanics_preset_seed_rigid(preset, &rigid_world) ||
            !connected_mechanics_sim_rigid_world_reset(&rigid_world, &rigid_state, &rigid_diagnostics)) return false;
        for (step = 0u; step < spec->horizon_steps; ++step) {
            if (!connected_mechanics_sim_rigid_world_step(&rigid_world, &rigid_state,
                    spec->fixed_dt_seconds, &rigid_diagnostics)) return false;
        }
        memset(result, 0, sizeof(*result));
        result->replay_digest = digest_bytes(&rigid_state, sizeof(rigid_state));
        result->peak_contacts = rigid_diagnostics.contact_count;
        result->maximum_residual_m = rigid_diagnostics.maximum_joint_residual_m;
        result->finite = rigid_diagnostics.finite;
        result->accepted = result->finite && rigid_world.body_count <= spec->maximum_particles &&
            rigid_world.joint_count <= spec->maximum_constraints &&
            result->peak_contacts >= spec->minimum_peak_contacts &&
            result->maximum_residual_m <= spec->maximum_residual_m;
        return result->accepted;
    }
    if (!connected_mechanics_sim_mechanics_preset_seed(preset, &assembly)) return false;
    memset(&state, 0, sizeof(state)); memset(&scratch, 0, sizeof(scratch)); memset(&diagnostics, 0, sizeof(diagnostics));
    if (!connected_mechanics_sim_world_runtime_reset(&assembly, &world, &state, &scratch, &published, &diagnostics)) return false;
    for (step = 0u; step < spec->horizon_steps; ++step) { if (!connected_mechanics_sim_world_step(&world, &state, &scratch, spec->fixed_dt_seconds, &published, &diagnostics)) return false; if (state.measurements.contact_count > peak) peak = state.measurements.contact_count; }
    memset(result, 0, sizeof(*result)); result->replay_digest = digest_bytes(&state, sizeof(state)); result->peak_contacts = peak; result->maximum_residual_m = state.constraint_diagnostics.maximum_residual_m; result->finite = diagnostics.code == CONNECTED_MECHANICS_WORLD_OK;
    result->accepted = result->finite && world.particle_count <= spec->maximum_particles && world.constraint_count <= spec->maximum_constraints && peak >= spec->minimum_peak_contacts && result->maximum_residual_m <= spec->maximum_residual_m;
    return result->accepted;
}
