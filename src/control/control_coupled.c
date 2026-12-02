#include "control_internal.h"
#include <math.h>
#include <stdio.h>
static void json_number(char value[64], double number) {
    if (isfinite(number))
        snprintf(value, 64, "%.17g", number);
    else
        snprintf(value, 64, "null");
}
static void report_json(CmsOutput *o, const CmsCoupledReport *r, bool available) {
    cms_out(o, "{\"available\":%s,\"reason\":\"%s\"", available ? "true" : "false",
            available ? "" : "No report for the current source and run");
    if (!available) {
        cms_out(o, "}");
        return;
    }
    cms_out(o, ",\"direct_contact_factorizations\":\"%llu\"",
            (unsigned long long)r->direct_contact_factorizations);
    char force[64], contact[64], depth[64], change[64], failed[64];
    json_number(force, r->force_residual_ns);
    json_number(contact, r->contact_residual_mps);
    json_number(depth, r->maximum_depth_m);
    json_number(change, r->nonlinear_velocity_change_mps);
    json_number(failed, r->failed_residual);
    cms_out(o,
            ",\"code\":%u,\"accepted\":%s,\"source_digest\":\"%016llx\",\"start_time_s\":%.17g,"
            "\"interval_s\":%.17g,\"reaction_interval_s\":%.17g,\"microsteps\":%u,\"nonlinear_"
            "iterations\":%u,\"factorizations\":\"%llu\",\"contact_sweeps\":%u,\"contact_block_"
            "updates\":\"%llu\",\"contact_hits\":\"%llu\",\"unique_pairs\":%zu,\"features\":%zu,"
            "\"reactions\":%zu,\"force_residual_ns\":%s,\"contact_residual_mps\":%s,\"maximum_"
            "depth_m\":%s,\"nonlinear_velocity_change_mps\":%s",
            (unsigned)r->code, r->accepted ? "true" : "false", (unsigned long long)r->source_digest,
            r->start_time_s, r->dt_s, r->reaction_interval_s, r->microsteps,
            r->nonlinear_iterations, (unsigned long long)r->factorization_count, r->contact_sweeps,
            (unsigned long long)r->work, (unsigned long long)r->contact_hits, r->unique_pairs,
            r->contact_count, r->reaction_count, force, contact, depth, change);
    cms_out(
        o,
        ",\"failed_feature\":{\"available\":%s,\"exact\":%s,\"kind\":%u,\"index\":%u,\"axis\":%u,"
        "\"residual\":%s,\"selection\":\"largest geometric residual among last attempted rows; not "
        "an accepted "
        "contact\",\"nodes\":[%u,%u],\"bodies\":[%u,%u],\"feature\":%u},\"fixed_anchor_support\":{"
        "\"available\":false,\"reason\":\"Fixed nodes are eliminated; external holding reaction is "
        "not reconstructed\"},\"friction_dissipation\":{\"available\":false,\"reason\":\"Signed "
        "generalized contact work is reported; discrete slip work is not a separate certified heat "
        "quantity\"}",
        r->failed_feature_available ? "true" : "false", r->failed_feature_exact ? "true" : "false",
        r->failed_kind, r->failed_index, r->failed_axis, failed, r->failed_feature.node_a,
        r->failed_feature.node_b, r->failed_feature.body_a, r->failed_feature.body_b,
        r->failed_feature.feature);
    cms_out(o,
            ",\"cumulative_ledger\":{\"initial_energy_j\":%.17g,\"external_work_j\":%.17g,"
            "\"damping_loss_j\":%.17g,\"contact_work_j\":%.17g,\"constraint_work_j\":%.17g,"
            "\"integration_defect_j\":%.17g},\"ledger\":{\"available\":%s,\"scope\":\"last solver "
            "call; signed endpoint impulse work; authored force work positive into system; damping "
            "loss positive out; defect is measured closure, not a separate "
            "projection\",\"kinetic_j\":%.17g,\"elastic_j\":%.17g,\"gravity_j\":%.17g,\"external_"
            "work_j\":%.17g,\"damping_loss_j\":%.17g,\"contact_work_j\":%.17g,\"constraint_work_"
            "j\":%.17g,\"energy_change_j\":%.17g,\"integration_defect_j\":%.17g,\"separate_"
            "projection_work\":{\"available\":false,\"reason\":\"Implicit constrained response has "
            "no separate projection pass\"}}}",
            r->initial_energy_j, r->cumulative_external_work_j, r->cumulative_damping_loss_j,
            r->cumulative_contact_work_j, r->cumulative_constraint_work_j,
            r->cumulative_integration_defect_j, r->accepted ? "true" : "false", r->kinetic_j,
            r->elastic_j, r->gravity_j, r->external_work_j, r->damping_loss_j, r->contact_work_j,
            r->constraint_work_j, r->energy_change_j, r->integration_defect_j);
}
void cms_coupled_query_json(const ConnectedMechanicsAppContext *c, const CmsWireRequest *q,
                            CmsOutput *o) {
    /* Copy before formatting: readback never touches the live solve buffers. */
    CmsCoupledReport accepted = c->rigid_world_state.mixed_contact.coupled,
                     attempt = c->coupled_attempt;
    ConnectedMechanicsSessionIdentity id = connected_mechanics_sim_session_identity(c);
    size_t total = accepted.accepted
                       ? accepted.contact_count + accepted.reaction_count + accepted.body_count
                       : 0;
    size_t offset = (size_t)q->args[1], count = offset < total ? total - offset : 0;
    if (count > q->args[2])
        count = (size_t)q->args[2];
    cms_out(o,
            "{\"code\":\"ok\",\"schema\":\"cms-coupled-diagnostics/"
            "v1\",\"profile\":\"%s\",\"identity\":",
            CMS_COUPLED_PROFILE);
    cms_identity_json(o, id);
    cms_out(o,
            ",\"tick\":\"%llu\",\"time_s\":%.17g,\"total\":%zu,\"returned\":%zu,\"truncated\":%s,"
            "\"reason\":\"\",\"collection_semantics\":\"union of hits over last solver call; "
            "accumulated feature impulses; latest-hit geometry; final-microstep reactions; "
            "UINT32_MAX means "
            "absent\",\"units\":{\"position\":\"m\",\"velocity\":\"m/"
            "s\",\"impulse\":\"N*s\",\"energy_work\":\"J\",\"normal\":\"unit "
            "vector\"},\"accepted_solve\":",
            (unsigned long long)c->sim_loop.tick_index, c->sim_loop.simulation_time_seconds, total,
            count, offset + count < total ? "true" : "false");
    report_json(o, &accepted, accepted.accepted);
    bool current = c->coupled_attempt_identity.session_id == id.session_id &&
                   c->coupled_attempt_identity.run_id == id.run_id &&
                   c->coupled_attempt_identity.source_revision == id.source_revision;
    cms_out(o, ",\"attempt_admission_identity\":");
    cms_identity_json(o, c->coupled_attempt_identity);
    cms_out(o, ",\"attempt_admission_tick\":\"%llu\",\"last_attempt\":",
            (unsigned long long)c->coupled_attempt_tick);
    report_json(o, &attempt, current && attempt.dt_s > 0);
    cms_out(o, ",\"rows\":[");
    for (size_t i = 0; i < count; ++i) {
        size_t index = offset + i;
        if (i)
            cms_out(o, ",");
        if (index < accepted.contact_count) {
            const CmsCoupledContactRecord *r = &accepted.contacts[index];
            cms_out(o,
                    "{\"type\":\"contact\",\"order\":%zu,\"kind\":%u,\"feature\":%u,\"nodes\":[%u,%"
                    "u],\"bodies\":[%u,%u],\"static_collider_index\":%u,\"surface_pair\":[\"%llu\","
                    "\"%llu\"],\"point_m\":[%.17g,%.17g],\"normal\":[%.17g,%.17g],\"separation_m\":"
                    "%.17g,\"normal_velocity_mps\":%.17g,\"tangent_velocity_mps\":%.17g,"
                    "\"friction\":%.17g,\"normal_impulse_ns\":%.17g,\"tangent_impulse_ns\":%.17g,"
                    "\"classification\":\"%s\",\"interval_s\":%.17g}",
                    index, r->kind, r->feature, r->node_a, r->node_b, r->body_a, r->body_b,
                    r->static_collider_index, (unsigned long long)r->surface_a,
                    (unsigned long long)r->surface_b, r->point_x_m, r->point_y_m, r->normal_x,
                    r->normal_y, r->separation_m, r->normal_velocity_mps, r->tangent_velocity_mps,
                    r->friction, r->normal_impulse_ns, r->tangent_impulse_ns,
                    r->sliding        ? "slide"
                    : r->friction > 0 ? "stick"
                                      : "frictionless",
                    accepted.dt_s);
        } else if (index < accepted.contact_count + accepted.reaction_count) {
            const CmsCoupledReaction *r = &accepted.reactions[index - accepted.contact_count];
            const char *unit = "m", *impulse = "N*s";
            if (r->kind == 0 && r->index < c->dynamic_world.constraint_count) {
                ConnectedMechanicsWorldConstraintKind k =
                    c->dynamic_world.constraints[r->index].kind;
                if (k == CONNECTED_MECHANICS_WORLD_CONSTRAINT_AREA) {
                    unit = "m2";
                    impulse = "N*s/m";
                } else if (k == CONNECTED_MECHANICS_WORLD_CONSTRAINT_ANGLE) {
                    unit = "rad";
                    impulse = "N*m*s";
                }
            }
            cms_out(o,
                    "{\"type\":\"reaction\",\"order\":%zu,\"kind\":%u,\"index\":%u,\"axis\":%u,"
                    "\"residual\":%.17g,\"residual_units\":\"%s\",\"impulse\":%.17g,\"impulse_"
                    "units\":\"%s\",\"interval_s\":%.17g}",
                    index, r->kind, r->index, r->axis, r->residual, unit, r->impulse, impulse,
                    accepted.reaction_interval_s);
        } else {
            const CmsCoupledBodyReaction *r =
                &accepted.bodies[index - accepted.contact_count - accepted.reaction_count];
            cms_out(o,
                    "{\"type\":\"body_reaction\",\"order\":%zu,\"body_index\":%u,\"dynamic\":%s,"
                    "\"impulse_ns\":[%.17g,%.17g],\"angular_impulse_nms\":%.17g,\"interval_s\":%."
                    "17g,\"meaning\":\"total internal generalized reaction; authored drive and "
                    "gravity excluded\"}",
                    index, r->index, r->dynamic ? "true" : "false", r->impulse_x_ns,
                    r->impulse_y_ns, r->angular_impulse_nms, accepted.dt_s);
        }
    }
    cms_out(o, "]}");
}
