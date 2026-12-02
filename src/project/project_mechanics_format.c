#include "project_mechanics_format.h"
#include "project_contact_material_format.h"

#include "connected_mechanics_sim/mechanics/mechanics.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wformat-nonliteral"
static bool append(char *output, size_t capacity, size_t *size, const char *format, ...) {
    va_list arguments;
    int written;
    if (output == NULL || size == NULL || *size >= capacity) return false;
    va_start(arguments, format);
    written = vsnprintf(output + *size, capacity - *size, format, arguments);
    va_end(arguments);
    if (written < 0 || (size_t)written >= capacity - *size) return false;
    *size += (size_t)written;
    return true;
}
#pragma clang diagnostic pop

bool connected_mechanics_sim_project_mechanics_serialize(
    const ConnectedMechanicsModel *model,
    char *output,
    size_t output_capacity,
    size_t *output_size) {
    size_t size = 0u;
    size_t index;
    if (model == NULL || output == NULL || output_size == NULL ||
        !connected_mechanics_sim_model_validate(model)) return false;
    if (!append(output, output_capacity, &size, "mechanics.material.count=%zu\n", model->material_count) ||
        !append(output, output_capacity, &size, "mechanics.section.count=%zu\n", model->section_count) ||
        !append(output, output_capacity, &size, "mechanics.node.count=%zu\n", model->node_count) ||
        !append(output, output_capacity, &size, "mechanics.member.count=%zu\n", model->member_count) ||
        !append(output, output_capacity, &size, "mechanics.support.count=%zu\n", model->support_count) ||
        !append(output, output_capacity, &size, "mechanics.load.count=%zu\n", model->load_count) ||
        !append(output, output_capacity, &size, "mechanics.experiment.count=%zu\n", model->experiment_count)) return false;
    for (index = 0u; index < model->material_count; ++index) if (!append(output, output_capacity, &size, "material=%s,%s,%.17g,%.17g,%.17g\n", model->materials[index].id, model->materials[index].name, model->materials[index].youngs_modulus_pa, model->materials[index].density_kg_per_m3, model->materials[index].allowable_stress_pa)) return false;
    for (index = 0u; index < model->section_count; ++index) if (!append(output, output_capacity, &size, "section=%s,%s,%.17g,%.17g\n", model->sections[index].id, model->sections[index].name, model->sections[index].width_m, model->sections[index].height_m)) return false;
    for (index = 0u; index < model->experiment_count; ++index) if (!append(output, output_capacity, &size, "experiment=%s,%s\n", model->experiments[index].id, model->experiments[index].name)) return false;
    for (index = 0u; index < model->node_count; ++index) if (!append(output, output_capacity, &size, "node=%s,%s,%.17g,%.17g\n", model->nodes[index].id, model->nodes[index].experiment_id, model->nodes[index].x_m, model->nodes[index].y_m)) return false;
    for (index = 0u; index < model->member_count; ++index) if (!append(output, output_capacity, &size, "member=%s,%s,%s,%s,%s,%s\n", model->members[index].id, model->members[index].experiment_id, model->members[index].node_a_id, model->members[index].node_b_id, model->members[index].material_id, model->members[index].section_id)) return false;
    for (index = 0u; index < model->support_count; ++index) if (!append(output, output_capacity, &size, "support=%s,%s,%s,%u\n", model->supports[index].id, model->supports[index].experiment_id, model->supports[index].node_id, (unsigned int)model->supports[index].kind)) return false;
    for (index = 0u; index < model->load_count; ++index) if (!append(output, output_capacity, &size, "load=%s,%s,%s,%.17g,%.17g,%.17g\n", model->loads[index].id, model->loads[index].experiment_id, model->loads[index].node_id, model->loads[index].force_x_n, model->loads[index].force_y_n, model->loads[index].moment_z_nm)) return false;
    *output_size = size;
    return true;
}

static bool parse_counts(char *line, const char *key, size_t *output, size_t maximum) {
    size_t value;
    if (sscanf(line, "%*[^=]=%zu", &value) != 1 || strncmp(line, key, strlen(key)) != 0 || value > maximum) return false;
    *output = value; return true;
}

bool connected_mechanics_sim_project_mechanics_parse(
    const char *text,
    ConnectedMechanicsModel *model) {
    char buffer[16384];
    char *line;
    char *save = NULL;
    size_t material_count, section_count, node_count, member_count, support_count, load_count, experiment_count;
    size_t index;
    if (text == NULL || model == NULL || strlen(text) >= sizeof(buffer)) return false;
    (void)snprintf(buffer, sizeof(buffer), "%s", text);
    connected_mechanics_sim_model_init(model);
    line = strtok_r(buffer, "\n", &save);
    if (line == NULL || !parse_counts(line, "mechanics.material.count=", &material_count, CONNECTED_MECHANICS_MATERIAL_CAPACITY)) return false;
    line = strtok_r(NULL, "\n", &save); if (line == NULL || !parse_counts(line, "mechanics.section.count=", &section_count, CONNECTED_MECHANICS_SECTION_CAPACITY)) return false;
    line = strtok_r(NULL, "\n", &save); if (line == NULL || !parse_counts(line, "mechanics.node.count=", &node_count, CONNECTED_MECHANICS_NODE_CAPACITY)) return false;
    line = strtok_r(NULL, "\n", &save); if (line == NULL || !parse_counts(line, "mechanics.member.count=", &member_count, CONNECTED_MECHANICS_MEMBER_CAPACITY)) return false;
    line = strtok_r(NULL, "\n", &save); if (line == NULL || !parse_counts(line, "mechanics.support.count=", &support_count, CONNECTED_MECHANICS_SUPPORT_CAPACITY)) return false;
    line = strtok_r(NULL, "\n", &save); if (line == NULL || !parse_counts(line, "mechanics.load.count=", &load_count, CONNECTED_MECHANICS_LOAD_CAPACITY)) return false;
    line = strtok_r(NULL, "\n", &save); if (line == NULL || !parse_counts(line, "mechanics.experiment.count=", &experiment_count, CONNECTED_MECHANICS_EXPERIMENT_CAPACITY)) return false;
    model->material_count = material_count; model->section_count = section_count; model->node_count = node_count; model->member_count = member_count; model->support_count = support_count; model->load_count = load_count; model->experiment_count = experiment_count;
    for (index=0u; index<material_count; ++index) { line=strtok_r(NULL,"\n",&save); if(line==NULL || sscanf(line,"material=%31[^,],%31[^,],%lf,%lf,%lf",model->materials[index].id,model->materials[index].name,&model->materials[index].youngs_modulus_pa,&model->materials[index].density_kg_per_m3,&model->materials[index].allowable_stress_pa)!=5) return false; }
    for (index=0u; index<section_count; ++index) { line=strtok_r(NULL,"\n",&save); if(line==NULL || sscanf(line,"section=%31[^,],%31[^,],%lf,%lf",model->sections[index].id,model->sections[index].name,&model->sections[index].width_m,&model->sections[index].height_m)!=4) return false; }
    for (index=0u; index<experiment_count; ++index) { line=strtok_r(NULL,"\n",&save); if(line==NULL || sscanf(line,"experiment=%31[^,],%31[^,]",model->experiments[index].id,model->experiments[index].name)!=2) return false; }
    for (index=0u; index<node_count; ++index) { line=strtok_r(NULL,"\n",&save); if(line==NULL || sscanf(line,"node=%31[^,],%31[^,],%lf,%lf",model->nodes[index].id,model->nodes[index].experiment_id,&model->nodes[index].x_m,&model->nodes[index].y_m)!=4) return false; }
    for (index=0u; index<member_count; ++index) { line=strtok_r(NULL,"\n",&save); if(line==NULL || sscanf(line,"member=%31[^,],%31[^,],%31[^,],%31[^,],%31[^,],%31[^,]",model->members[index].id,model->members[index].experiment_id,model->members[index].node_a_id,model->members[index].node_b_id,model->members[index].material_id,model->members[index].section_id)!=6) return false; }
    for (index=0u; index<support_count; ++index) { unsigned int kind; line=strtok_r(NULL,"\n",&save); if(line==NULL || sscanf(line,"support=%31[^,],%31[^,],%31[^,],%u",model->supports[index].id,model->supports[index].experiment_id,model->supports[index].node_id,&kind)!=4 || kind>CONNECTED_MECHANICS_SUPPORT_ROLLER_Y) return false; model->supports[index].kind=(ConnectedMechanicsSupportKind)kind; }
    for (index=0u; index<load_count; ++index) { line=strtok_r(NULL,"\n",&save); if(line==NULL || sscanf(line,"load=%31[^,],%31[^,],%31[^,],%lf,%lf,%lf",model->loads[index].id,model->loads[index].experiment_id,model->loads[index].node_id,&model->loads[index].force_x_n,&model->loads[index].force_y_n,&model->loads[index].moment_z_nm)!=6) return false; }
    return strtok_r(NULL, "\n", &save) == NULL && connected_mechanics_sim_model_validate(model);
}

bool connected_mechanics_sim_project_scalable_cloth_serialize(
    const ConnectedMechanicsScalableClothSource *source, char *output,
    size_t output_capacity, size_t *output_size) {
    size_t size = 0u;
    size_t index;
    if (source == NULL || output == NULL || output_size == NULL ||
        !connected_mechanics_sim_scalable_cloth_source_validate(source)) return false;
    if (!append(output, output_capacity, &size, "scalable_cloth.version=%u\n", source->version) ||
        !append(output, output_capacity, &size, "scalable_cloth.scene_id=%s\n", source->scene_id) ||
        !append(output, output_capacity, &size, "scalable_cloth.label=%s\n", source->label) ||
        !append(output, output_capacity, &size, "scalable_cloth.tier=%s\n", connected_mechanics_sim_scalable_cloth_tier_name(source->tier)) ||
        !append(output, output_capacity, &size, "scalable_cloth.quality=%s\n", connected_mechanics_sim_scalable_cloth_quality_name(source->quality)) ||
        !append(output, output_capacity, &size, "scalable_cloth.solve.version=%u\n", source->solve_profile.version) ||
        !append(output, output_capacity, &size, "scalable_cloth.solve.id=%s\n", source->solve_profile.profile_id) ||
        !append(output, output_capacity, &size, "scalable_cloth.solve.model=%s\n",
            connected_mechanics_sim_scalable_cloth_solver_model_name(source->solve_profile.solver_model)) ||
        !append(output, output_capacity, &size, "scalable_cloth.solve.work=%u,%u\n",
            source->solve_profile.substeps_per_core_tick,
            source->solve_profile.projection_iterations_per_substep) ||
        !append(output, output_capacity, &size, "scalable_cloth.solve.traversal=%s\n",
            connected_mechanics_sim_scalable_cloth_constraint_traversal_name(
                source->solve_profile.constraint_traversal)) ||
        !append(output, output_capacity, &size, "scalable_cloth.solve.anchors=%s\n",
            connected_mechanics_sim_scalable_cloth_anchor_enforcement_name(
                source->solve_profile.anchor_enforcement)) ||
        !append(output, output_capacity, &size, "scalable_cloth.grid=%u,%u,%.17g,%.17g,%.17g\n", source->rows, source->columns, source->spacing_m, source->top_y_m, source->point_mass_kg) ||
        !append(output, output_capacity, &size, "scalable_cloth.anchor.count=%zu\n", source->anchor_count)) return false;
    for (index = 0u; index < source->anchor_count; ++index) {
        const ConnectedMechanicsScalableClothAnchor *anchor = &source->anchors[index];
        if (!append(output, output_capacity, &size, "scalable_cloth.anchor=%u,%u,%.17g,%.17g\n", anchor->row, anchor->column, anchor->target_x_m, anchor->target_y_m)) return false;
    }
    if (source->version == 3u &&
        (!append(output, output_capacity, &size, "material,%u,%.17g,%.17g,%.17g,%.17g,%.17g\n",
            source->material.version, source->material.stretch_compliance_m_per_n,
            source->material.shear_compliance_m_per_n, source->material.bend_compliance_m_per_n,
            source->material.velocity_retention_per_480, source->material.correction_damping) ||
         !append(output, output_capacity, &size, "rest,%u,%u,%.17g\n", source->rest.version,
            (unsigned)source->rest.kind, source->rest.curtain_span_ratio) ||
         !append(output, output_capacity, &size, "gravity,%.17g\n", source->gravity_y_m_per_s2))) return false;
    *output_size = size;
    return true;
}

bool connected_mechanics_sim_project_scalable_cloth_parse(
    const char *text, uint32_t project_schema_minor,
    ConnectedMechanicsScalableClothSource *source) {
    char buffer[4096];
    char *line;
    char *save = NULL;
    ConnectedMechanicsScalableClothSource candidate;
    unsigned int version, profile_version, rows, columns, substeps, projections;
    size_t anchors, index;
    int consumed = 0;
    if (text == NULL || source == NULL || strlen(text) >= sizeof(buffer)) return false;
    memset(&candidate, 0, sizeof(candidate));
    (void)snprintf(buffer, sizeof(buffer), "%s", text);
    line = strtok_r(buffer, "\n", &save);
    if (line == NULL || sscanf(line, "scalable_cloth.version=%u%n", &version, &consumed) != 1 || line[consumed] != '\0') return false;
    if ((project_schema_minor <= 11u && version != 1u) ||
        (project_schema_minor >= 12u && version != 2u && !(project_schema_minor >= 14u && version == 3u))) return false;
    candidate.version = version == 1u ? 2u : version;
    line = strtok_r(NULL, "\n", &save); if (line == NULL || sscanf(line, "scalable_cloth.scene_id=%31[^\n]%n", candidate.scene_id, &consumed) != 1 || line[consumed] != '\0') return false;
    line = strtok_r(NULL, "\n", &save); if (line == NULL || sscanf(line, "scalable_cloth.label=%31[^\n]%n", candidate.label, &consumed) != 1 || line[consumed] != '\0') return false;
    line = strtok_r(NULL, "\n", &save);
    if (line == NULL) return false;
    if (strcmp(line, "scalable_cloth.tier=A") == 0) candidate.tier = CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A;
    else if (strcmp(line, "scalable_cloth.tier=B") == 0) candidate.tier = CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_B;
    else return false;
    line = strtok_r(NULL, "\n", &save);
    if (line == NULL) return false;
    if (strcmp(line, "scalable_cloth.quality=structural") == 0) candidate.quality = CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STRUCTURAL;
    else if (strcmp(line, "scalable_cloth.quality=standard") == 0) candidate.quality = CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STANDARD;
    else if (strcmp(line, "scalable_cloth.quality=high") == 0) candidate.quality = CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_HIGH;
    else return false;
    if (version == 1u) {
        if (project_schema_minor == 11u) {
            connected_mechanics_sim_scalable_cloth_solve_profile_selected(&candidate.solve_profile);
        } else {
            connected_mechanics_sim_scalable_cloth_solve_profile_baseline(&candidate.solve_profile);
        }
    } else {
        line = strtok_r(NULL, "\n", &save);
        if (line == NULL || sscanf(line, "scalable_cloth.solve.version=%u%n",
                &profile_version, &consumed) != 1 || line[consumed] != '\0') return false;
        candidate.solve_profile.version = profile_version;
        line = strtok_r(NULL, "\n", &save);
        if (line == NULL || sscanf(line, "scalable_cloth.solve.id=%39[^\n]%n",
                candidate.solve_profile.profile_id, &consumed) != 1 || line[consumed] != '\0') return false;
        line = strtok_r(NULL, "\n", &save);
        if (line == NULL) return false;
        if (strcmp(line, "scalable_cloth.solve.model=verlet_distance_projection_v1") == 0) {
            candidate.solve_profile.solver_model =
                CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVER_VERLET_DISTANCE_PROJECTION_V1;
        } else if (strcmp(line,
                "scalable_cloth.solve.model=xpbd_family_projection_v2") == 0) {
            candidate.solve_profile.solver_model =
                CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVER_XPBD_FAMILY_PROJECTION_V2;
        } else return false;
        line = strtok_r(NULL, "\n", &save);
        if (line == NULL || sscanf(line, "scalable_cloth.solve.work=%u,%u%n",
                &substeps, &projections, &consumed) != 2 || line[consumed] != '\0') return false;
        candidate.solve_profile.substeps_per_core_tick = substeps;
        candidate.solve_profile.projection_iterations_per_substep = projections;
        line = strtok_r(NULL, "\n", &save);
        if (line == NULL) return false;
        if (strcmp(line, "scalable_cloth.solve.traversal=generated_forward_v1") == 0) {
            candidate.solve_profile.constraint_traversal =
                CONNECTED_MECHANICS_SCALABLE_CLOTH_TRAVERSAL_GENERATED_FORWARD_V1;
        } else if (strcmp(line,
                "scalable_cloth.solve.traversal=family_alternating_v2") == 0) {
            candidate.solve_profile.constraint_traversal =
                CONNECTED_MECHANICS_SCALABLE_CLOTH_TRAVERSAL_FAMILY_ALTERNATING_V2;
        } else return false;
        line = strtok_r(NULL, "\n", &save);
        if (line == NULL) return false;
        if (strcmp(line, "scalable_cloth.solve.anchors=exact_each_iteration_v1") == 0) {
            candidate.solve_profile.anchor_enforcement =
                CONNECTED_MECHANICS_SCALABLE_CLOTH_ANCHOR_EXACT_EACH_ITERATION_V1;
        } else if (strcmp(line,
                "scalable_cloth.solve.anchors=zero_inverse_mass_v2") == 0) {
            candidate.solve_profile.anchor_enforcement =
                CONNECTED_MECHANICS_SCALABLE_CLOTH_ANCHOR_ZERO_INVERSE_MASS_V2;
        } else return false;
    }
    line = strtok_r(NULL, "\n", &save);
    if (line == NULL || sscanf(line, "scalable_cloth.grid=%u,%u,%lf,%lf,%lf%n", &rows, &columns, &candidate.spacing_m, &candidate.top_y_m, &candidate.point_mass_kg, &consumed) != 5 || line[consumed] != '\0') return false;
    candidate.rows = rows; candidate.columns = columns;
    line = strtok_r(NULL, "\n", &save);
    if (line == NULL || sscanf(line, "scalable_cloth.anchor.count=%zu%n", &anchors, &consumed) != 1 || line[consumed] != '\0' || anchors == 0u || anchors > CONNECTED_MECHANICS_SCALABLE_CLOTH_ANCHOR_CAPACITY) return false;
    candidate.anchor_count = anchors;
    for (index = 0u; index < anchors; ++index) {
        line = strtok_r(NULL, "\n", &save);
        if (line == NULL || sscanf(line, "scalable_cloth.anchor=%u,%u,%lf,%lf%n", &candidate.anchors[index].row, &candidate.anchors[index].column, &candidate.anchors[index].target_x_m, &candidate.anchors[index].target_y_m, &consumed) != 4 || line[consumed] != '\0') return false;
    }
    if (candidate.version == 3u) {
        line = strtok_r(NULL, "\n", &save);
        if (!connected_mechanics_sim_material_parse(line, &candidate.material)) return false;
        line = strtok_r(NULL, "\n", &save);
        if (!connected_mechanics_sim_rest_parse(line, &candidate.rest)) return false;
        line = strtok_r(NULL, "\n", &save);
        if (line == NULL || sscanf(line, "gravity,%lf%n", &candidate.gravity_y_m_per_s2, &consumed) != 1 || line[consumed] != '\0') return false;
    }
    if (strtok_r(NULL, "\n", &save) != NULL ||
        !connected_mechanics_sim_scalable_cloth_source_validate(&candidate)) return false;
    if (project_schema_minor == 12u &&
        (candidate.solve_profile.version != CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_PROFILE_VERSION ||
         strcmp(candidate.solve_profile.profile_id,
            CONNECTED_MECHANICS_SCALABLE_CLOTH_BASELINE_PROFILE_ID) != 0)) return false;
    if (project_schema_minor < 14u && candidate.solve_profile.version == 3u) return false;
    *source = candidate;
    return true;
}

bool connected_mechanics_sim_project_dynamic_serialize(
    const ConnectedMechanicsDynamicAssembly *assembly,
    char *output,
    size_t output_capacity,
    size_t *output_size) {
    size_t index;
    size_t size = 0u;
    if (assembly == NULL || output == NULL || output_size == NULL ||
        !connected_mechanics_sim_dynamic_assembly_validate(assembly)) return false;
    char contact_material[CMS_CONTACT_MATERIAL_TEXT_CAPACITY]={0};
    if(assembly->contact_materials.version && !cms_project_contact_material_serialize(&assembly->contact_materials,contact_material,sizeof(contact_material)))return false;
    if (!append(output, output_capacity, &size, "dynamic.fixture=%s\n", assembly->fixture_id) ||
        !append(output, output_capacity, &size, "dynamic.gravity=%.17g,%.17g\n", assembly->gravity_x_m_per_s2, assembly->gravity_y_m_per_s2) ||
        !append(output, output_capacity, &size, "dynamic.runtime=%.17g,%.17g,%.17g,%u\n", assembly->linear_damping_n_s_per_m, assembly->wind_amplitude_n, assembly->wind_frequency_rad_per_s, assembly->constraint_iterations) ||
        (assembly->mass_decay_per_s>0 && !append(output,output_capacity,&size,"dynamic.mass_decay=1,%.17g\n",assembly->mass_decay_per_s)) ||
        (assembly->surface_material.version && !append(output, output_capacity, &size, "dynamic.surface=1,%.17g,%.17g\n", assembly->surface_material.edge_modulus_n_per_m,assembly->surface_material.area_modulus_n_per_m)) ||
        (assembly->friction_policy && !append(output, output_capacity, &size, "dynamic.friction=1\n")) ||
        (assembly->contact_materials.version && !append(output,output_capacity,&size,"%s\n",contact_material)) ||
        (assembly->momentum_policy && !append(output, output_capacity, &size, "dynamic.momentum=%u\n",assembly->momentum_policy)) ||
        !append(output, output_capacity, &size, "dynamic.contact=%.17g,%u,%u\n", assembly->particle_contact_radius_m, assembly->contact_iterations,
                assembly->self_contact_enabled ? 1u : 0u) ||
        !append(output, output_capacity, &size, "dynamic.node.count=%zu\n", assembly->node_count) ||
        !append(output, output_capacity, &size, "dynamic.connector.count=%zu\n", assembly->connector_count) ||
        !append(output, output_capacity, &size, "dynamic.constraint.count=%zu\n", assembly->constraint_count) ||
        !append(output, output_capacity, &size, "dynamic.static_collider.count=%zu\n", assembly->static_collider_count) ||
        !append(output, output_capacity, &size, "dynamic.kinematic_body.count=%zu\n", assembly->kinematic_body_count)) return false;
    for (index = 0u; index < assembly->node_count; ++index) {
        const ConnectedMechanicsDynamicNode *node = &assembly->nodes[index];
        if (!append(output, output_capacity, &size, "dynamic.node=%s,%.17g,%.17g,%.17g,%u,%.17g,%.17g\n",
                    node->id, node->authored_x_m, node->authored_y_m, node->mass_kg,
                    node->fixed ? 1u : 0u, node->external_force_x_n, node->external_force_y_n)) return false;
    }
    for (index = 0u; index < assembly->connector_count; ++index) {
        const ConnectedMechanicsSpringDamper *connector = &assembly->connectors[index];
        if (!append(output, output_capacity, &size, "dynamic.connector=%s,%u,%u,%.17g,%.17g,%.17g,%.17g\n",
                    connector->id, connector->node_a_index, connector->node_b_index,
                    connector->rest_length_m, connector->stiffness_n_per_m,
                    connector->damping_n_s_per_m, connector->extension_limit_m)) return false;
    }
    for (index = 0u; index < assembly->constraint_count; ++index) {
        const ConnectedMechanicsDynamicConstraint *constraint = &assembly->constraints[index];
        if (!append(output, output_capacity, &size,
                    "dynamic.constraint.%s=%s,%u,%u,%u,%u,%u,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                    constraint->kind >= CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION ? "v3" : "v2", constraint->id, (unsigned int)constraint->kind, (unsigned int)constraint->family,
                    constraint->node_a_index, constraint->node_b_index, constraint->node_c_index,
                    constraint->target_x_m, constraint->target_y_m, constraint->rest_length_m,
                    constraint->rest_area_m2, constraint->compliance_m_per_n)) return false;
    }
    for (index = 0u; index < assembly->static_collider_count; ++index) {
        const ConnectedMechanicsDynamicStaticCollider *collider = &assembly->static_colliders[index];
        if (!append(output, output_capacity, &size,
                "dynamic.static_collider=%s,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                collider->id, (unsigned int)collider->kind, collider->center_x_m, collider->center_y_m,
                collider->radius_m, collider->half_width_m, collider->half_height_m,
                collider->restitution, collider->friction)) return false;
    }
    for (index = 0u; index < assembly->kinematic_body_count; ++index) {
        const ConnectedMechanicsDynamicKinematicBody *body = &assembly->kinematic_bodies[index];
        if (!append(output, output_capacity, &size,
                "dynamic.kinematic_body=%s,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                body->id, body->authored_x_m, body->authored_y_m, body->velocity_x_m_per_s,
                body->velocity_y_m_per_s, body->radius_m, body->restitution, body->friction)) return false;
    }
    *output_size = size;
    return true;
}

bool connected_mechanics_sim_project_dynamic_parse(
    const char *text,
    ConnectedMechanicsDynamicAssembly *assembly) {
    char buffer[16384];
    char *line;
    char *save = NULL;
    size_t nodes;
    size_t connectors;
    size_t constraints = 0u;
    size_t static_colliders = 0u;
    size_t kinematic_bodies = 0u;
    size_t index;
    if (text == NULL || assembly == NULL || strlen(text) >= sizeof(buffer)) return false;
    (void)snprintf(buffer, sizeof(buffer), "%s", text);
    connected_mechanics_sim_dynamic_assembly_init(assembly);
    line = strtok_r(buffer, "\n", &save);
    if (line == NULL || sscanf(line, "dynamic.fixture=%31[^\n]", assembly->fixture_id) != 1) return false;
    line = strtok_r(NULL, "\n", &save);
    if (line == NULL || sscanf(line, "dynamic.gravity=%lf,%lf", &assembly->gravity_x_m_per_s2, &assembly->gravity_y_m_per_s2) != 2) return false;
    line = strtok_r(NULL, "\n", &save);
    if (line != NULL && strncmp(line, "dynamic.runtime=", 16u) == 0) {
        if (sscanf(line, "dynamic.runtime=%lf,%lf,%lf,%u", &assembly->linear_damping_n_s_per_m,
                   &assembly->wind_amplitude_n, &assembly->wind_frequency_rad_per_s,
                   &assembly->constraint_iterations) != 4) return false;
        line = strtok_r(NULL, "\n", &save);
    }
    if(line != NULL && strncmp(line,"dynamic.mass_decay=",19u)==0) {
        int consumed=0;
        if(sscanf(line,"dynamic.mass_decay=1,%lf%n",&assembly->mass_decay_per_s,&consumed)!=1 ||
           line[consumed]!='\0' || assembly->mass_decay_per_s<=0)return false;
        line=strtok_r(NULL,"\n",&save);
    }
    if(line != NULL && strncmp(line,"dynamic.surface=",16u)==0) {
        int consumed=0;
        if(sscanf(line,"dynamic.surface=1,%lf,%lf%n",&assembly->surface_material.edge_modulus_n_per_m,
            &assembly->surface_material.area_modulus_n_per_m,&consumed)!=2 || line[consumed]!='\0')return false;
        assembly->surface_material.version=1;
        line=strtok_r(NULL,"\n",&save);
    }
    if(line != NULL && strncmp(line,"dynamic.friction=",17u)==0) {
        if(strcmp(line,"dynamic.friction=1")!=0)return false;
        assembly->friction_policy=1;line=strtok_r(NULL,"\n",&save);
    }
    if(line != NULL && strncmp(line,"dynamic.contact_material=",25u)==0) {
        if(!cms_project_contact_material_parse(line,&assembly->contact_materials))return false;
        line=strtok_r(NULL,"\n",&save);
    }
    if(line != NULL && strncmp(line,"dynamic.momentum=",17u)==0) {
        if(strcmp(line,"dynamic.momentum=1")!=0)return false;
        assembly->momentum_policy=1u;line=strtok_r(NULL,"\n",&save);
    }
    if (line != NULL && strncmp(line, "dynamic.contact=", 16u) == 0) {
        {
            unsigned int self_contact = 0u;
            int fields = sscanf(line, "dynamic.contact=%lf,%u,%u", &assembly->particle_contact_radius_m,
                &assembly->contact_iterations, &self_contact);
            if (fields != 2 && fields != 3) return false;
            if (self_contact > 1u) return false;
            assembly->self_contact_enabled = self_contact != 0u;
        }
        line = strtok_r(NULL, "\n", &save);
    }
    if (line == NULL || !parse_counts(line, "dynamic.node.count=", &nodes, CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY)) return false;
    line = strtok_r(NULL, "\n", &save);
    if (line == NULL || !parse_counts(line, "dynamic.connector.count=", &connectors, CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY)) return false;
    line = strtok_r(NULL, "\n", &save);
    if (line != NULL && strncmp(line, "dynamic.constraint.count=", 25u) == 0) {
        if (!parse_counts(line, "dynamic.constraint.count=", &constraints,
                          CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY)) return false;
        line = strtok_r(NULL, "\n", &save);
    }
    if (line != NULL && strncmp(line, "dynamic.static_collider.count=", 30u) == 0) {
        if (!parse_counts(line, "dynamic.static_collider.count=", &static_colliders,
                          CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY)) return false;
        line = strtok_r(NULL, "\n", &save);
    }
    if (line != NULL && strncmp(line, "dynamic.kinematic_body.count=", 29u) == 0) {
        if (!parse_counts(line, "dynamic.kinematic_body.count=", &kinematic_bodies,
                          CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY)) return false;
        line = strtok_r(NULL, "\n", &save);
    }
    assembly->node_count = nodes;
    assembly->connector_count = connectors;
    assembly->constraint_count = constraints;
    assembly->static_collider_count = static_colliders;
    assembly->kinematic_body_count = kinematic_bodies;
    for (index = 0u; index < nodes; ++index) {
        unsigned int fixed;
        if (line == NULL || sscanf(line, "dynamic.node=%31[^,],%lf,%lf,%lf,%u,%lf,%lf",
                assembly->nodes[index].id, &assembly->nodes[index].authored_x_m,
                &assembly->nodes[index].authored_y_m, &assembly->nodes[index].mass_kg,
                &fixed, &assembly->nodes[index].external_force_x_n,
                &assembly->nodes[index].external_force_y_n) != 7 || fixed > 1u) return false;
        assembly->nodes[index].fixed = fixed != 0u;
        line = strtok_r(NULL, "\n", &save);
    }
    for (index = 0u; index < connectors; ++index) {
        if (line == NULL || sscanf(line, "dynamic.connector=%31[^,],%u,%u,%lf,%lf,%lf,%lf",
                assembly->connectors[index].id, &assembly->connectors[index].node_a_index,
                &assembly->connectors[index].node_b_index, &assembly->connectors[index].rest_length_m,
                &assembly->connectors[index].stiffness_n_per_m, &assembly->connectors[index].damping_n_s_per_m,
                &assembly->connectors[index].extension_limit_m) != 7) return false;
        line = strtok_r(NULL, "\n", &save);
    }
    for (index = 0u; index < constraints; ++index) {
        unsigned int kind, family = 0u;
        int parsed, record_end=0;
        if (line == NULL) return false;
        if (strncmp(line, "dynamic.constraint.v2=", 22u) == 0 || strncmp(line, "dynamic.constraint.v3=", 22u) == 0) {
            parsed = sscanf(line + 22, "%31[^,],%u,%u,%u,%u,%u,%lf,%lf,%lf,%lf,%lf%n",
                assembly->constraints[index].id, &kind, &family, &assembly->constraints[index].node_a_index,
                &assembly->constraints[index].node_b_index, &assembly->constraints[index].node_c_index,
                &assembly->constraints[index].target_x_m, &assembly->constraints[index].target_y_m,
                &assembly->constraints[index].rest_length_m, &assembly->constraints[index].rest_area_m2,
                &assembly->constraints[index].compliance_m_per_n, &record_end);
            if (parsed != 11 || family >= CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_COUNT) return false;
            if(strncmp(line,"dynamic.constraint.v3=",22u)==0 && line[22+record_end]!='\0')return false;
        } else {
            parsed = sscanf(line, "dynamic.constraint=%31[^,],%u,%u,%u,%lf,%lf,%lf,%lf",
                assembly->constraints[index].id, &kind, &assembly->constraints[index].node_a_index,
                &assembly->constraints[index].node_b_index, &assembly->constraints[index].target_x_m,
                &assembly->constraints[index].target_y_m, &assembly->constraints[index].rest_length_m,
                &assembly->constraints[index].compliance_m_per_n);
            if (parsed != 8) return false;
        }
        if (kind != CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT &&
            kind != CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE &&
            kind != CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_AREA &&
            kind != CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION && kind != CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_ANGLE) return false;
        if (kind >= CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION && strncmp(line,"dynamic.constraint.v3=",22u)!=0) return false;
        assembly->constraints[index].kind = (ConnectedMechanicsDynamicConstraintKind)kind;
        assembly->constraints[index].family = (ConnectedMechanicsDynamicConstraintFamily)family;
        line = strtok_r(NULL, "\n", &save);
    }
    for (index = 0u; index < static_colliders; ++index) {
        unsigned int kind;
        if (line == NULL || sscanf(line,
                "dynamic.static_collider=%31[^,],%u,%lf,%lf,%lf,%lf,%lf,%lf,%lf",
                assembly->static_colliders[index].id, &kind,
                &assembly->static_colliders[index].center_x_m,
                &assembly->static_colliders[index].center_y_m,
                &assembly->static_colliders[index].radius_m,
                &assembly->static_colliders[index].half_width_m,
                &assembly->static_colliders[index].half_height_m,
                &assembly->static_colliders[index].restitution,
                &assembly->static_colliders[index].friction) != 9) return false;
        assembly->static_colliders[index].kind = (ConnectedMechanicsDynamicStaticColliderKind)kind;
        line = strtok_r(NULL, "\n", &save);
    }
    for (index = 0u; index < kinematic_bodies; ++index) {
        ConnectedMechanicsDynamicKinematicBody *body = &assembly->kinematic_bodies[index];
        if (line == NULL || sscanf(line,
                "dynamic.kinematic_body=%31[^,],%lf,%lf,%lf,%lf,%lf,%lf,%lf",
                body->id, &body->authored_x_m, &body->authored_y_m, &body->velocity_x_m_per_s,
                &body->velocity_y_m_per_s, &body->radius_m, &body->restitution,
                &body->friction) != 8) return false;
        line = strtok_r(NULL, "\n", &save);
    }
    return line == NULL && connected_mechanics_sim_dynamic_assembly_validate(assembly);
}

bool connected_mechanics_sim_project_rigid_serialize(const ConnectedMechanicsRigidWorld *world,
    char *output, size_t output_capacity, size_t *output_size) {
    size_t index, size = 0u;
    if (world == NULL || output == NULL || output_size == NULL ||
        !connected_mechanics_sim_rigid_world_validate(world)) return false;
    if (!append(output, output_capacity, &size, "rigid.world=1\n") ||
        !append(output, output_capacity, &size, "rigid.gravity=%.17g,%.17g,%u\n",
            world->gravity_x_m_per_s2, world->gravity_y_m_per_s2, world->solver_iterations) ||
        !append(output, output_capacity, &size, "rigid.body.count=%zu\nrigid.joint.count=%zu\n",
            world->body_count, world->joint_count)) return false;
    for (index = 0u; index < world->body_count; ++index) {
        const ConnectedMechanicsRigidBodyDefinition *body = &world->bodies[index];
        double a = body->shape.kind == CORE_COLLISION2D_SHAPE_CIRCLE ? body->shape.data.circle.radius : body->shape.data.box.half_width;
        double b = body->shape.kind == CORE_COLLISION2D_SHAPE_CIRCLE ? 0.0 : body->shape.data.box.half_height;
        if ((body->shape.kind != CORE_COLLISION2D_SHAPE_CIRCLE && body->shape.kind != CORE_COLLISION2D_SHAPE_BOX) ||
            !append(output, output_capacity, &size, "rigid.body=%s,%u,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
            body->id, (unsigned int)body->mode, (unsigned int)body->shape.kind, a, b,
            body->position_x_m, body->position_y_m, body->angle_rad, body->velocity_x_m_per_s,
            body->velocity_y_m_per_s, body->angular_velocity_radps, body->mass_kg, body->force_x_n,
            body->force_y_n, body->torque_nm, body->kinematic_velocity_x_m_per_s,
            body->kinematic_velocity_y_m_per_s, body->kinematic_angular_velocity_radps,
            body->material.restitution, body->material.friction)) return false;
    }
    for (index = 0u; index < world->joint_count; ++index) {
        const ConnectedMechanicsRigidJointDefinition *joint = &world->joints[index];
        if (!append(output, output_capacity, &size, "rigid.joint=%s,%u,%u,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
            joint->id, (unsigned int)joint->kind, joint->body_a_index, joint->body_b_index,
            joint->anchor_x_m, joint->anchor_y_m, joint->axis_x, joint->axis_y,
            joint->target_length_m, joint->pulley_radius_m, joint->target_speed_radps, joint->lower_limit, joint->upper_limit)) return false;
    }
    *output_size = size; return true;
}

bool connected_mechanics_sim_project_rigid_parse(const char *text, ConnectedMechanicsRigidWorld *world) {
    char buffer[8192], *line, *save = NULL; size_t bodies, joints, index;
    if (text == NULL || world == NULL || strlen(text) >= sizeof(buffer)) return false;
    (void)snprintf(buffer, sizeof(buffer), "%s", text); memset(world, 0, sizeof(*world));
    line = strtok_r(buffer, "\n", &save); if (line == NULL || strcmp(line, "rigid.world=1") != 0) return false;
    line = strtok_r(NULL, "\n", &save); if (line == NULL || sscanf(line, "rigid.gravity=%lf,%lf,%u", &world->gravity_x_m_per_s2, &world->gravity_y_m_per_s2, &world->solver_iterations) != 3) return false;
    line = strtok_r(NULL, "\n", &save); if (line == NULL || !parse_counts(line, "rigid.body.count=", &bodies, CONNECTED_MECHANICS_RIGID_BODY_CAPACITY)) return false;
    line = strtok_r(NULL, "\n", &save); if (line == NULL || !parse_counts(line, "rigid.joint.count=", &joints, CONNECTED_MECHANICS_RIGID_JOINT_CAPACITY)) return false;
    world->body_count = bodies; world->joint_count = joints;
    for (index = 0u; index < bodies; ++index) { unsigned int mode, kind; double a, b; ConnectedMechanicsRigidBodyDefinition *body = &world->bodies[index];
        line = strtok_r(NULL, "\n", &save); if (line == NULL || sscanf(line, "rigid.body=%31[^,],%u,%u,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", body->id, &mode, &kind, &a, &b, &body->position_x_m, &body->position_y_m, &body->angle_rad, &body->velocity_x_m_per_s, &body->velocity_y_m_per_s, &body->angular_velocity_radps, &body->mass_kg, &body->force_x_n, &body->force_y_n, &body->torque_nm, &body->kinematic_velocity_x_m_per_s, &body->kinematic_velocity_y_m_per_s, &body->kinematic_angular_velocity_radps, &body->material.restitution, &body->material.friction) != 20) return false;
        if (mode < CONNECTED_MECHANICS_RIGID_BODY_STATIC || mode > CONNECTED_MECHANICS_RIGID_BODY_DYNAMIC) return false; body->mode = (ConnectedMechanicsRigidBodyMode)mode;
        body->shape = kind == CORE_COLLISION2D_SHAPE_CIRCLE ? core_collision2d_shape_circle(a) : kind == CORE_COLLISION2D_SHAPE_BOX ? core_collision2d_shape_box(a, b) : (CoreCollision2DShape){0};
    }
    for (index = 0u; index < joints; ++index) { unsigned int kind; int fields; ConnectedMechanicsRigidJointDefinition *joint = &world->joints[index];
        line = strtok_r(NULL, "\n", &save); if (line == NULL) return false;
        fields = sscanf(line, "rigid.joint=%31[^,],%u,%u,%u,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", joint->id, &kind, &joint->body_a_index, &joint->body_b_index, &joint->anchor_x_m, &joint->anchor_y_m, &joint->axis_x, &joint->axis_y, &joint->target_length_m, &joint->pulley_radius_m, &joint->target_speed_radps, &joint->lower_limit, &joint->upper_limit);
        if ((fields != 12 && fields != 13) || kind < CONNECTED_MECHANICS_RIGID_JOINT_HINGE || kind > CONNECTED_MECHANICS_RIGID_JOINT_PULLEY) return false;
        if (fields == 12) { joint->upper_limit = joint->lower_limit; joint->lower_limit = joint->target_speed_radps; joint->target_speed_radps = joint->pulley_radius_m; joint->pulley_radius_m = 0.0; }
        joint->kind = (ConnectedMechanicsRigidJointKind)kind;
    }
    return strtok_r(NULL, "\n", &save) == NULL && connected_mechanics_sim_rigid_world_validate(world);
}

bool connected_mechanics_sim_project_mixed_scene_serialize(
    const ConnectedMechanicsMixedScene2D *scene, char *output,
    size_t output_capacity, size_t *output_size) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsRigidWorld rigid;
    bool rigid_present;
    char dynamic[16384];
    char rigid_text[16384];
    size_t dynamic_size = 0u, rigid_size = 0u, size = 0u, index;
    if (scene == NULL || output == NULL || output_size == NULL ||
        !connected_mechanics_sim_mixed_scene2d_compile(scene, &assembly, &rigid,
            &rigid_present) ||
        !connected_mechanics_sim_project_dynamic_serialize(&assembly, dynamic,
            sizeof(dynamic), &dynamic_size)) return false;
    if (rigid_present && !connected_mechanics_sim_project_rigid_serialize(&rigid,
            rigid_text, sizeof(rigid_text), &rigid_size)) return false;
    if (!append(output, output_capacity, &size,
            "mixed.scene=1\nmixed.version=%u\nmixed.id=%s\nmixed.label=%s\nmixed.derived_from=%s\n"
            "mixed.rigid.present=%u\nmixed.field.count=%zu\nmixed.probe.count=%zu\n",
            scene->version, scene->scene_id, scene->label,
            scene->derived_from_preset_id[0] == '\0' ? "-" : scene->derived_from_preset_id,
            rigid_present ? 1u : 0u,
            scene->deformable.field_count, scene->deformable.probe_count)) return false;
    for (index = 0u; index < scene->deformable.field_count; ++index) {
        const ConnectedMechanicsSceneField *field = &scene->deformable.fields[index];
        if (!append(output, output_capacity, &size, "mixed.field=%s,%u,%.17g,%.17g,%.17g\n",
                field->id, (unsigned int)field->kind, field->x, field->y,
                field->frequency_rad_per_s)) return false;
    }
    for (index = 0u; index < scene->deformable.probe_count; ++index) {
        const ConnectedMechanicsSceneProbe *probe = &scene->deformable.probes[index];
        if (!append(output, output_capacity, &size, "mixed.probe=%s,%u,%u\n",
                probe->id, (unsigned int)probe->kind, probe->source_index)) return false;
    }
    if(scene->version>=2u) {
        if(!append(output,output_capacity,&size,"mixed.coupling.count=%zu\n",scene->coupling_count))return false;
        for(index=0;index<scene->coupling_count;++index) {
            const ConnectedMechanicsCoupling *c=&scene->couplings[index];
            if(!append(output,output_capacity,&size,"mixed.coupling=%s,%u,%u,%.17g,%.17g,%.17g\n",c->id,c->particle_index,c->body_index,c->local_x_m,c->local_y_m,c->compliance_m_per_n))return false;
        }
    }
    if(scene->version>=3u) {
        if(!append(output,output_capacity,&size,"mixed.contact=%u,%zu\n",scene->contact_mode,scene->boundary_edge_count))return false;
        for(index=0;index<scene->boundary_edge_count;++index)
            if(!append(output,output_capacity,&size,"mixed.edge=%u,%u\n",scene->boundary_edges[index][0],scene->boundary_edges[index][1]))return false;
    }
    if(scene->version>=4u && !append(output,output_capacity,&size,"mixed.edge_friction=%.17g\n",scene->edge_friction))return false;
    if(scene->version>=5u){char ids[1024];
        if(!cms_project_surface_ids_serialize(scene->rigid_surface_ids,CONNECTED_MECHANICS_RIGID_BODY_CAPACITY,ids,sizeof(ids)) ||
           !append(output,output_capacity,&size,"mixed.rigid_surfaces=%s\n",ids))return false;}
    if (!append(output, output_capacity, &size, "mixed.dynamic.begin\n%s"
            "mixed.dynamic.end\n", dynamic)) return false;
    if (rigid_present && !append(output, output_capacity, &size,
            "mixed.rigid.begin\n%s" "mixed.rigid.end\n", rigid_text)) return false;
    *output_size = size;
    return true;
}

bool connected_mechanics_sim_project_mixed_scene_parse(
    const char *text, ConnectedMechanicsMixedScene2D *scene) {
    const char *dynamic_begin, *dynamic_end, *rigid_begin = NULL, *rigid_end = NULL;
    char header[4096], dynamic[16384], rigid_text[16384];
    char *line, *save = NULL;
    char scene_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY] = {0};
    char label[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY] = {0};
    char derived_from[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY] = {0};
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsRigidWorld rigid;
    unsigned int version, rigid_present, field_count, probe_count;
    size_t header_size, dynamic_size, index = 0u;
    if (text == NULL || scene == NULL ||
        (dynamic_begin = strstr(text, "mixed.dynamic.begin\n")) == NULL ||
        (dynamic_end = strstr(dynamic_begin, "mixed.dynamic.end\n")) == NULL) return false;
    header_size = (size_t)(dynamic_begin - text);
    dynamic_size = (size_t)(dynamic_end - (dynamic_begin + strlen("mixed.dynamic.begin\n")));
    if (header_size == 0u || header_size >= sizeof(header) || dynamic_size == 0u ||
        dynamic_size >= sizeof(dynamic)) return false;
    memcpy(header, text, header_size); header[header_size] = '\0';
    memcpy(dynamic, dynamic_begin + strlen("mixed.dynamic.begin\n"), dynamic_size);
    dynamic[dynamic_size] = '\0';
    line = strtok_r(header, "\n", &save);
    if (line == NULL || strcmp(line, "mixed.scene=1") != 0) return false;
    line = strtok_r(NULL, "\n", &save);
    if(line==NULL)return false;
    if(strcmp(line,"mixed.version=1")==0)version=1;
    else if(strcmp(line,"mixed.version=2")==0)version=2;
    else if(strcmp(line,"mixed.version=3")==0)version=3;
    else if(strcmp(line,"mixed.version=4")==0)version=4;
    else if(strcmp(line,"mixed.version=5")==0)version=5;
    else if(strcmp(line,"mixed.version=6")==0)version=6;
    else return false;
    line = strtok_r(NULL, "\n", &save);
    if (line == NULL || sscanf(line, "mixed.id=%31[^\n]", scene_id) != 1) return false;
    line = strtok_r(NULL, "\n", &save);
    if (line == NULL || sscanf(line, "mixed.label=%31[^\n]", label) != 1) return false;
    line = strtok_r(NULL, "\n", &save);
    if (line != NULL && strncmp(line, "mixed.derived_from=", 19u) == 0) {
        if (sscanf(line, "mixed.derived_from=%31[^\n]", derived_from) != 1) return false;
        if (strcmp(derived_from, "-") == 0) derived_from[0] = '\0';
        line = strtok_r(NULL, "\n", &save);
    }
    if (line == NULL || sscanf(line, "mixed.rigid.present=%u", &rigid_present) != 1 || rigid_present > 1u) return false;
    line = strtok_r(NULL, "\n", &save);
    if (line == NULL || sscanf(line, "mixed.field.count=%u", &field_count) != 1 || field_count != 2u) return false;
    line = strtok_r(NULL, "\n", &save);
    if (line == NULL || sscanf(line, "mixed.probe.count=%u", &probe_count) != 1 ||
        probe_count > CONNECTED_MECHANICS_SCENE_PROBE_CAPACITY) return false;
    if (!connected_mechanics_sim_project_dynamic_parse(dynamic, &assembly)) return false;
    if (rigid_present != 0u) {
        rigid_begin = dynamic_end + strlen("mixed.dynamic.end\n");
        if (strncmp(rigid_begin, "mixed.rigid.begin\n", strlen("mixed.rigid.begin\n")) != 0 ||
            (rigid_end = strstr(rigid_begin, "mixed.rigid.end\n")) == NULL) return false;
        dynamic_size = (size_t)(rigid_end - (rigid_begin + strlen("mixed.rigid.begin\n")));
        if (dynamic_size == 0u || dynamic_size >= sizeof(rigid_text)) return false;
        memcpy(rigid_text, rigid_begin + strlen("mixed.rigid.begin\n"), dynamic_size);
        rigid_text[dynamic_size] = '\0';
        if (rigid_end[strlen("mixed.rigid.end\n")] != '\0' ||
            !connected_mechanics_sim_project_rigid_parse(rigid_text, &rigid)) return false;
    } else if (dynamic_end[strlen("mixed.dynamic.end\n")] != '\0') return false;
    ConnectedMechanicsContactBindings bindings=assembly.contact_materials;
    if(version>=5)memset(&assembly.contact_materials,0,sizeof(assembly.contact_materials));
    if (!connected_mechanics_sim_mixed_scene2d_from_domains(scene_id, label, &assembly,
            rigid_present != 0u ? &rigid : NULL, scene)) return false;
    if(version>=5)scene->contact_materials=bindings;
    if (derived_from[0] != '\0') (void)snprintf(scene->derived_from_preset_id,
        sizeof(scene->derived_from_preset_id), "%s", derived_from);
    scene->version = version;
    scene->deformable.field_count = field_count;
    scene->deformable.probe_count = probe_count;
    for (index = 0u; index < field_count; ++index) {
        unsigned int kind;
        line = strtok_r(NULL, "\n", &save);
        if (line == NULL || sscanf(line, "mixed.field=%31[^,],%u,%lf,%lf,%lf",
                scene->deformable.fields[index].id, &kind,
                &scene->deformable.fields[index].x, &scene->deformable.fields[index].y,
                &scene->deformable.fields[index].frequency_rad_per_s) != 5) return false;
        scene->deformable.fields[index].kind = (ConnectedMechanicsSceneFieldKind)kind;
    }
    for (index = 0u; index < probe_count; ++index) {
        unsigned int kind;
        line = strtok_r(NULL, "\n", &save);
        if (line == NULL || sscanf(line, "mixed.probe=%31[^,],%u,%u",
                scene->deformable.probes[index].id, &kind,
                &scene->deformable.probes[index].source_index) != 3) return false;
        scene->deformable.probes[index].kind = (ConnectedMechanicsSceneProbeKind)kind;
    }
    if(version>=2u) {
        unsigned int count;line=strtok_r(NULL,"\n",&save);
        if(line==NULL || sscanf(line,"mixed.coupling.count=%u",&count)!=1 || count>CONNECTED_MECHANICS_COUPLING_CAPACITY)return false;
        scene->coupling_count=count;
        for(index=0;index<count;++index) {
            ConnectedMechanicsCoupling *c=&scene->couplings[index];line=strtok_r(NULL,"\n",&save);int record_end=0;
            if(line==NULL || sscanf(line,"mixed.coupling=%31[^,],%u,%u,%lf,%lf,%lf%n",c->id,&c->particle_index,&c->body_index,&c->local_x_m,&c->local_y_m,&c->compliance_m_per_n,&record_end)!=6 || line[record_end]!='\0')return false;
        }
    }
    if(version>=3u) {
        unsigned int mode,count;int end=0;line=strtok_r(NULL,"\n",&save);
        if(!line || sscanf(line,"mixed.contact=%u,%u%n",&mode,&count,&end)!=2 || line[end] || count>24)return false;
        scene->contact_mode=mode;scene->boundary_edge_count=count;
        for(index=0;index<count;++index) {
            line=strtok_r(NULL,"\n",&save);end=0;
            if(!line || sscanf(line,"mixed.edge=%u,%u%n",&scene->boundary_edges[index][0],&scene->boundary_edges[index][1],&end)!=2 || line[end])return false;
        }
    }
    if(version>=4u){int end=0;line=strtok_r(NULL,"\n",&save);
        if(!line || sscanf(line,"mixed.edge_friction=%lf%n",&scene->edge_friction,&end)!=1 || line[end])return false;}
    if(version>=5){const char prefix[]="mixed.rigid_surfaces=";line=strtok_r(NULL,"\n",&save);
        if(!line || strncmp(line,prefix,sizeof(prefix)-1)!=0 ||
            !cms_project_surface_ids_parse(line+sizeof(prefix)-1,scene->rigid_surface_ids,CONNECTED_MECHANICS_RIGID_BODY_CAPACITY))return false;}
    return strtok_r(NULL, "\n", &save) == NULL &&
        connected_mechanics_sim_mixed_scene2d_validate(scene);
}
