#include "connected_mechanics_sim/mechanics/mechanics_scalable_transaction.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_world.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_contact.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define SCALABLE_CLOTH_GRAVITY_Y_M_PER_S2 (-9.81)
#define SCALABLE_CLOTH_VELOCITY_RETENTION 0.997
#define SCALABLE_CLOTH_STRUCTURAL_COMPLIANCE_M_PER_N 1e-4
#define SCALABLE_CLOTH_SHEAR_COMPLIANCE_M_PER_N 1e-3
#define SCALABLE_CLOTH_BEND_COMPLIANCE_M_PER_N 5e-2
#define SCALABLE_CLOTH_JACOBI_RELAXATION 0.2
#define SCALABLE_CLOTH_CONSTRAINT_CORRECTION_DAMPING 0.15
#define SCALABLE_CLOTH_INITIAL_CURTAIN_SPAN_RATIO 0.95
#define SCALABLE_CLOTH_PI 3.14159265358979323846

static bool count_bytes(size_t count, size_t element_size, size_t *bytes) {
    if (bytes == NULL || count == 0u || count > SIZE_MAX / element_size) return false;
    *bytes = count * element_size;
    return true;
}

static uint32_t point_index(const ConnectedMechanicsScalableClothSource *source,
    uint32_t row, uint32_t column) {
    return row * source->columns + column;
}

static bool tier_a_supported_source(const ConnectedMechanicsScalableClothSource *source) {
    return connected_mechanics_sim_scalable_cloth_source_validate(source) &&
           source->tier == CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A &&
           (source->quality == CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STRUCTURAL ||
            source->quality == CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STANDARD);
}

static size_t distance_constraint_count(const ConnectedMechanicsScalableClothTopology *topology) {
    return (size_t)topology->stretch_count + (size_t)topology->shear_count +
           (size_t)topology->bend_count;
}

static void zero_world(ConnectedMechanicsScalableClothWorld *world) {
    memset(world, 0, sizeof(*world));
}

static void reset_quality_diagnostics(ConnectedMechanicsScalableClothWorld *world) {
    ConnectedMechanicsScalableClothQualityDiagnostics *diagnostics =
        &world->quality_diagnostics;
    memset(diagnostics, 0, sizeof(*diagnostics));
    diagnostics->version = CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_DIAGNOSTICS_VERSION;
    diagnostics->source_digest = world->topology.source_digest;
    diagnostics->requested_projection_iterations =
        world->source.solve_profile.projection_iterations_per_substep;
    diagnostics->total_signed_area_ratio = 1.0;
    diagnostics->minimum_signed_area_ratio = 1.0;
    diagnostics->finite = true;
}

void connected_mechanics_sim_scalable_cloth_world_init(ConnectedMechanicsScalableClothWorld *world) {
    if (world != NULL) zero_world(world);
}

static bool add_constraint(ConnectedMechanicsScalableClothWorld *world,
    size_t *index, uint32_t a, uint32_t b, double rest_length_m,
    ConnectedMechanicsScalableClothConstraintFamily family) {
    ConnectedMechanicsScalableClothDistanceConstraint *constraint;
    if (world == NULL || index == NULL || *index >= world->constraint_count) return false;
    constraint = &world->constraints[*index];
    constraint->point_a_index = a;
    constraint->point_b_index = b;
    constraint->rest_length_m = rest_length_m;
    constraint->family = family;
    switch (family) {
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_STRUCTURAL:
            constraint->compliance_m_per_n = world->source.version == 3u ? world->source.material.stretch_compliance_m_per_n : SCALABLE_CLOTH_STRUCTURAL_COMPLIANCE_M_PER_N;
            break;
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_SHEAR:
            constraint->compliance_m_per_n = world->source.version == 3u ? world->source.material.shear_compliance_m_per_n : SCALABLE_CLOTH_SHEAR_COMPLIANCE_M_PER_N;
            break;
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_BEND:
            constraint->compliance_m_per_n = world->source.version == 3u ? world->source.material.bend_compliance_m_per_n : SCALABLE_CLOTH_BEND_COMPLIANCE_M_PER_N;
            break;
        default: return false;
    }
    *index += 1u;
    return true;
}

static void prepare_inverse_masses(ConnectedMechanicsScalableClothWorld *world);

static double curtain_anchor_span_ratio(double angle_radians, uint32_t segment_count) {
    return sin(angle_radians * 0.5) /
        ((double)segment_count * sin(angle_radians / (2.0 * (double)segment_count)));
}

static bool curated_soft_sag_source(
    const ConnectedMechanicsScalableClothSource *source) {
    if (source != NULL && source->version == 3u) return source->rest.kind == CONNECTED_MECHANICS_REST_RELAXED_CURTAIN;
    return source != NULL &&
           source->quality == CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STANDARD &&
           source->anchor_count == 2u &&
           (strcmp(source->scene_id, "cloth_sheet_32x32_v1") == 0 ||
            strcmp(source->scene_id, "cloth_32_deep_drape_v1") == 0 ||
            strcmp(source->scene_id, "cloth_32_heavy_drape_v1") == 0);
}

static bool initialize_relaxed_curtain(ConnectedMechanicsScalableClothWorld *world) {
    const ConnectedMechanicsScalableClothAnchor *first = NULL, *last = NULL;
    double rest_width, profile_width, profile_segment_length, anchor_span;
    double target_ratio, low_angle, high_angle, angle, radius;
    double midpoint_x, anchor_y;
    uint32_t row, column, iteration, segment_count;
    size_t anchor_index;
    if (!curated_soft_sag_source(&world->source)) return true;
    for (anchor_index = 0u; anchor_index < world->source.anchor_count; ++anchor_index) {
        const ConnectedMechanicsScalableClothAnchor *anchor = &world->source.anchors[anchor_index];
        if (anchor->row != 0u) return true;
        if (anchor->column == 0u) first = anchor;
        if (anchor->column + 1u == world->source.columns) last = anchor;
    }
    if (first == NULL || last == NULL || first->target_y_m != last->target_y_m) return true;
    segment_count = world->source.columns - 1u;
    rest_width = (double)segment_count * world->source.spacing_m;
    anchor_span = fabs(last->target_x_m - first->target_x_m);
    if (!isfinite(rest_width) || !isfinite(anchor_span) || anchor_span <= 0.0 ||
        anchor_span >= rest_width * (1.0 - 1e-12)) return true;
    profile_segment_length = anchor_span /
        ((double)segment_count * (world->source.version == 3u ? world->source.rest.curtain_span_ratio : SCALABLE_CLOTH_INITIAL_CURTAIN_SPAN_RATIO));
    if (profile_segment_length > world->source.spacing_m) {
        profile_segment_length = world->source.spacing_m;
    }
    profile_width = (double)segment_count * profile_segment_length;
    target_ratio = anchor_span / profile_width;
    low_angle = 1e-9;
    high_angle = SCALABLE_CLOTH_PI;
    if (target_ratio <= curtain_anchor_span_ratio(high_angle, segment_count)) return false;
    for (iteration = 0u; iteration < 64u; ++iteration) {
        double candidate = 0.5 * (low_angle + high_angle);
        if (curtain_anchor_span_ratio(candidate, segment_count) > target_ratio) {
            low_angle = candidate;
        } else {
            high_angle = candidate;
        }
    }
    angle = 0.5 * (low_angle + high_angle);
    radius = profile_segment_length /
        (2.0 * sin(angle / (2.0 * (double)segment_count)));
    midpoint_x = 0.5 * (first->target_x_m + last->target_x_m);
    anchor_y = 0.5 * (first->target_y_m + last->target_y_m);
    if (!isfinite(radius) || radius <= 0.0) return false;
    for (row = 0u; row < world->source.rows; ++row) {
        for (column = 0u; column < world->source.columns; ++column) {
            ConnectedMechanicsScalableClothPoint *point =
                &world->points[point_index(&world->source, row, column)];
            double fraction = (double)column / (double)segment_count;
            double point_angle = -0.5 * angle + fraction * angle;
            point->x_m = midpoint_x + radius * sin(point_angle);
            point->y_m = anchor_y - (double)row * world->source.spacing_m -
                radius * (cos(point_angle) - cos(0.5 * angle));
            point->previous_x_m = point->x_m;
            point->previous_y_m = point->y_m;
        }
    }
    return true;
}

static bool bind_curated_rest_pose(ConnectedMechanicsScalableClothWorld *world) {
    size_t index;
    if (!curated_soft_sag_source(&world->source)) return true;
    for (index = 0u; index < world->constraint_count; ++index) {
        ConnectedMechanicsScalableClothDistanceConstraint *constraint =
            &world->constraints[index];
        const ConnectedMechanicsScalableClothPoint *a =
            &world->points[constraint->point_a_index];
        const ConnectedMechanicsScalableClothPoint *b =
            &world->points[constraint->point_b_index];
        double rest_length_m = hypot(b->x_m - a->x_m, b->y_m - a->y_m);
        if (!isfinite(rest_length_m) || rest_length_m <= 1e-12) return false;
        constraint->rest_length_m = rest_length_m;
    }
    return true;
}

bool connected_mechanics_sim_scalable_cloth_world_reset(ConnectedMechanicsScalableClothWorld *world) {
    uint32_t row, column;
    size_t anchor_index;
    if (!connected_mechanics_sim_scalable_cloth_world_validate(world)) return false;
    for (row = 0u; row < world->source.rows; ++row) {
        for (column = 0u; column < world->source.columns; ++column) {
            ConnectedMechanicsScalableClothPoint *point = &world->points[point_index(&world->source, row, column)];
            point->x_m = ((double)column - ((double)world->source.columns - 1.0) * 0.5) * world->source.spacing_m;
            point->y_m = world->source.top_y_m - (double)row * world->source.spacing_m;
            point->previous_x_m = point->x_m;
            point->previous_y_m = point->y_m;
        }
    }
    if (!initialize_relaxed_curtain(world)) return false;
    for (size_t i = 0u; i < world->point_count; ++i) {
        world->points[i].rest_x_m = world->points[i].x_m;
        world->points[i].rest_y_m = world->points[i].y_m;
    }
    for (anchor_index = 0u; anchor_index < world->source.anchor_count; ++anchor_index) {
        const ConnectedMechanicsScalableClothAnchor *anchor = &world->source.anchors[anchor_index];
        ConnectedMechanicsScalableClothPoint *point = &world->points[point_index(&world->source, anchor->row, anchor->column)];
        point->x_m = anchor->target_x_m; point->y_m = anchor->target_y_m;
        point->previous_x_m = anchor->target_x_m; point->previous_y_m = anchor->target_y_m;
    }
    if (!bind_curated_rest_pose(world)) return false;
    prepare_inverse_masses(world);
    world->step_count = 0u;
    world->maximum_constraint_residual_m = 0.0;
    memset(&world->solver_diagnostics, 0, sizeof(world->solver_diagnostics));
    reset_quality_diagnostics(world);
    for (anchor_index = 0u; anchor_index < world->constraint_count; ++anchor_index) {
        world->constraints[anchor_index].lambda_kg_m = 0.0;
    }
    return true;
}

bool connected_mechanics_sim_scalable_cloth_world_compile(
    const ConnectedMechanicsScalableClothSource *source,
    ConnectedMechanicsScalableClothWorld *world) {
    ConnectedMechanicsScalableClothWorld candidate;
    ConnectedMechanicsScalableClothTopology topology;
    size_t point_bytes, scalar_point_bytes, constraint_bytes, key_bytes, entry_bytes, run_bytes, index = 0u;
    uint32_t row, column;
    if (world == NULL || !tier_a_supported_source(source) ||
        !connected_mechanics_sim_scalable_cloth_source_topology(source, &topology) ||
        !count_bytes(topology.point_count, sizeof(*candidate.points), &point_bytes) ||
        !count_bytes(topology.point_count, sizeof(*candidate.inverse_masses_per_kg), &scalar_point_bytes) ||
        !count_bytes(distance_constraint_count(&topology), sizeof(*candidate.constraints), &constraint_bytes) ||
        !count_bytes(distance_constraint_count(&topology), sizeof(*candidate.excluded_pair_keys), &key_bytes) ||
        !count_bytes(topology.point_count, sizeof(*candidate.cell_entries), &entry_bytes) ||
        !count_bytes(topology.point_count, sizeof(*candidate.cell_runs), &run_bytes)) return false;
    zero_world(&candidate);
    candidate.points = calloc(1u, point_bytes);
    candidate.inverse_masses_per_kg = calloc(1u, scalar_point_bytes);
    candidate.solver_delta_x_m = calloc(1u, scalar_point_bytes);
    candidate.solver_delta_y_m = calloc(1u, scalar_point_bytes);
    candidate.constraints = calloc(1u, constraint_bytes);
    candidate.excluded_pair_keys = calloc(1u, key_bytes);
    candidate.cell_entries = calloc(1u, entry_bytes);
    candidate.cell_sort_scratch = calloc(1u, entry_bytes);
    candidate.cell_runs = calloc(1u, run_bytes);
    if (candidate.points == NULL || candidate.inverse_masses_per_kg == NULL ||
        candidate.solver_delta_x_m == NULL || candidate.solver_delta_y_m == NULL ||
        candidate.constraints == NULL || candidate.excluded_pair_keys == NULL ||
        candidate.cell_entries == NULL || candidate.cell_sort_scratch == NULL || candidate.cell_runs == NULL) {
        connected_mechanics_sim_scalable_cloth_world_destroy(&candidate); return false;
    }
    candidate.source = *source; candidate.topology = topology;
    candidate.point_count = topology.point_count;
    candidate.constraint_count = distance_constraint_count(&topology);
    candidate.compiled = true;
    for (row = 0u; row < source->rows; ++row) {
        for (column = 0u; column + 1u < source->columns; ++column) {
            if (!add_constraint(&candidate, &index, point_index(source, row, column),
                    point_index(source, row, column + 1u), source->spacing_m,
                    CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_STRUCTURAL)) {
                connected_mechanics_sim_scalable_cloth_world_destroy(&candidate); return false;
            }
        }
    }
    for (row = 0u; row + 1u < source->rows; ++row) {
        for (column = 0u; column < source->columns; ++column) {
            if (!add_constraint(&candidate, &index, point_index(source, row, column),
                    point_index(source, row + 1u, column), source->spacing_m,
                    CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_STRUCTURAL)) {
                connected_mechanics_sim_scalable_cloth_world_destroy(&candidate); return false;
            }
        }
    }
    if (source->quality >= CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STANDARD) {
        double diagonal_rest_length_m = source->spacing_m * sqrt(2.0);
        for (row = 0u; row + 1u < source->rows; ++row) {
            for (column = 0u; column + 1u < source->columns; ++column) {
                if (!add_constraint(&candidate, &index, point_index(source, row, column),
                        point_index(source, row + 1u, column + 1u), diagonal_rest_length_m,
                        CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_SHEAR) ||
                    !add_constraint(&candidate, &index, point_index(source, row + 1u, column),
                        point_index(source, row, column + 1u), diagonal_rest_length_m,
                        CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_SHEAR)) {
                    connected_mechanics_sim_scalable_cloth_world_destroy(&candidate); return false;
                }
            }
        }
        for (row = 0u; row < source->rows; ++row) {
            for (column = 0u; column + 2u < source->columns; ++column) {
                if (!add_constraint(&candidate, &index, point_index(source, row, column),
                        point_index(source, row, column + 2u), source->spacing_m * 2.0,
                        CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_BEND)) {
                    connected_mechanics_sim_scalable_cloth_world_destroy(&candidate); return false;
                }
            }
        }
        for (row = 0u; row + 2u < source->rows; ++row) {
            for (column = 0u; column < source->columns; ++column) {
                if (!add_constraint(&candidate, &index, point_index(source, row, column),
                        point_index(source, row + 2u, column), source->spacing_m * 2.0,
                        CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_BEND)) {
                    connected_mechanics_sim_scalable_cloth_world_destroy(&candidate); return false;
                }
            }
        }
    }
    if (index != candidate.constraint_count || !connected_mechanics_sim_scalable_cloth_contact_prepare(&candidate) ||
        !connected_mechanics_sim_scalable_cloth_world_validate(&candidate) ||
        !connected_mechanics_sim_scalable_cloth_world_reset(&candidate)) {
        connected_mechanics_sim_scalable_cloth_world_destroy(&candidate); return false;
    }
    candidate.step_checkpoint = connected_mechanics_sim_scalable_checkpoint_create(&candidate);
    candidate.frame_checkpoint = connected_mechanics_sim_scalable_checkpoint_create(&candidate);
    if (candidate.step_checkpoint == NULL || candidate.frame_checkpoint == NULL) {
        connected_mechanics_sim_scalable_cloth_world_destroy(&candidate); return false;
    }
    connected_mechanics_sim_scalable_cloth_world_destroy(world);
    *world = candidate;
    return true;
}

void connected_mechanics_sim_scalable_cloth_world_destroy(ConnectedMechanicsScalableClothWorld *world) {
    if (world == NULL) return;
    connected_mechanics_sim_scalable_checkpoint_destroy(world->step_checkpoint);
    connected_mechanics_sim_scalable_checkpoint_destroy(world->frame_checkpoint);
    free(world->points); free(world->constraints); free(world->excluded_pair_keys);
    free(world->inverse_masses_per_kg);
    free(world->solver_delta_x_m); free(world->solver_delta_y_m);
    free(world->cell_entries); free(world->cell_sort_scratch); free(world->cell_runs); zero_world(world);
}

bool connected_mechanics_sim_scalable_cloth_world_validate(const ConnectedMechanicsScalableClothWorld *world) {
    size_t index;
    ConnectedMechanicsScalableClothTopology topology;
    if (world == NULL || !world->compiled || world->points == NULL ||
        world->inverse_masses_per_kg == NULL || world->constraints == NULL ||
        world->solver_delta_x_m == NULL || world->solver_delta_y_m == NULL ||
        world->excluded_pair_keys == NULL || world->cell_entries == NULL ||
        world->cell_sort_scratch == NULL || world->cell_runs == NULL ||
        !tier_a_supported_source(&world->source) ||
        !connected_mechanics_sim_scalable_cloth_source_topology(&world->source, &topology) ||
        world->point_count != topology.point_count ||
        world->constraint_count != distance_constraint_count(&topology) ||
        world->excluded_pair_count != world->constraint_count ||
        memcmp(&world->topology, &topology, sizeof(topology)) != 0) return false;
    for (index = 0u; index < world->constraint_count; ++index) {
        const ConnectedMechanicsScalableClothDistanceConstraint *constraint = &world->constraints[index];
        if (constraint->point_a_index >= world->point_count || constraint->point_b_index >= world->point_count ||
            constraint->point_a_index == constraint->point_b_index || !isfinite(constraint->rest_length_m) ||
            constraint->rest_length_m <= 0.0 || !isfinite(constraint->compliance_m_per_n) ||
            constraint->compliance_m_per_n <= 0.0 ||
            constraint->family < CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_STRUCTURAL ||
            constraint->family > CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_BEND) return false;
    }
    return true;
}

static void prepare_inverse_masses(ConnectedMechanicsScalableClothWorld *world) {
    size_t index;
    for (index = 0u; index < world->point_count; ++index) {
        world->inverse_masses_per_kg[index] = 1.0 / world->source.point_mass_kg;
    }
    for (index = 0u; index < world->source.anchor_count; ++index) {
        const ConnectedMechanicsScalableClothAnchor *anchor = &world->source.anchors[index];
        world->inverse_masses_per_kg[point_index(&world->source, anchor->row, anchor->column)] = 0.0;
    }
}

static void apply_anchors(ConnectedMechanicsScalableClothWorld *world) {
    size_t index;
    for (index = 0u; index < world->source.anchor_count; ++index) {
        const ConnectedMechanicsScalableClothAnchor *anchor = &world->source.anchors[index];
        ConnectedMechanicsScalableClothPoint *point =
            &world->points[point_index(&world->source, anchor->row, anchor->column)];
        point->x_m = anchor->target_x_m;
        point->y_m = anchor->target_y_m;
        point->previous_x_m = anchor->target_x_m;
        point->previous_y_m = anchor->target_y_m;
    }
}

static bool project_baseline_distance_constraint(ConnectedMechanicsScalableClothWorld *world,
    size_t constraint_index) {
    const ConnectedMechanicsScalableClothDistanceConstraint *constraint =
        &world->constraints[constraint_index];
    ConnectedMechanicsScalableClothPoint *a = &world->points[constraint->point_a_index];
    ConnectedMechanicsScalableClothPoint *b = &world->points[constraint->point_b_index];
    double dx = b->x_m - a->x_m, dy = b->y_m - a->y_m;
    double length = sqrt(dx * dx + dy * dy);
    double correction;
    if (!isfinite(length) || length <= 1e-12) return false;
    correction = 0.5 * (length - constraint->rest_length_m) / length;
    a->x_m += dx * correction;
    a->y_m += dy * correction;
    b->x_m -= dx * correction;
    b->y_m -= dy * correction;
    return isfinite(a->x_m) && isfinite(a->y_m) &&
           isfinite(b->x_m) && isfinite(b->y_m);
}

typedef struct ResidualAccumulator {
    double maximum;
    double sum_squared;
    size_t count;
} ResidualAccumulator;

static void residual_accumulate(ResidualAccumulator *accumulator, double residual) {
    if (residual > accumulator->maximum) accumulator->maximum = residual;
    accumulator->sum_squared += residual * residual;
    accumulator->count += 1u;
}

static ConnectedMechanicsScalableClothResidualDiagnostics residual_finish(
    const ResidualAccumulator *accumulator) {
    ConnectedMechanicsScalableClothResidualDiagnostics result;
    result.maximum_m = accumulator->maximum;
    result.rms_m = accumulator->count > 0u
        ? sqrt(accumulator->sum_squared / (double)accumulator->count) : 0.0;
    return result;
}

static double triangle_signed_area(const ConnectedMechanicsScalableClothPoint *a,
    const ConnectedMechanicsScalableClothPoint *b,
    const ConnectedMechanicsScalableClothPoint *c) {
    return 0.5 * ((b->x_m - a->x_m) * (c->y_m - a->y_m) -
        (b->y_m - a->y_m) * (c->x_m - a->x_m));
}

static double triangle_rest_area(const ConnectedMechanicsScalableClothPoint *a,
    const ConnectedMechanicsScalableClothPoint *b, const ConnectedMechanicsScalableClothPoint *c) {
    return 0.5 * ((b->rest_x_m-a->rest_x_m)*(c->rest_y_m-a->rest_y_m) -
        (b->rest_y_m-a->rest_y_m)*(c->rest_x_m-a->rest_x_m));
}

static bool observe_triangle_area(const ConnectedMechanicsScalableClothPoint *a,
    const ConnectedMechanicsScalableClothPoint *b,
    const ConnectedMechanicsScalableClothPoint *c, double rest_area,
    double *current_area_sum, double *rest_area_sum, double *minimum_ratio,
    double *maximum_error, size_t *inversion_count) {
    double current_area = triangle_signed_area(a, b, c);
    double ratio;
    if (!isfinite(current_area) || !isfinite(rest_area) || fabs(rest_area) <= 1e-15) return false;
    ratio = current_area / rest_area;
    if (!isfinite(ratio)) return false;
    *current_area_sum += current_area;
    *rest_area_sum += rest_area;
    if (ratio < *minimum_ratio) *minimum_ratio = ratio;
    if (fabs(ratio - 1.0) > *maximum_error) *maximum_error = fabs(ratio - 1.0);
    if (ratio <= 0.0) *inversion_count += 1u;
    return true;
}

static bool update_quality_diagnostics(ConnectedMechanicsScalableClothWorld *world,
    double dt_seconds) {
    ConnectedMechanicsScalableClothQualityDiagnostics candidate = world->quality_diagnostics;
    ResidualAccumulator overall = {0}, structural = {0}, shear = {0}, bend = {0};
    double current_area_sum = 0.0, rest_area_sum = 0.0;
    double minimum_ratio = INFINITY, maximum_area_error = 0.0;
    size_t index, anchor_index, inversion_count = 0u;
    uint32_t row, column;
    for (index = 0u; index < world->constraint_count; ++index) {
        const ConnectedMechanicsScalableClothDistanceConstraint *constraint = &world->constraints[index];
        const ConnectedMechanicsScalableClothPoint *a = &world->points[constraint->point_a_index];
        const ConnectedMechanicsScalableClothPoint *b = &world->points[constraint->point_b_index];
        double residual = fabs(hypot(b->x_m - a->x_m, b->y_m - a->y_m) -
            constraint->rest_length_m);
        if (!isfinite(residual)) return false;
        residual_accumulate(&overall, residual);
        switch (constraint->family) {
            case CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_STRUCTURAL:
                residual_accumulate(&structural, residual); break;
            case CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_SHEAR:
                residual_accumulate(&shear, residual); break;
            case CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_BEND:
                residual_accumulate(&bend, residual); break;
            default: return false;
        }
    }
    candidate.version = CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_DIAGNOSTICS_VERSION;
    candidate.source_digest = world->topology.source_digest;
    candidate.step_count = world->step_count + 1u;
    candidate.substep_dt_seconds = dt_seconds;
    candidate.physical_time_seconds += dt_seconds;
    candidate.requested_projection_iterations =
        world->source.solve_profile.projection_iterations_per_substep;
    candidate.executed_projection_iterations = candidate.requested_projection_iterations;
    candidate.constraint_evaluation_count = (uint64_t)world->constraint_count *
        (uint64_t)candidate.executed_projection_iterations;
    candidate.overall = residual_finish(&overall);
    candidate.structural = residual_finish(&structural);
    candidate.shear = residual_finish(&shear);
    candidate.bend = residual_finish(&bend);
    candidate.maximum_anchor_position_error_m = 0.0;
    candidate.maximum_anchor_previous_position_error_m = 0.0;
    for (anchor_index = 0u; anchor_index < world->source.anchor_count; ++anchor_index) {
        const ConnectedMechanicsScalableClothAnchor *anchor = &world->source.anchors[anchor_index];
        const ConnectedMechanicsScalableClothPoint *point =
            &world->points[point_index(&world->source, anchor->row, anchor->column)];
        double position_error = hypot(point->x_m - anchor->target_x_m,
            point->y_m - anchor->target_y_m);
        double previous_error = hypot(point->previous_x_m - anchor->target_x_m,
            point->previous_y_m - anchor->target_y_m);
        if (!isfinite(position_error) || !isfinite(previous_error)) return false;
        if (position_error > candidate.maximum_anchor_position_error_m)
            candidate.maximum_anchor_position_error_m = position_error;
        if (previous_error > candidate.maximum_anchor_previous_position_error_m)
            candidate.maximum_anchor_previous_position_error_m = previous_error;
    }
    for (row = 0u; row + 1u < world->source.rows; ++row) {
        for (column = 0u; column + 1u < world->source.columns; ++column) {
            const ConnectedMechanicsScalableClothPoint *top_left =
                &world->points[point_index(&world->source, row, column)];
            const ConnectedMechanicsScalableClothPoint *top_right =
                &world->points[point_index(&world->source, row, column + 1u)];
            const ConnectedMechanicsScalableClothPoint *bottom_left =
                &world->points[point_index(&world->source, row + 1u, column)];
            const ConnectedMechanicsScalableClothPoint *bottom_right =
                &world->points[point_index(&world->source, row + 1u, column + 1u)];
            double rest_area = -0.5 * world->source.spacing_m * world->source.spacing_m;
            double first_rest = world->source.version == 3u ? triangle_rest_area(top_left, top_right, bottom_right) : rest_area;
            double second_rest = world->source.version == 3u ? triangle_rest_area(top_left, bottom_right, bottom_left) : rest_area;
            if (!observe_triangle_area(top_left, top_right, bottom_right, first_rest,
                    &current_area_sum, &rest_area_sum, &minimum_ratio,
                    &maximum_area_error, &inversion_count) ||
                !observe_triangle_area(top_left, bottom_right, bottom_left, second_rest,
                    &current_area_sum, &rest_area_sum, &minimum_ratio,
                    &maximum_area_error, &inversion_count)) return false;
        }
    }
    candidate.total_signed_area_ratio = current_area_sum / rest_area_sum;
    candidate.minimum_signed_area_ratio = minimum_ratio;
    candidate.maximum_absolute_relative_area_error = maximum_area_error;
    candidate.inverted_triangle_count = inversion_count;
    candidate.finite = isfinite(candidate.physical_time_seconds) &&
        isfinite(candidate.overall.maximum_m) && isfinite(candidate.overall.rms_m) &&
        isfinite(candidate.structural.maximum_m) && isfinite(candidate.structural.rms_m) &&
        isfinite(candidate.shear.maximum_m) && isfinite(candidate.shear.rms_m) &&
        isfinite(candidate.bend.maximum_m) && isfinite(candidate.bend.rms_m) &&
        isfinite(candidate.total_signed_area_ratio) &&
        isfinite(candidate.minimum_signed_area_ratio) &&
        isfinite(candidate.maximum_absolute_relative_area_error);
    if (!candidate.finite) return false;
    world->quality_diagnostics = candidate;
    world->maximum_constraint_residual_m = candidate.overall.maximum_m;
    return true;
}

static bool step_in_place(ConnectedMechanicsScalableClothWorld *world,
    double dt_seconds) {
    size_t index, iteration, family_index;
    double maximum_residual = 0.0;
    if (!connected_mechanics_sim_scalable_cloth_world_validate(world) || !isfinite(dt_seconds) || dt_seconds <= 0.0) return false;
    double retention = world->source.version == 3u ? world->source.material.velocity_retention_per_480 : SCALABLE_CLOTH_VELOCITY_RETENTION;
    double gravity = world->source.version == 3u ? world->source.gravity_y_m_per_s2 : SCALABLE_CLOTH_GRAVITY_Y_M_PER_S2;
    if (world->source.version == 3u && dt_seconds != 1.0 / 480.0) retention = pow(retention, dt_seconds * 480.0);
    prepare_inverse_masses(world);
    for (index = 0u; index < world->point_count; ++index) {
        ConnectedMechanicsScalableClothPoint *point = &world->points[index];
        if (world->inverse_masses_per_kg[index] == 0.0 &&
            world->source.solve_profile.solver_model ==
                CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVER_XPBD_FAMILY_PROJECTION_V2) continue;
        double next_x = point->x_m + (point->x_m - point->previous_x_m) * retention;
        double next_y = point->y_m + (point->y_m - point->previous_y_m) * retention + gravity * dt_seconds * dt_seconds;
        if (!isfinite(next_x) || !isfinite(next_y)) return false;
        point->previous_x_m = point->x_m; point->previous_y_m = point->y_m;
        point->x_m = next_x; point->y_m = next_y;
    }
    if (world->source.solve_profile.solver_model ==
        CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVER_VERLET_DISTANCE_PROJECTION_V1) {
        apply_anchors(world);
        for (iteration = 0u;
             iteration < world->source.solve_profile.projection_iterations_per_substep;
             ++iteration) {
            for (index = 0u; index < world->constraint_count; ++index) {
                if (!project_baseline_distance_constraint(world, index)) return false;
            }
            apply_anchors(world);
        }
    } else if (world->source.solve_profile.solver_model ==
        CONNECTED_MECHANICS_SCALABLE_CLOTH_SOLVER_XPBD_FAMILY_PROJECTION_V2) {
        for (index = 0u; index < world->constraint_count; ++index) {
            world->constraints[index].lambda_kg_m = 0.0;
        }
        for (iteration = 0u;
             iteration < world->source.solve_profile.projection_iterations_per_substep;
             ++iteration) {
        memset(world->solver_delta_x_m, 0, world->point_count * sizeof(*world->solver_delta_x_m));
        memset(world->solver_delta_y_m, 0, world->point_count * sizeof(*world->solver_delta_y_m));
        for (family_index = 0u; family_index < 3u; ++family_index) {
            size_t family_begin = family_index == 0u ? 0u :
                (family_index == 1u ? world->topology.stretch_count :
                    (size_t)world->topology.stretch_count + world->topology.shear_count);
            size_t family_count = family_index == 0u ? world->topology.stretch_count :
                (family_index == 1u ? world->topology.shear_count : world->topology.bend_count);
            size_t family_offset;
            for (family_offset = 0u; family_offset < family_count; ++family_offset) {
                index = family_begin + ((iteration & 1u) == 0u ? family_offset :
                    family_count - 1u - family_offset);
                ConnectedMechanicsScalableClothDistanceConstraint *constraint = &world->constraints[index];
                ConnectedMechanicsScalableClothPoint *a = &world->points[constraint->point_a_index];
                ConnectedMechanicsScalableClothPoint *b = &world->points[constraint->point_b_index];
                double dx = b->x_m - a->x_m, dy = b->y_m - a->y_m;
                double length = sqrt(dx * dx + dy * dy);
                double residual, alpha, inverse_mass_sum, delta_lambda, nx, ny;
                if (!isfinite(length) || length <= 1e-12) return false;
                residual = length - constraint->rest_length_m;
                alpha = constraint->compliance_m_per_n / (dt_seconds * dt_seconds);
                inverse_mass_sum = world->inverse_masses_per_kg[constraint->point_a_index] +
                    world->inverse_masses_per_kg[constraint->point_b_index];
                if (inverse_mass_sum <= 0.0) continue;
                delta_lambda = (-residual - alpha * constraint->lambda_kg_m) /
                    (inverse_mass_sum + alpha);
                delta_lambda *= SCALABLE_CLOTH_JACOBI_RELAXATION;
                constraint->lambda_kg_m += delta_lambda;
                nx = dx / length; ny = dy / length;
                world->solver_delta_x_m[constraint->point_a_index] -=
                    world->inverse_masses_per_kg[constraint->point_a_index] * nx * delta_lambda;
                world->solver_delta_y_m[constraint->point_a_index] -=
                    world->inverse_masses_per_kg[constraint->point_a_index] * ny * delta_lambda;
                world->solver_delta_x_m[constraint->point_b_index] +=
                    world->inverse_masses_per_kg[constraint->point_b_index] * nx * delta_lambda;
                world->solver_delta_y_m[constraint->point_b_index] +=
                    world->inverse_masses_per_kg[constraint->point_b_index] * ny * delta_lambda;
            }
        }
        for (index = 0u; index < world->point_count; ++index) {
            world->points[index].x_m += world->solver_delta_x_m[index];
            world->points[index].y_m += world->solver_delta_y_m[index];
            world->points[index].previous_x_m +=
                world->solver_delta_x_m[index] * (world->source.version == 3u ? world->source.material.correction_damping : SCALABLE_CLOTH_CONSTRAINT_CORRECTION_DAMPING);
            world->points[index].previous_y_m +=
                world->solver_delta_y_m[index] * (world->source.version == 3u ? world->source.material.correction_damping : SCALABLE_CLOTH_CONSTRAINT_CORRECTION_DAMPING);
            if (!isfinite(world->points[index].x_m) || !isfinite(world->points[index].y_m)) return false;
        }
        }
    } else {
        return false;
    }
    memset(&world->solver_diagnostics, 0, sizeof(world->solver_diagnostics));
    for (index = 0u; index < world->constraint_count; ++index) {
        const ConnectedMechanicsScalableClothDistanceConstraint *constraint = &world->constraints[index];
        const ConnectedMechanicsScalableClothPoint *a = &world->points[constraint->point_a_index];
        const ConnectedMechanicsScalableClothPoint *b = &world->points[constraint->point_b_index];
        double residual = fabs(hypot(b->x_m - a->x_m, b->y_m - a->y_m) - constraint->rest_length_m);
        if (!isfinite(residual)) return false;
        if (residual > maximum_residual) maximum_residual = residual;
        switch (constraint->family) {
            case CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_STRUCTURAL:
                if (residual > world->solver_diagnostics.structural_maximum_residual_m)
                    world->solver_diagnostics.structural_maximum_residual_m = residual;
                break;
            case CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_SHEAR:
                if (residual > world->solver_diagnostics.shear_maximum_residual_m)
                    world->solver_diagnostics.shear_maximum_residual_m = residual;
                break;
            case CONNECTED_MECHANICS_SCALABLE_CLOTH_FAMILY_BEND:
                if (residual > world->solver_diagnostics.bend_maximum_residual_m)
                    world->solver_diagnostics.bend_maximum_residual_m = residual;
                break;
            default: return false;
        }
    }
    world->solver_diagnostics.physical_time_seconds =
        ((double)world->step_count + 1.0) * dt_seconds;
    world->solver_diagnostics.iterations_last_step =
        world->source.solve_profile.projection_iterations_per_substep;
    world->solver_diagnostics.projections_last_step =
        world->constraint_count * world->source.solve_profile.projection_iterations_per_substep;
    world->maximum_constraint_residual_m = maximum_residual;
    if (!connected_mechanics_sim_scalable_cloth_contact_resolve(world)) return false;
    if (!update_quality_diagnostics(world, dt_seconds)) return false;
    world->step_count += 1u;
    return true;
}

bool connected_mechanics_sim_scalable_cloth_world_step(ConnectedMechanicsScalableClothWorld *world,
    double dt_seconds) {
    if (!connected_mechanics_sim_scalable_cloth_world_validate(world) ||
        !isfinite(dt_seconds) || dt_seconds <= 0.0 ||
        !connected_mechanics_sim_scalable_checkpoint_save(world->step_checkpoint, world)) return false;
    if (step_in_place(world, dt_seconds)) return true;
    (void)connected_mechanics_sim_scalable_checkpoint_restore(world->step_checkpoint, world);
    return false;
}

bool connected_mechanics_sim_scalable_cloth_world_set_contact_quality(
    ConnectedMechanicsScalableClothWorld *world,
    ConnectedMechanicsScalableClothContactQuality quality) {
    if (!connected_mechanics_sim_scalable_cloth_world_validate(world) ||
        quality < CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_DISABLED ||
        quality > CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_STRESS) return false;
    world->contact_quality = quality;
    memset(&world->contact_diagnostics, 0, sizeof(world->contact_diagnostics));
    return true;
}

const char *connected_mechanics_sim_scalable_cloth_contact_quality_name(
    ConnectedMechanicsScalableClothContactQuality quality) {
    switch (quality) {
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_DISABLED: return "disabled";
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_PREVIEW: return "preview";
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_STANDARD: return "standard";
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_HIGH: return "high";
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_STRESS: return "stress";
        default: return "invalid";
    }
}

static uint64_t hash_bytes(uint64_t hash, const void *data, size_t size) {
    const unsigned char *bytes = data;
    size_t index;
    for (index = 0u; index < size; ++index) hash = (hash ^ bytes[index]) * UINT64_C(1099511628211);
    return hash;
}

uint64_t connected_mechanics_sim_scalable_cloth_world_state_digest(const ConnectedMechanicsScalableClothWorld *world) {
    uint64_t hash = UINT64_C(1469598103934665603);
    size_t index;
    if (!connected_mechanics_sim_scalable_cloth_world_validate(world)) return 0u;
    hash = hash_bytes(hash, &world->topology.source_digest, sizeof(world->topology.source_digest));
    hash = hash_bytes(hash, &world->step_count, sizeof(world->step_count));
    for (index = 0u; index < world->point_count; ++index) {
        /* Preserve the legacy physical-state byte stream. Rest coordinates are
         * deterministically derived from source, not mutable physical state. */
        const double physical[4] = {world->points[index].x_m, world->points[index].y_m,
            world->points[index].previous_x_m, world->points[index].previous_y_m};
        hash = hash_bytes(hash, physical, sizeof(physical));
    }
    return hash;
}
