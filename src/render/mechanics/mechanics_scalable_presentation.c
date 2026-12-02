#include "connected_mechanics_sim/render/mechanics_scalable_presentation.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool allocation_size(size_t count, size_t element_size, size_t *bytes) {
    if (bytes == NULL || count == 0u || count > SIZE_MAX / element_size) return false;
    *bytes = count * element_size;
    return true;
}

static bool point_is_anchor(const ConnectedMechanicsScalableClothWorld *world,
    uint32_t point_index) {
    size_t index;
    for (index = 0u; index < world->source.anchor_count; ++index) {
        const ConnectedMechanicsScalableClothAnchor *anchor = &world->source.anchors[index];
        if (point_index == anchor->row * world->source.columns + anchor->column) return true;
    }
    return false;
}

static uint32_t next_sample_index(uint32_t index, uint32_t stride, uint32_t limit) {
    return index + stride < limit ? index + stride : limit - 1u;
}

uint32_t connected_mechanics_sim_scalable_cloth_render_lod_stride(
    ConnectedMechanicsScalableClothRenderLod lod) {
    switch (lod) {
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_RENDER_LOD_FULL: return 1u;
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_RENDER_LOD_BALANCED: return 2u;
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_RENDER_LOD_OVERVIEW: return 4u;
        default: return 0u;
    }
}

const char *connected_mechanics_sim_scalable_cloth_render_lod_name(
    ConnectedMechanicsScalableClothRenderLod lod) {
    switch (lod) {
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_RENDER_LOD_FULL: return "full";
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_RENDER_LOD_BALANCED: return "balanced";
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_RENDER_LOD_OVERVIEW: return "overview";
        default: return "invalid";
    }
}

void connected_mechanics_sim_scalable_cloth_render_publisher_init(
    ConnectedMechanicsScalableClothRenderPublisher *publisher) {
    if (publisher != NULL) memset(publisher, 0, sizeof(*publisher));
}

void connected_mechanics_sim_scalable_cloth_render_publisher_destroy(
    ConnectedMechanicsScalableClothRenderPublisher *publisher) {
    if (publisher == NULL) return;
    free(publisher->points[0]); free(publisher->points[1]);
    free(publisher->links[0]); free(publisher->links[1]);
    memset(publisher, 0, sizeof(*publisher));
}

bool connected_mechanics_sim_scalable_cloth_render_publisher_prepare(
    ConnectedMechanicsScalableClothRenderPublisher *publisher,
    size_t point_capacity,
    size_t link_capacity) {
    ConnectedMechanicsScalableClothRenderPublisher candidate;
    size_t point_bytes, link_bytes;
    uint32_t index;
    if (publisher == NULL || !allocation_size(point_capacity, sizeof(*candidate.points[0]), &point_bytes) ||
        !allocation_size(link_capacity, sizeof(*candidate.links[0]), &link_bytes)) return false;
    connected_mechanics_sim_scalable_cloth_render_publisher_init(&candidate);
    for (index = 0u; index < 2u; ++index) {
        candidate.points[index] = calloc(1u, point_bytes);
        candidate.links[index] = calloc(1u, link_bytes);
        if (candidate.points[index] == NULL || candidate.links[index] == NULL) {
            connected_mechanics_sim_scalable_cloth_render_publisher_destroy(&candidate);
            return false;
        }
    }
    candidate.point_capacity = point_capacity;
    candidate.link_capacity = link_capacity;
    candidate.prepared = true;
    connected_mechanics_sim_scalable_cloth_render_publisher_destroy(publisher);
    *publisher = candidate;
    return true;
}

bool connected_mechanics_sim_scalable_cloth_render_publish(
    ConnectedMechanicsScalableClothRenderPublisher *publisher,
    const ConnectedMechanicsScalableClothWorld *world,
    ConnectedMechanicsScalableClothRenderLod lod) {
    ConnectedMechanicsScalableClothRenderView candidate;
    ConnectedMechanicsScalableClothRenderPoint *points;
    ConnectedMechanicsScalableClothRenderLink *links;
    uint32_t buffer, stride, row, column;
    size_t point_count = 0u, link_count = 0u;
    if (publisher == NULL || !publisher->prepared ||
        !connected_mechanics_sim_scalable_cloth_world_validate(world) ||
        (stride = connected_mechanics_sim_scalable_cloth_render_lod_stride(lod)) == 0u ||
        publisher->point_capacity < world->point_count ||
        publisher->link_capacity < world->constraint_count) return false;
    buffer = publisher->published ? (publisher->active_buffer ^ 1u) : 0u;
    points = publisher->points[buffer]; links = publisher->links[buffer];
    memset(&candidate, 0, sizeof(candidate));
    /* Sample a coherent grid, not arbitrary contiguous constraint-array slots.
     * Endpoint inclusion keeps the fabric boundary and all corner anchors
     * visible; links therefore describe neighboring sampled nodes rather than
     * accidental holes in the source topology. */
    for (row = 0u;; row = next_sample_index(row, stride, world->source.rows)) {
        for (column = 0u;; column = next_sample_index(column, stride, world->source.columns)) {
            uint32_t point_index = row * world->source.columns + column;
            points[point_count++] = (ConnectedMechanicsScalableClothRenderPoint){
                (float)world->points[point_index].x_m, (float)world->points[point_index].y_m,
                point_is_anchor(world, point_index)};
            if (column == world->source.columns - 1u) break;
        }
        if (row == world->source.rows - 1u) break;
    }
    for (row = 0u;; row = next_sample_index(row, stride, world->source.rows)) {
        uint32_t next_row = next_sample_index(row, stride, world->source.rows);
        for (column = 0u;; column = next_sample_index(column, stride, world->source.columns)) {
            uint32_t next_column = next_sample_index(column, stride, world->source.columns);
            uint32_t point_index = row * world->source.columns + column;
            const ConnectedMechanicsScalableClothPoint *point = &world->points[point_index];
            if (next_column != column) {
                const ConnectedMechanicsScalableClothPoint *right = &world->points[row * world->source.columns + next_column];
                links[link_count++] = (ConnectedMechanicsScalableClothRenderLink){
                    (float)point->x_m, (float)point->y_m, (float)right->x_m, (float)right->y_m};
            }
            if (next_row != row) {
                const ConnectedMechanicsScalableClothPoint *below = &world->points[next_row * world->source.columns + column];
                links[link_count++] = (ConnectedMechanicsScalableClothRenderLink){
                    (float)point->x_m, (float)point->y_m, (float)below->x_m, (float)below->y_m};
            }
            if (column == world->source.columns - 1u) break;
        }
        if (row == world->source.rows - 1u) break;
    }
    candidate.points = points; candidate.links = links;
    candidate.point_count = point_count; candidate.link_count = link_count;
    candidate.source_point_count = world->point_count; candidate.source_link_count = world->constraint_count;
    candidate.point_stride = stride; candidate.link_stride = stride;
    candidate.source_digest = world->topology.source_digest;
    candidate.state_digest = connected_mechanics_sim_scalable_cloth_world_state_digest(world);
    candidate.step_count = world->step_count;
    candidate.source_tier = world->source.tier;
    candidate.source_quality = world->source.quality;
    candidate.source_anchor_count = world->source.anchor_count;
    candidate.solve_profile = world->source.solve_profile;
    candidate.material_explicit = world->source.version == 3u;
    ConnectedMechanicsScalableClothSource explicit_source = world->source;
    if (connected_mechanics_sim_scalable_cloth_make_material_explicit(&explicit_source)) {
        candidate.material = explicit_source.material;
        candidate.rest = explicit_source.rest;
    }
    candidate.quality_diagnostics = world->quality_diagnostics;
    candidate.maximum_constraint_residual_m = world->maximum_constraint_residual_m;
    candidate.contact_diagnostics = world->contact_diagnostics;
    candidate.contact_quality = world->contact_quality;
    candidate.lod = lod;
    if (snprintf(candidate.hud.title, sizeof(candidate.hud.title),
            "Cloth · Tier %s %s · %s",
            connected_mechanics_sim_scalable_cloth_tier_name(world->source.tier),
            connected_mechanics_sim_scalable_cloth_quality_name(world->source.quality),
            connected_mechanics_sim_scalable_cloth_render_lod_name(lod)) < 0 ||
        snprintf(candidate.hud.summary, sizeof(candidate.hud.summary),
            "t %.3fs | step %llu | %s | %u x %u | residual %.5gm | area %.4g",
            candidate.quality_diagnostics.physical_time_seconds,
            (unsigned long long)candidate.step_count,
            candidate.solve_profile.profile_id,
            candidate.solve_profile.substeps_per_core_tick,
            candidate.solve_profile.projection_iterations_per_substep,
            candidate.quality_diagnostics.overall.maximum_m,
            candidate.quality_diagnostics.total_signed_area_ratio) < 0) return false;
    publisher->views[buffer] = candidate;
    publisher->active_buffer = buffer;
    publisher->published = true;
    return true;
}

const ConnectedMechanicsScalableClothRenderView *
connected_mechanics_sim_scalable_cloth_render_snapshot(
    const ConnectedMechanicsScalableClothRenderPublisher *publisher) {
    if (publisher == NULL || !publisher->prepared || !publisher->published ||
        publisher->active_buffer > 1u) return NULL;
    return &publisher->views[publisher->active_buffer];
}
