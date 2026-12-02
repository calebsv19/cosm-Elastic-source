#ifndef CONNECTED_MECHANICS_SIM_RENDER_MECHANICS_SCALABLE_PRESENTATION_H
#define CONNECTED_MECHANICS_SIM_RENDER_MECHANICS_SCALABLE_PRESENTATION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "connected_mechanics_sim/mechanics/mechanics_scalable_world.h"

/* K17-S4 is deliberately a packed presentation boundary.  It does not expose
 * mutable solver storage, and it is not lowered through the fixed-size legacy
 * KitRender command frame.  A later renderer integration can consume these
 * compact immutable batches directly. */
typedef enum ConnectedMechanicsScalableClothRenderLod {
    CONNECTED_MECHANICS_SCALABLE_CLOTH_RENDER_LOD_FULL = 0,
    CONNECTED_MECHANICS_SCALABLE_CLOTH_RENDER_LOD_BALANCED = 1,
    CONNECTED_MECHANICS_SCALABLE_CLOTH_RENDER_LOD_OVERVIEW = 2
} ConnectedMechanicsScalableClothRenderLod;

typedef struct ConnectedMechanicsScalableClothRenderPoint {
    float x_m;
    float y_m;
    bool anchored;
} ConnectedMechanicsScalableClothRenderPoint;

typedef struct ConnectedMechanicsScalableClothRenderLink {
    float ax_m;
    float ay_m;
    float bx_m;
    float by_m;
} ConnectedMechanicsScalableClothRenderLink;

typedef struct ConnectedMechanicsScalableClothRenderHud {
    char title[64];
    char summary[160];
} ConnectedMechanicsScalableClothRenderHud;

typedef struct ConnectedMechanicsScalableClothRenderView {
    const ConnectedMechanicsScalableClothRenderPoint *points;
    const ConnectedMechanicsScalableClothRenderLink *links;
    size_t point_count;
    size_t link_count;
    size_t source_point_count;
    size_t source_link_count;
    uint32_t point_stride;
    uint32_t link_stride;
    uint64_t source_digest;
    uint64_t state_digest;
    uint64_t step_count;
    ConnectedMechanicsScalableClothTier source_tier;
    ConnectedMechanicsScalableClothQuality source_quality;
    size_t source_anchor_count;
    ConnectedMechanicsScalableClothSolveProfile solve_profile;
    bool material_explicit;
    ConnectedMechanicsElasticMaterial material;
    ConnectedMechanicsRestState rest;
    ConnectedMechanicsScalableClothQualityDiagnostics quality_diagnostics;
    double maximum_constraint_residual_m;
    ConnectedMechanicsScalableClothContactDiagnostics contact_diagnostics;
    ConnectedMechanicsScalableClothContactQuality contact_quality;
    ConnectedMechanicsScalableClothRenderLod lod;
    ConnectedMechanicsScalableClothRenderHud hud;
} ConnectedMechanicsScalableClothRenderView;

typedef struct ConnectedMechanicsScalableClothRenderPublisher {
    ConnectedMechanicsScalableClothRenderPoint *points[2];
    ConnectedMechanicsScalableClothRenderLink *links[2];
    size_t point_capacity;
    size_t link_capacity;
    ConnectedMechanicsScalableClothRenderView views[2];
    uint32_t active_buffer;
    bool prepared;
    bool published;
} ConnectedMechanicsScalableClothRenderPublisher;

void connected_mechanics_sim_scalable_cloth_render_publisher_init(
    ConnectedMechanicsScalableClothRenderPublisher *publisher);
bool connected_mechanics_sim_scalable_cloth_render_publisher_prepare(
    ConnectedMechanicsScalableClothRenderPublisher *publisher,
    size_t point_capacity,
    size_t link_capacity);
void connected_mechanics_sim_scalable_cloth_render_publisher_destroy(
    ConnectedMechanicsScalableClothRenderPublisher *publisher);
bool connected_mechanics_sim_scalable_cloth_render_publish(
    ConnectedMechanicsScalableClothRenderPublisher *publisher,
    const ConnectedMechanicsScalableClothWorld *world,
    ConnectedMechanicsScalableClothRenderLod lod);
const ConnectedMechanicsScalableClothRenderView *
connected_mechanics_sim_scalable_cloth_render_snapshot(
    const ConnectedMechanicsScalableClothRenderPublisher *publisher);
uint32_t connected_mechanics_sim_scalable_cloth_render_lod_stride(
    ConnectedMechanicsScalableClothRenderLod lod);
const char *connected_mechanics_sim_scalable_cloth_render_lod_name(
    ConnectedMechanicsScalableClothRenderLod lod);

#endif
