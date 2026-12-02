#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"

static bool source_supported(const ConnectedMechanicsScalableClothSource *source) {
    return connected_mechanics_sim_scalable_cloth_source_validate(source) &&
           source->tier == CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A &&
           (source->quality == CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STRUCTURAL ||
            source->quality == CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STANDARD);
}

void connected_mechanics_sim_scalable_cloth_session_shutdown(
    ConnectedMechanicsAppContext *context) {
    if (context == NULL) return;
    connected_mechanics_sim_scalable_cloth_world_destroy(&context->scalable_cloth_world);
    connected_mechanics_sim_scalable_cloth_render_publisher_destroy(&context->scalable_cloth_publisher);
    context->scalable_cloth_source_digest = 0u;
    context->scalable_cloth_active = false;
}

bool connected_mechanics_sim_scalable_cloth_session_sync(
    ConnectedMechanicsAppContext *context) {
    const ConnectedMechanicsScalableClothSource *source;
    ConnectedMechanicsScalableClothWorld candidate_world;
    ConnectedMechanicsScalableClothRenderPublisher candidate_publisher;
    uint64_t digest;
    if (context == NULL) return false;
    if (context->project_session.document.active_system !=
            CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH ||
        !context->project_session.document.scalable_cloth_source_present) {
        connected_mechanics_sim_scalable_cloth_session_shutdown(context);
        return true;
    }
    source = &context->project_session.document.scalable_cloth_source;
    if (!source_supported(source)) {
        return false;
    }
    digest = connected_mechanics_sim_scalable_cloth_source_digest(source);
    if (context->scalable_cloth_active && context->scalable_cloth_source_digest == digest &&
        connected_mechanics_sim_scalable_cloth_world_validate(&context->scalable_cloth_world) &&
        connected_mechanics_sim_scalable_cloth_render_snapshot(&context->scalable_cloth_publisher) != NULL) return true;
    connected_mechanics_sim_scalable_cloth_world_init(&candidate_world);
    connected_mechanics_sim_scalable_cloth_render_publisher_init(&candidate_publisher);
    if (!connected_mechanics_sim_scalable_cloth_world_compile(source, &candidate_world) ||
        !connected_mechanics_sim_scalable_cloth_render_publisher_prepare(&candidate_publisher,
            candidate_world.point_count, candidate_world.constraint_count) ||
        !connected_mechanics_sim_scalable_cloth_render_publish(&candidate_publisher,
            &candidate_world, CONNECTED_MECHANICS_SCALABLE_CLOTH_RENDER_LOD_OVERVIEW)) {
        connected_mechanics_sim_scalable_cloth_world_destroy(&candidate_world);
        connected_mechanics_sim_scalable_cloth_render_publisher_destroy(&candidate_publisher);
        return false;
    }
    connected_mechanics_sim_scalable_cloth_session_shutdown(context);
    context->scalable_cloth_world = candidate_world;
    context->scalable_cloth_publisher = candidate_publisher;
    context->scalable_cloth_source_digest = digest;
    context->scalable_cloth_active = true;
    return true;
}

bool connected_mechanics_sim_scalable_cloth_session_step(
    ConnectedMechanicsAppContext *context, double dt_seconds) {
    return context != NULL && (!context->scalable_cloth_active ||
        connected_mechanics_sim_scalable_cloth_world_step(&context->scalable_cloth_world, dt_seconds));
}

bool connected_mechanics_sim_scalable_cloth_session_publish(
    ConnectedMechanicsAppContext *context) {
    return context != NULL && (!context->scalable_cloth_active ||
        connected_mechanics_sim_scalable_cloth_render_publish(&context->scalable_cloth_publisher,
            &context->scalable_cloth_world, CONNECTED_MECHANICS_SCALABLE_CLOTH_RENDER_LOD_OVERVIEW));
}
