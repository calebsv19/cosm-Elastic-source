#include "connected_mechanics_sim/mechanics/mechanics_scalable_transaction.h"
#include <stdlib.h>
#include <string.h>

struct ConnectedMechanicsScalableClothCheckpoint {
    ConnectedMechanicsScalableClothWorld saved;
    size_t point_count;
    size_t constraint_count;
    size_t byte_count;
    bool valid;
    unsigned char data[];
};

static size_t checkpoint_bytes(const ConnectedMechanicsScalableClothWorld *world) {
    /* Counts were checked and bounded by Tier A compile/validation. */
    return world->point_count * (sizeof(*world->points) +
        3u * sizeof(double) + 2u * sizeof(*world->cell_entries) + sizeof(*world->cell_runs)) +
        world->constraint_count * (sizeof(*world->constraints) + sizeof(*world->excluded_pair_keys));
}

static void copy_buffers(ConnectedMechanicsScalableClothWorld *world,
    unsigned char *data, bool restore) {
    size_t at = 0u;
#define COPY(pointer, count) do { \
    size_t n = (count) * sizeof(*(pointer)); \
    if (restore) memcpy((pointer), data + at, n); \
    else memcpy(data + at, (pointer), n); \
    at += n; \
} while (0)
    COPY(world->points, world->point_count);
    COPY(world->inverse_masses_per_kg, world->point_count);
    COPY(world->solver_delta_x_m, world->point_count);
    COPY(world->solver_delta_y_m, world->point_count);
    COPY(world->constraints, world->constraint_count);
    COPY(world->excluded_pair_keys, world->constraint_count);
    COPY(world->cell_entries, world->point_count);
    COPY(world->cell_sort_scratch, world->point_count);
    COPY(world->cell_runs, world->point_count);
#undef COPY
}

ConnectedMechanicsScalableClothCheckpoint *connected_mechanics_sim_scalable_checkpoint_create(
    const ConnectedMechanicsScalableClothWorld *world) {
    ConnectedMechanicsScalableClothCheckpoint *checkpoint;
    size_t bytes;
    if (!connected_mechanics_sim_scalable_cloth_world_validate(world)) return NULL;
    bytes = checkpoint_bytes(world);
    if (bytes > SIZE_MAX - sizeof(*checkpoint)) return NULL;
    checkpoint = calloc(1u, sizeof(*checkpoint) + bytes);
    if (checkpoint != NULL) {
        checkpoint->point_count = world->point_count;
        checkpoint->constraint_count = world->constraint_count;
        checkpoint->byte_count = bytes;
    }
    return checkpoint;
}

void connected_mechanics_sim_scalable_checkpoint_destroy(ConnectedMechanicsScalableClothCheckpoint *checkpoint) {
    free(checkpoint);
}

bool connected_mechanics_sim_scalable_checkpoint_save(
    ConnectedMechanicsScalableClothCheckpoint *checkpoint, const ConnectedMechanicsScalableClothWorld *world) {
    if (checkpoint == NULL || !connected_mechanics_sim_scalable_cloth_world_validate(world) ||
        checkpoint->point_count != world->point_count || checkpoint->constraint_count != world->constraint_count ||
        checkpoint->byte_count != checkpoint_bytes(world)) return false;
    checkpoint->saved = *world;
    copy_buffers(&checkpoint->saved, checkpoint->data, false);
    checkpoint->valid = true;
    return true;
}

bool connected_mechanics_sim_scalable_checkpoint_restore(
    const ConnectedMechanicsScalableClothCheckpoint *checkpoint, ConnectedMechanicsScalableClothWorld *world) {
    const ConnectedMechanicsScalableClothWorld *saved;
    if (checkpoint == NULL || !checkpoint->valid || world == NULL) return false;
    saved = &checkpoint->saved;
    /* Require the same live allocation identity before restoring scalar state.
     * Do not validate mutated numeric/source data: that is what we restore. */
    if (world->points != saved->points || world->constraints != saved->constraints ||
        world->inverse_masses_per_kg != saved->inverse_masses_per_kg ||
        world->solver_delta_x_m != saved->solver_delta_x_m || world->solver_delta_y_m != saved->solver_delta_y_m ||
        world->excluded_pair_keys != saved->excluded_pair_keys || world->cell_entries != saved->cell_entries ||
        world->cell_sort_scratch != saved->cell_sort_scratch || world->cell_runs != saved->cell_runs ||
        world->step_checkpoint != saved->step_checkpoint || world->frame_checkpoint != saved->frame_checkpoint) return false;
    *world = *saved;
    /* Restore reads data but does not modify it. */
    copy_buffers(world, (unsigned char *)checkpoint->data, true);
    return true;
}
