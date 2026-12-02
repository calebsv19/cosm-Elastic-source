#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_ANNOTATION_LAYOUT_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_ANNOTATION_LAYOUT_H

#include <stdbool.h>
#include <stddef.h>

#include "kit_render.h"

/* App-local deterministic label allocator. Higher-priority subjects reserve
   stable screen regions before low-priority running summaries are placed. */
typedef enum ConnectedMechanicsAnnotationPriority {
    CONNECTED_MECHANICS_ANNOTATION_PRIORITY_SUMMARY = 0,
    CONNECTED_MECHANICS_ANNOTATION_PRIORITY_SELECTION = 1,
    CONNECTED_MECHANICS_ANNOTATION_PRIORITY_HUD = 2
} ConnectedMechanicsAnnotationPriority;

enum { CONNECTED_MECHANICS_ANNOTATION_LAYOUT_CAPACITY = 24 };

typedef struct ConnectedMechanicsAnnotationLayout {
    KitRenderRect occupied[CONNECTED_MECHANICS_ANNOTATION_LAYOUT_CAPACITY];
    ConnectedMechanicsAnnotationPriority priorities[
        CONNECTED_MECHANICS_ANNOTATION_LAYOUT_CAPACITY];
    size_t occupied_count;
} ConnectedMechanicsAnnotationLayout;

void connected_mechanics_sim_mechanics_annotation_layout_init(
    ConnectedMechanicsAnnotationLayout *layout);

bool connected_mechanics_sim_mechanics_annotation_layout_reserve(
    ConnectedMechanicsAnnotationLayout *layout,
    KitRenderRect bounds,
    ConnectedMechanicsAnnotationPriority priority);

bool connected_mechanics_sim_mechanics_annotation_layout_place(
    ConnectedMechanicsAnnotationLayout *layout,
    KitRenderRect preferred,
    KitRenderRect viewport_bounds,
    ConnectedMechanicsAnnotationPriority priority,
    KitRenderRect *placed);

#endif
