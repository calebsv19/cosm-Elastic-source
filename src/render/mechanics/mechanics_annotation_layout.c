#include "connected_mechanics_sim/render/mechanics_annotation_layout.h"

#include <string.h>

static bool overlaps(KitRenderRect a, KitRenderRect b) {
    return a.x < b.x + b.width && a.x + a.width > b.x &&
        a.y < b.y + b.height && a.y + a.height > b.y;
}

static bool contains(KitRenderRect outer, KitRenderRect inner) {
    return inner.x >= outer.x && inner.y >= outer.y &&
        inner.x + inner.width <= outer.x + outer.width &&
        inner.y + inner.height <= outer.y + outer.height;
}

void connected_mechanics_sim_mechanics_annotation_layout_init(
    ConnectedMechanicsAnnotationLayout *layout) {
    if (layout != NULL) memset(layout, 0, sizeof(*layout));
}

bool connected_mechanics_sim_mechanics_annotation_layout_reserve(
    ConnectedMechanicsAnnotationLayout *layout,
    KitRenderRect bounds,
    ConnectedMechanicsAnnotationPriority priority) {
    if (layout == NULL || layout->occupied_count >= CONNECTED_MECHANICS_ANNOTATION_LAYOUT_CAPACITY) {
        return false;
    }
    layout->occupied[layout->occupied_count] = bounds;
    layout->priorities[layout->occupied_count] = priority;
    layout->occupied_count += 1u;
    return true;
}

bool connected_mechanics_sim_mechanics_annotation_layout_place(
    ConnectedMechanicsAnnotationLayout *layout,
    KitRenderRect preferred,
    KitRenderRect viewport_bounds,
    ConnectedMechanicsAnnotationPriority priority,
    KitRenderRect *placed) {
    static const float offsets[][2] = {
        {0.0f, 0.0f}, {54.0f, 0.0f}, {-54.0f, 0.0f},
        {0.0f, 24.0f}, {0.0f, -24.0f}, {108.0f, 0.0f}, {-108.0f, 0.0f},
        {54.0f, 24.0f}, {-54.0f, 24.0f}
    };
    size_t candidate_index;
    if (layout == NULL || placed == NULL) return false;
    for (candidate_index = 0u;
         candidate_index < sizeof(offsets) / sizeof(offsets[0]); ++candidate_index) {
        KitRenderRect candidate = {preferred.x + offsets[candidate_index][0],
                                   preferred.y + offsets[candidate_index][1],
                                   preferred.width, preferred.height};
        size_t occupied_index;
        bool blocked = !contains(viewport_bounds, candidate);
        for (occupied_index = 0u; !blocked && occupied_index < layout->occupied_count;
             ++occupied_index) {
            if (layout->priorities[occupied_index] >= priority &&
                overlaps(candidate, layout->occupied[occupied_index])) {
                blocked = true;
            }
        }
        if (!blocked) {
            *placed = candidate;
            return connected_mechanics_sim_mechanics_annotation_layout_reserve(
                layout, candidate, priority);
        }
    }
    return false;
}
