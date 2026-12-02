#include "connected_mechanics_sim/mechanics/mechanics_scalable_contact.h"

#include <limits.h>
#include <math.h>
#include <string.h>

static uint64_t pair_key(uint32_t a, uint32_t b) {
    uint32_t low = a < b ? a : b;
    uint32_t high = a < b ? b : a;
    return ((uint64_t)low << 32u) | high;
}

static int entry_compare(const ConnectedMechanicsScalableClothCellEntry *a,
    const ConnectedMechanicsScalableClothCellEntry *b) {
    if (a->cell_y != b->cell_y) return a->cell_y < b->cell_y ? -1 : 1;
    if (a->cell_x != b->cell_x) return a->cell_x < b->cell_x ? -1 : 1;
    if (a->point_index != b->point_index) return a->point_index < b->point_index ? -1 : 1;
    return 0;
}

static void merge_entries(ConnectedMechanicsScalableClothCellEntry *entries,
    ConnectedMechanicsScalableClothCellEntry *scratch, size_t begin, size_t middle, size_t end) {
    size_t left = begin, right = middle, output = begin, index;
    while (left < middle && right < end) {
        if (entry_compare(&entries[left], &entries[right]) <= 0) scratch[output++] = entries[left++];
        else scratch[output++] = entries[right++];
    }
    while (left < middle) scratch[output++] = entries[left++];
    while (right < end) scratch[output++] = entries[right++];
    for (index = begin; index < end; ++index) entries[index] = scratch[index];
}

static void sort_entries(ConnectedMechanicsScalableClothCellEntry *entries,
    ConnectedMechanicsScalableClothCellEntry *scratch, size_t count) {
    size_t width;
    for (width = 1u; width < count; width *= 2u) {
        size_t begin;
        for (begin = 0u; begin < count; begin += 2u * width) {
            size_t middle = begin + width < count ? begin + width : count;
            size_t end = begin + 2u * width < count ? begin + 2u * width : count;
            if (middle < end) merge_entries(entries, scratch, begin, middle, end);
        }
        if (width > count / 2u) break;
    }
}

static bool point_is_anchor(const ConnectedMechanicsScalableClothWorld *world, uint32_t point_index) {
    size_t index;
    for (index = 0u; index < world->source.anchor_count; ++index) {
        const ConnectedMechanicsScalableClothAnchor *anchor = &world->source.anchors[index];
        if (point_index == anchor->row * world->source.columns + anchor->column) return true;
    }
    return false;
}

static bool excluded(const ConnectedMechanicsScalableClothWorld *world, uint32_t a, uint32_t b) {
    uint64_t key = pair_key(a, b);
    size_t low = 0u, high = world->excluded_pair_count;
    while (low < high) {
        size_t middle = low + (high - low) / 2u;
        if (world->excluded_pair_keys[middle] < key) low = middle + 1u;
        else high = middle;
    }
    return low < world->excluded_pair_count && world->excluded_pair_keys[low] == key;
}

bool connected_mechanics_sim_scalable_cloth_contact_prepare(ConnectedMechanicsScalableClothWorld *world) {
    size_t index;
    if (world == NULL || world->constraints == NULL || world->excluded_pair_keys == NULL ||
        world->constraint_count == 0u) return false;
    for (index = 0u; index < world->constraint_count; ++index) {
        const ConnectedMechanicsScalableClothDistanceConstraint *constraint = &world->constraints[index];
        size_t insert = index;
        uint64_t value;
        if (constraint->point_a_index >= world->point_count || constraint->point_b_index >= world->point_count) return false;
        value = pair_key(constraint->point_a_index, constraint->point_b_index);
        while (insert > 0u && world->excluded_pair_keys[insert - 1u] > value) {
            world->excluded_pair_keys[insert] = world->excluded_pair_keys[insert - 1u];
            --insert;
        }
        world->excluded_pair_keys[insert] = value;
    }
    world->excluded_pair_count = world->constraint_count;
    return true;
}

static bool quality_parameters(ConnectedMechanicsScalableClothContactQuality quality,
    double *radius_m, size_t *iterations) {
    if (radius_m == NULL || iterations == NULL) return false;
    switch (quality) {
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_PREVIEW: *radius_m = 0.018; *iterations = 1u; return true;
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_STANDARD: *radius_m = 0.022; *iterations = 2u; return true;
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_HIGH: *radius_m = 0.026; *iterations = 4u; return true;
        case CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_STRESS: *radius_m = 0.030; *iterations = 8u; return true;
        default: return false;
    }
}

static bool build_grid(ConnectedMechanicsScalableClothWorld *world, double cell_size) {
    size_t index, run_count = 0u;
    if (world == NULL || !isfinite(cell_size) || cell_size <= 0.0) return false;
    for (index = 0u; index < world->point_count; ++index) {
        const ConnectedMechanicsScalableClothPoint *point = &world->points[index];
        double x = floor(point->x_m / cell_size), y = floor(point->y_m / cell_size);
        if (!isfinite(x) || !isfinite(y) || x < (double)INT64_MIN || x > (double)INT64_MAX ||
            y < (double)INT64_MIN || y > (double)INT64_MAX) return false;
        world->cell_entries[index] = (ConnectedMechanicsScalableClothCellEntry){(int64_t)x, (int64_t)y, (uint32_t)index};
    }
    sort_entries(world->cell_entries, world->cell_sort_scratch, world->point_count);
    for (index = 0u; index < world->point_count;) {
        size_t end = index + 1u;
        while (end < world->point_count && world->cell_entries[end].cell_x == world->cell_entries[index].cell_x &&
               world->cell_entries[end].cell_y == world->cell_entries[index].cell_y) ++end;
        world->cell_runs[run_count++] = (ConnectedMechanicsScalableClothCellRun){world->cell_entries[index].cell_x, world->cell_entries[index].cell_y, index, end};
        index = end;
    }
    world->contact_diagnostics.cell_count = run_count;
    return true;
}

static const ConnectedMechanicsScalableClothCellRun *find_run(
    const ConnectedMechanicsScalableClothWorld *world, int64_t x, int64_t y) {
    size_t low = 0u, high = world->contact_diagnostics.cell_count;
    while (low < high) {
        size_t middle = low + (high - low) / 2u;
        const ConnectedMechanicsScalableClothCellRun *run = &world->cell_runs[middle];
        if (run->cell_y < y || (run->cell_y == y && run->cell_x < x)) low = middle + 1u;
        else high = middle;
    }
    if (low < world->contact_diagnostics.cell_count && world->cell_runs[low].cell_x == x && world->cell_runs[low].cell_y == y) return &world->cell_runs[low];
    return NULL;
}

static bool resolve_pair(ConnectedMechanicsScalableClothWorld *world, uint32_t a_index, uint32_t b_index,
    double radius_m) {
    ConnectedMechanicsScalableClothPoint *a, *b;
    double dx, dy, length, target = radius_m * 2.0, penetration;
    bool a_anchor, b_anchor;
    world->contact_diagnostics.candidate_count += 1u;
    if (excluded(world, a_index, b_index)) { world->contact_diagnostics.excluded_pair_count += 1u; return true; }
    a = &world->points[a_index]; b = &world->points[b_index];
    dx = b->x_m - a->x_m; dy = b->y_m - a->y_m; length = hypot(dx, dy);
    if (!isfinite(length)) return false;
    if (length >= target) return true;
    if (length <= 1e-12) {
        dx = a_index < b_index ? 1.0 : -1.0;
        dy = 0.0;
        length = 1.0;
        penetration = target;
    } else {
        penetration = target - length;
    }
    a_anchor = point_is_anchor(world, a_index); b_anchor = point_is_anchor(world, b_index);
    if (a_anchor && b_anchor) return true;
    if (a_anchor) { b->x_m += dx / length * penetration; b->y_m += dy / length * penetration; }
    else if (b_anchor) { a->x_m -= dx / length * penetration; a->y_m -= dy / length * penetration; }
    else { double half = penetration * 0.5; a->x_m -= dx / length * half; a->y_m -= dy / length * half; b->x_m += dx / length * half; b->y_m += dy / length * half; }
    if (!isfinite(a->x_m) || !isfinite(a->y_m) || !isfinite(b->x_m) || !isfinite(b->y_m)) return false;
    world->contact_diagnostics.contact_count += 1u;
    if (penetration > world->contact_diagnostics.maximum_penetration_m) world->contact_diagnostics.maximum_penetration_m = penetration;
    return true;
}

static bool resolve_run_pair(ConnectedMechanicsScalableClothWorld *world,
    const ConnectedMechanicsScalableClothCellRun *left, const ConnectedMechanicsScalableClothCellRun *right,
    bool same_run, double radius_m) {
    size_t a, b;
    for (a = left->begin_index; a < left->end_index; ++a) {
        size_t start = same_run ? a + 1u : right->begin_index;
        for (b = start; b < right->end_index; ++b) {
            if (!resolve_pair(world, world->cell_entries[a].point_index, world->cell_entries[b].point_index, radius_m)) return false;
        }
    }
    return true;
}

bool connected_mechanics_sim_scalable_cloth_contact_resolve(ConnectedMechanicsScalableClothWorld *world) {
    static const int64_t neighbor_offsets[4][2] = {{1, 0}, {-1, 1}, {0, 1}, {1, 1}};
    double radius_m;
    size_t iterations, iteration, run_index, offset;
    if (world == NULL) return false;
    memset(&world->contact_diagnostics, 0, sizeof(world->contact_diagnostics));
    if (world->contact_quality == CONNECTED_MECHANICS_SCALABLE_CLOTH_CONTACT_DISABLED) return true;
    if (!quality_parameters(world->contact_quality, &radius_m, &iterations)) return false;
    for (iteration = 0u; iteration < iterations; ++iteration) {
        if (!build_grid(world, radius_m * 2.0)) return false;
        for (run_index = 0u; run_index < world->contact_diagnostics.cell_count; ++run_index) {
            const ConnectedMechanicsScalableClothCellRun *run = &world->cell_runs[run_index];
            if (!resolve_run_pair(world, run, run, true, radius_m)) return false;
            for (offset = 0u; offset < 4u; ++offset) {
                const ConnectedMechanicsScalableClothCellRun *neighbor = find_run(world, run->cell_x + neighbor_offsets[offset][0], run->cell_y + neighbor_offsets[offset][1]);
                if (neighbor != NULL && !resolve_run_pair(world, run, neighbor, false, radius_m)) return false;
            }
        }
    }
    return true;
}
