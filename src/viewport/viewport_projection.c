#include "connected_mechanics_sim/viewport/viewport.h"

#include <math.h>

static double dot(CoreViewport3DVec3d a, CoreViewport3DVec3d b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

bool connected_mechanics_sim_viewport_project(
    const CoreViewport3DState *camera,
    CoreViewport3DVec3d point,
    double center_x,
    double center_y,
    double *out_x,
    double *out_y,
    double *out_depth) {
    CoreViewport3DBasis basis;
    CoreViewport3DVec3d relative;
    if (camera == NULL || out_x == NULL || out_y == NULL || out_depth == NULL ||
        core_viewport3d_build_basis(&camera->orientation, &basis).code != CORE_OK) {
        return false;
    }
    relative.x = point.x - camera->target.x;
    relative.y = point.y - camera->target.y;
    relative.z = point.z - camera->target.z;
    *out_x = center_x + dot(relative, basis.right) * camera->scale_px_per_world_unit;
    *out_y = center_y + dot(relative, basis.screen_down) * camera->scale_px_per_world_unit;
    *out_depth = dot(relative, basis.forward);
    return isfinite(*out_x) && isfinite(*out_y) && isfinite(*out_depth);
}
