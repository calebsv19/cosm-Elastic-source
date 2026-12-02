#include "connected_mechanics_sim/mechanics/mechanics_coupling.h"
#include "connected_mechanics_sim/viewport/viewport.h"
#include "connected_mechanics_sim/workspace/workspace.h"

#include "connected_mechanics_sim/render/world2d_view.h"
#include <float.h>
#include <math.h>

/* The normal mechanics pane is a non-rotating XY plane.  These values match
 * the prior front-on core_viewport3d comparison camera, while the shared 2D
 * state is now authoritative for its pan and zoom. */
static const double mechanics_center_x = 0.0;
static const double mechanics_center_y = 1.1;
static const double mechanics_default_zoom = 140.0;
static const double mechanics_min_zoom = 12.0;
static const double mechanics_max_zoom = 240.0;

static bool finite_positive(double value) {
    return isfinite(value) && value > 0.0;
}

static bool sync_front_camera(ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsViewportState *viewport;
    CoreViewport3DState next;
    double device_scale;

    if (context == NULL || !context->viewport.initialized ||
        context->viewport.inspection_3d_active) {
        return false;
    }
    viewport = &context->viewport;
    device_scale = viewport->device_scale;
    if (!finite_positive(device_scale) ||
        core_viewport2d_validate(&viewport->mechanics_2d).code != CORE_OK) {
        return false;
    }
    next = viewport->camera;
    next.target = (CoreViewport3DVec3d){
        -((double)viewport->mechanics_2d.pan_x /
          (double)viewport->mechanics_2d.zoom),
        ((double)viewport->mechanics_2d.pan_y /
          (double)viewport->mechanics_2d.zoom),
        0.0
    };
    next.orientation = (CoreViewport3DOrientation){
        1.5707963267948966, 1.5707963267948966
    };
    next.scale_px_per_world_unit =
        (double)viewport->mechanics_2d.zoom / device_scale;
    next.min_scale_px_per_world_unit =
        (double)viewport->mechanics_2d.min_zoom / device_scale;
    next.max_scale_px_per_world_unit =
        (double)viewport->mechanics_2d.max_zoom / device_scale;
    if (core_viewport3d_state_validate(&next).code != CORE_OK) {
        return false;
    }
    viewport->camera = next;
    viewport->projection_revision += 1u;
    return true;
}

static bool center_on_mechanics_origin(ConnectedMechanicsAppContext *context) {
    CoreViewport2D *viewport;
    if (context == NULL) return false;
    viewport = &context->viewport.mechanics_2d;
    viewport->pan_x = (float)(-mechanics_center_x * (double)viewport->zoom);
    viewport->pan_y = (float)(mechanics_center_y * (double)viewport->zoom);
    return sync_front_camera(context);
}

bool connected_mechanics_sim_viewport_2d_initialize(
    ConnectedMechanicsAppContext *context) {
    CoreViewport2D *viewport;
    if (context == NULL) return false;
    viewport = &context->viewport.mechanics_2d;
    if (core_viewport2d_init(viewport).code != CORE_OK) return false;
    viewport->min_zoom = (float)mechanics_min_zoom;
    viewport->max_zoom = (float)mechanics_max_zoom;
    viewport->zoom = (float)mechanics_default_zoom;
    context->viewport.mechanics_2d_reset = *viewport;
    return true;
}

bool connected_mechanics_sim_viewport_2d_pan(
    ConnectedMechanicsAppContext *context,
    double screen_dx,
    double screen_dy) {
    if (context == NULL || !isfinite(screen_dx) || !isfinite(screen_dy) ||
        screen_dx < -FLT_MAX || screen_dx > FLT_MAX ||
        screen_dy < -FLT_MAX || screen_dy > FLT_MAX ||
        core_viewport2d_pan_by(&context->viewport.mechanics_2d,
                               (float)screen_dx,
                               (float)screen_dy).code != CORE_OK) {
        return false;
    }
    return sync_front_camera(context);
}

bool connected_mechanics_sim_viewport_2d_zoom_at(
    ConnectedMechanicsAppContext *context,
    double screen_x,
    double screen_y,
    double factor) {
    const CorePaneLeafRect *center;
    double center_x;
    double center_y;
    if (context == NULL || !isfinite(screen_x) || !isfinite(screen_y) ||
        !isfinite(factor) || factor <= 0.0 || factor > FLT_MAX) {
        return false;
    }
    center = connected_mechanics_sim_workspace_pane(
        context, CONNECTED_MECHANICS_PANE_CENTER);
    if (center == NULL) return false;
    center_x = center->rect.x + center->rect.width * 0.5;
    center_y = center->rect.y + center->rect.height * 0.52;
    if (core_viewport2d_zoom_at_screen_anchor(
            &context->viewport.mechanics_2d,
            (float)(screen_x - center_x),
            (float)(screen_y - center_y),
            (float)factor).code != CORE_OK) {
        return false;
    }
    return sync_front_camera(context);
}

bool connected_mechanics_sim_viewport_2d_fit(
    ConnectedMechanicsAppContext *context,
    double viewport_width,
    double viewport_height) {
    double content_width;
    double content_height;
    if (context == NULL || !finite_positive(viewport_width) ||
        !finite_positive(viewport_height)) {
        return false;
    }
    double min_x = INFINITY, min_y = INFINITY, max_x = -INFINITY, max_y = -INFINITY;
    size_t i;
    if(context->world2d_owner){
        if(!cms_world2d_view_bounds(context->world2d_owner,&min_x,&min_y,&max_x,&max_y))return false;
    } else if (context->scalable_cloth_active) {
        for (i = 0; i < context->scalable_cloth_world.point_count; ++i) {
            double x = context->scalable_cloth_world.points[i].x_m, y = context->scalable_cloth_world.points[i].y_m;
            min_x = fmin(min_x, x); max_x = fmax(max_x, x); min_y = fmin(min_y, y); max_y = fmax(max_y, y);
        }
    } else if (context->rigid_published && !connected_mechanics_sim_coupling_active(context)) {
        for (i = 0; i < context->rigid_world.body_count; ++i) {
            const CoreRigid2DBody *body = &context->rigid_world_state.bodies[i];
            double radius = body->shape.kind == CORE_COLLISION2D_SHAPE_CIRCLE ? body->shape.data.circle.radius :
                hypot(body->shape.data.box.half_width, body->shape.data.box.half_height);
            min_x = fmin(min_x, body->position_m.x - radius); max_x = fmax(max_x, body->position_m.x + radius);
            min_y = fmin(min_y, body->position_m.y - radius); max_y = fmax(max_y, body->position_m.y + radius);
        }
    } else if (context->dynamic_published) {
        for (i = 0; i < context->dynamic_world.particle_count; ++i) {
            double x = context->dynamic_world_state.particles[i].position_x_m;
            double y = context->dynamic_world_state.particles[i].position_y_m;
            min_x = fmin(min_x, x); max_x = fmax(max_x, x); min_y = fmin(min_y, y); max_y = fmax(max_y, y);
            /* Keep the reset configuration visible after framing a deformed state. */
            x=context->dynamic_world.particles[i].authored_x_m;y=context->dynamic_world.particles[i].authored_y_m;
            min_x=fmin(min_x,x);max_x=fmax(max_x,x);min_y=fmin(min_y,y);max_y=fmax(max_y,y);
        }
        for(i=0;i<context->dynamic_world.static_collider_count;++i) {
            const ConnectedMechanicsDynamicStaticCollider *c=&context->dynamic_world.static_colliders[i];
            double rx=c->kind==CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CIRCLE ? c->radius_m : c->half_width_m;
            double ry=c->kind==CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CIRCLE ? c->radius_m : c->half_height_m;
            min_x=fmin(min_x,c->center_x_m-rx);max_x=fmax(max_x,c->center_x_m+rx);
            min_y=fmin(min_y,c->center_y_m-ry);max_y=fmax(max_y,c->center_y_m+ry);
        }
    }
    if(connected_mechanics_sim_coupling_active(context))for(i=0;i<context->rigid_world.body_count;++i) {
        const CoreRigid2DBody *b=&context->rigid_world_state.bodies[i];
        double radius=b->shape.kind==CORE_COLLISION2D_SHAPE_CIRCLE ? b->shape.data.circle.radius : hypot(b->shape.data.box.half_width,b->shape.data.box.half_height);
        min_x=fmin(min_x,b->position_m.x-radius);max_x=fmax(max_x,b->position_m.x+radius);
        min_y=fmin(min_y,b->position_m.y-radius);max_y=fmax(max_y,b->position_m.y+radius);
        const ConnectedMechanicsRigidBodyDefinition *source=&context->rigid_world.bodies[i];
        min_x=fmin(min_x,source->position_x_m-radius);max_x=fmax(max_x,source->position_x_m+radius);
        min_y=fmin(min_y,source->position_y_m-radius);max_y=fmax(max_y,source->position_y_m+radius);
    }
    bool actual_bounds = isfinite(min_x) && isfinite(max_x) && isfinite(min_y) && isfinite(max_y);
    content_width = actual_bounds ? fmax(0.4, max_x - min_x + 0.25) : (context->mechanics_published ? 10.0 : 9.0);
    content_height = actual_bounds ? fmax(0.4, max_y - min_y + 0.25) : (context->mechanics_published ? 5.0 : 4.0);
    if (core_viewport2d_reset_to_fit(&context->viewport.mechanics_2d,
            (float)(viewport_width * 0.78),
            (float)(viewport_height * 0.72),
            (float)content_width, (float)content_height).code != CORE_OK) return false;
    if (!actual_bounds) return center_on_mechanics_origin(context);
    context->viewport.mechanics_2d.pan_x = (float)(-0.5 * (min_x + max_x) * context->viewport.mechanics_2d.zoom);
    context->viewport.mechanics_2d.pan_y = (float)(0.5 * (min_y + max_y) * context->viewport.mechanics_2d.zoom);
    return sync_front_camera(context);
}

bool connected_mechanics_sim_viewport_2d_reset(
    ConnectedMechanicsAppContext *context) {
    if (context == NULL) return false;
    context->viewport.mechanics_2d = context->viewport.mechanics_2d_reset;
    return center_on_mechanics_origin(context);
}

bool connected_mechanics_sim_viewport_2d_activate(
    ConnectedMechanicsAppContext *context) {
    if (context == NULL) return false;
    return sync_front_camera(context);
}

bool connected_mechanics_sim_viewport_2d_rebase_device_scale(
    ConnectedMechanicsAppContext *context,
    double previous_device_scale) {
    CoreViewport2D *viewport;
    double factor;
    if (context == NULL || !finite_positive(previous_device_scale) ||
        !finite_positive(context->viewport.device_scale)) {
        return false;
    }
    viewport = &context->viewport.mechanics_2d;
    factor = context->viewport.device_scale / previous_device_scale;
    if (!isfinite(factor) || factor > FLT_MAX) return false;
    viewport->pan_x = (float)((double)viewport->pan_x * factor);
    viewport->pan_y = (float)((double)viewport->pan_y * factor);
    viewport->zoom = (float)((double)viewport->zoom * factor);
    viewport->min_zoom = (float)((double)viewport->min_zoom * factor);
    viewport->max_zoom = (float)((double)viewport->max_zoom * factor);
    context->viewport.mechanics_2d_reset.pan_x =
        (float)((double)context->viewport.mechanics_2d_reset.pan_x * factor);
    context->viewport.mechanics_2d_reset.pan_y =
        (float)((double)context->viewport.mechanics_2d_reset.pan_y * factor);
    context->viewport.mechanics_2d_reset.zoom =
        (float)((double)context->viewport.mechanics_2d_reset.zoom * factor);
    context->viewport.mechanics_2d_reset.min_zoom =
        (float)((double)context->viewport.mechanics_2d_reset.min_zoom * factor);
    context->viewport.mechanics_2d_reset.max_zoom =
        (float)((double)context->viewport.mechanics_2d_reset.max_zoom * factor);
    if (core_viewport2d_validate(viewport).code != CORE_OK) return false;
    if (core_viewport2d_validate(&context->viewport.mechanics_2d_reset).code != CORE_OK) {
        return false;
    }
    if (context->viewport.inspection_3d_active) return true;
    return sync_front_camera(context);
}
