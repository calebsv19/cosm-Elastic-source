#include "connected_mechanics_sim/live3d/live3d.h"
#include "connected_mechanics_sim/viewport/viewport.h"

#include "connected_mechanics_sim/workspace/workspace_property_editor.h"

#include <math.h>
#include <string.h>

static bool apply_command(
    ConnectedMechanicsViewportState *viewport,
    CoreViewport3DCommand command) {
    CoreViewport3DState next;
    CoreResult result = core_viewport3d_apply(
        &viewport->inspection_camera, &command, &next);
    if (result.code != CORE_OK) {
        return false;
    }
    viewport->inspection_camera = next;
    viewport->camera = next;
    viewport->projection_revision += 1u;
    return true;
}

bool connected_mechanics_sim_viewport_initialize(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsViewportState *viewport;
    CoreResult result;
    if (context == NULL) {
        return false;
    }
    viewport = &context->viewport;
    memset(viewport, 0, sizeof(*viewport));
    result = core_viewport3d_state_init(
        &viewport->camera,
        /* M2 begins as a planar spring-and-weight assembly, so default front-on. */
        (CoreViewport3DVec3d){0.0, 1.1, 0.0},
        (CoreViewport3DOrientation){1.5707963267948966, 1.5707963267948966},
        140.0,
        12.0,
        240.0);
    if (result.code != CORE_OK) {
        return false;
    }
    viewport->inspection_camera = viewport->camera;
    viewport->inspection_camera.orientation =
        (CoreViewport3DOrientation){0.72, 0.52};
    viewport->reset_camera = viewport->inspection_camera;
    viewport->nodes[0] = (CoreViewport3DVec3d){-4.0, 0.0, 0.0};
    viewport->nodes[1] = (CoreViewport3DVec3d){-2.0, 1.2, 0.0};
    viewport->nodes[2] = (CoreViewport3DVec3d){0.0, 1.65, 0.0};
    viewport->nodes[3] = (CoreViewport3DVec3d){2.0, 1.2, 0.0};
    viewport->nodes[4] = (CoreViewport3DVec3d){4.0, 0.0, 0.0};
    viewport->members[0] = (ConnectedMechanicsReferenceMember){0u, 1u};
    viewport->members[1] = (ConnectedMechanicsReferenceMember){1u, 2u};
    viewport->members[2] = (ConnectedMechanicsReferenceMember){2u, 3u};
    viewport->members[3] = (ConnectedMechanicsReferenceMember){3u, 4u};
    viewport->members[4] = (ConnectedMechanicsReferenceMember){0u, 2u};
    viewport->members[5] = (ConnectedMechanicsReferenceMember){2u, 4u};
    viewport->members[6] = (ConnectedMechanicsReferenceMember){1u, 3u};
    result = core_screen_pick_index_init(
        &viewport->pick_index,
        core_screen_pick_config_default());
    if (result.code != CORE_OK) {
        return false;
    }
    viewport->outline_palette = kit_viewport3d_outline_palette_default();
    viewport->device_scale = 1.0;
    viewport->initialized = true;
    if (!connected_mechanics_sim_viewport_2d_initialize(context) ||
        !connected_mechanics_sim_viewport_2d_reset(context)) {
        connected_mechanics_sim_viewport_shutdown(context);
        return false;
    }
    return true;
}

void connected_mechanics_sim_viewport_shutdown(
    ConnectedMechanicsAppContext *context) {
    if (context == NULL || !context->viewport.initialized) {
        return;
    }
    core_screen_pick_index_destroy(&context->viewport.pick_index);
    memset(&context->viewport, 0, sizeof(context->viewport));
}

bool connected_mechanics_sim_viewport_orbit(
    ConnectedMechanicsAppContext *context,
    double azimuth_delta,
    double elevation_delta) {
    CoreViewport3DCommand command;
    if (context == NULL || !context->viewport.initialized) {
        return false;
    }
    if (!context->viewport.inspection_3d_active) {
        return false;
    }
    memset(&command, 0, sizeof(command));
    command.kind = CORE_VIEWPORT3D_COMMAND_ORBIT;
    command.value.orbit.azimuth_delta_rad = azimuth_delta;
    command.value.orbit.elevation_delta_rad = elevation_delta;
    return apply_command(&context->viewport, command);
}

bool connected_mechanics_sim_viewport_pan(
    ConnectedMechanicsAppContext *context,
    double screen_dx,
    double screen_dy) {
    CoreViewport3DCommand command;
    if (context == NULL || !context->viewport.initialized) {
        return false;
    }
    if (!context->viewport.inspection_3d_active) {
        return connected_mechanics_sim_viewport_2d_pan(
            context, screen_dx, screen_dy);
    }
    memset(&command, 0, sizeof(command));
    command.kind = CORE_VIEWPORT3D_COMMAND_PAN;
    command.value.pan.screen_dx = screen_dx;
    command.value.pan.screen_dy = screen_dy;
    return apply_command(&context->viewport, command);
}

bool connected_mechanics_sim_viewport_zoom(
    ConnectedMechanicsAppContext *context,
    double factor) {
    CoreViewport3DCommand command;
    if (context == NULL || !context->viewport.initialized) {
        return false;
    }
    if (!context->viewport.inspection_3d_active) {
        return false;
    }
    memset(&command, 0, sizeof(command));
    command.kind = CORE_VIEWPORT3D_COMMAND_ZOOM;
    command.value.zoom.factor = factor;
    return apply_command(&context->viewport, command);
}

bool connected_mechanics_sim_viewport_zoom_at(
    ConnectedMechanicsAppContext *context,
    double screen_x,
    double screen_y,
    double factor) {
    if (context == NULL || !context->viewport.initialized ||
        !isfinite(screen_x) || !isfinite(screen_y)) {
        return false;
    }
    if (!context->viewport.inspection_3d_active) {
        return connected_mechanics_sim_viewport_2d_zoom_at(
            context, screen_x, screen_y, factor);
    }
    return connected_mechanics_sim_viewport_zoom(context, factor);
}

bool connected_mechanics_sim_viewport_fit(
    ConnectedMechanicsAppContext *context,
    double viewport_width,
    double viewport_height) {
    CoreViewport3DFitRequest request;
    CoreViewport3DCommand command;
    double scale;
    if (context == NULL || !context->viewport.initialized) {
        return false;
    }
    if (!context->viewport.inspection_3d_active) {
        return connected_mechanics_sim_viewport_2d_fit(
            context, viewport_width, viewport_height);
    }
    if(context->live3d){CmsLive3dView live;cms_live3d_view(context->live3d,&live);(void)core_viewport3d_state_init(&context->viewport.inspection_camera,(CoreViewport3DVec3d){0,live.params.cloth_only?0:.5,live.params.cloth_only?.17:.32},(CoreViewport3DOrientation){.7,2.441592653589793},live.params.cloth_only?900:400,20,10000);context->viewport.camera=context->viewport.inspection_camera;return true;}
    if(context->cloth3d_active) {
        CmsVec3 lo=context->cloth3d_world.position[0],hi=lo;
        for(unsigned i=1;i<context->cloth3d_world.point_count;i++){CmsVec3 v=context->cloth3d_world.position[i];lo.x=fmin(lo.x,v.x);lo.y=fmin(lo.y,v.y);lo.z=fmin(lo.z,v.z);hi.x=fmax(hi.x,v.x);hi.y=fmax(hi.y,v.y);hi.z=fmax(hi.z,v.z);}
        double extent=fmax(.1,cms_c3_length(cms_c3_sub(hi,lo)));
        request=(CoreViewport3DFitRequest){viewport_width/context->viewport.device_scale,viewport_height/context->viewport.device_scale,extent,extent,.78,12,5000};
        if(core_viewport3d_resolve_fit_scale(&request,&scale).code!=CORE_OK)return false;
        memset(&command,0,sizeof(command));command.kind=CORE_VIEWPORT3D_COMMAND_FRAME;
        command.value.frame.target=(CoreViewport3DVec3d){(lo.x+hi.x)*.5,(lo.y+hi.y)*.5,(lo.z+hi.z)*.5};
        command.value.frame.scale_px_per_world_unit=scale;return apply_command(&context->viewport,command);
    }
    request = (CoreViewport3DFitRequest){
        viewport_width,
        viewport_height,
        context->dynamic_published ? 3.0 : (context->mechanics_published ? 10.0 : 9.0),
        context->dynamic_published ? 3.2 : (context->mechanics_published ? 5.0 : 4.0),
        0.78,
        context->viewport.inspection_camera.min_scale_px_per_world_unit,
        context->viewport.inspection_camera.max_scale_px_per_world_unit
    };
    if (core_viewport3d_resolve_fit_scale(&request, &scale).code != CORE_OK) {
        return false;
    }
    memset(&command, 0, sizeof(command));
    command.kind = CORE_VIEWPORT3D_COMMAND_FRAME;
    command.value.frame.target = context->dynamic_published
        ? (CoreViewport3DVec3d){0.0, 1.1, 0.0}
        : context->mechanics_published
        ? (CoreViewport3DVec3d){2.0, 0.0, 0.0}
        : (CoreViewport3DVec3d){0.0, 0.5, 0.0};
    command.value.frame.scale_px_per_world_unit = scale;
    return apply_command(&context->viewport, command);
}

bool connected_mechanics_sim_viewport_reset(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsViewportState *viewport;
    if (context == NULL || !context->viewport.initialized) {
        return false;
    }
    viewport = &context->viewport;
    if (!viewport->inspection_3d_active) {
        return connected_mechanics_sim_viewport_2d_reset(context);
    }
    viewport->inspection_camera = viewport->reset_camera;
    viewport->camera = viewport->inspection_camera;
    viewport->projection_revision += 1u;
    return true;
}

bool connected_mechanics_sim_viewport_toggle_3d(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsViewportState *viewport;
    if (context == NULL || !context->viewport.initialized) {
        return false;
    }
    viewport = &context->viewport;
    if(context->cloth3d_active)return false;
    if (viewport->inspection_3d_active) {
        viewport->inspection_3d_active = false;
        if (!connected_mechanics_sim_viewport_2d_activate(context)) return false;
    } else {
        viewport->camera = viewport->inspection_camera;
        viewport->inspection_3d_active = true;
    }
    (void)connected_mechanics_sim_workspace_clear_spring_property_interaction(context);
    viewport->projection_revision += 1u;
    return true;
}

bool connected_mechanics_sim_viewport_set_device_scale(
    ConnectedMechanicsAppContext *context,
    double device_scale) {
    if (context == NULL || !context->viewport.initialized ||
        !isfinite(device_scale) || device_scale < 1.0 || device_scale > 4.0) {
        return false;
    }
    {
        double previous_device_scale = context->viewport.device_scale;
        context->viewport.device_scale = device_scale;
        if (!connected_mechanics_sim_viewport_2d_rebase_device_scale(
                context, previous_device_scale)) {
            context->viewport.device_scale = previous_device_scale;
            return false;
        }
    }
    context->viewport.projection_revision += 1u;
    return true;
}
