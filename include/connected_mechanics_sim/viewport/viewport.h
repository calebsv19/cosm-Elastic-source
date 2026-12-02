#ifndef CONNECTED_MECHANICS_SIM_VIEWPORT_H
#define CONNECTED_MECHANICS_SIM_VIEWPORT_H

#include "connected_mechanics_sim/app/app_context.h"

bool connected_mechanics_sim_viewport_initialize(
    ConnectedMechanicsAppContext *context);
void connected_mechanics_sim_viewport_shutdown(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_viewport_orbit(
    ConnectedMechanicsAppContext *context,
    double azimuth_delta,
    double elevation_delta);
bool connected_mechanics_sim_viewport_pan(
    ConnectedMechanicsAppContext *context,
    double screen_dx,
    double screen_dy);
bool connected_mechanics_sim_viewport_zoom(
    ConnectedMechanicsAppContext *context,
    double factor);
bool connected_mechanics_sim_viewport_zoom_at(
    ConnectedMechanicsAppContext *context,
    double screen_x,
    double screen_y,
    double factor);
bool connected_mechanics_sim_viewport_fit(
    ConnectedMechanicsAppContext *context,
    double viewport_width,
    double viewport_height);
bool connected_mechanics_sim_viewport_reset(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_viewport_toggle_3d(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_viewport_set_device_scale(
    ConnectedMechanicsAppContext *context,
    double device_scale);
bool connected_mechanics_sim_viewport_begin_navigation(
    ConnectedMechanicsAppContext *context,
    double screen_x,
    double screen_y,
    bool orbit);
bool connected_mechanics_sim_viewport_update_navigation(
    ConnectedMechanicsAppContext *context,
    double screen_x,
    double screen_y);
void connected_mechanics_sim_viewport_end_navigation(
    ConnectedMechanicsAppContext *context);

/* Local bridge helpers. core_viewport2d owns its pure transform state; this
 * app owns the fixed mechanics-plane/world conversion and render adapter. */
bool connected_mechanics_sim_viewport_2d_initialize(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_viewport_2d_pan(
    ConnectedMechanicsAppContext *context,
    double screen_dx,
    double screen_dy);
bool connected_mechanics_sim_viewport_2d_zoom_at(
    ConnectedMechanicsAppContext *context,
    double screen_x,
    double screen_y,
    double factor);
bool connected_mechanics_sim_viewport_2d_fit(
    ConnectedMechanicsAppContext *context,
    double viewport_width,
    double viewport_height);
bool connected_mechanics_sim_viewport_2d_reset(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_viewport_2d_activate(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_viewport_2d_rebase_device_scale(
    ConnectedMechanicsAppContext *context,
    double previous_device_scale);
bool connected_mechanics_sim_viewport_project(
    const CoreViewport3DState *camera,
    CoreViewport3DVec3d point,
    double center_x,
    double center_y,
    double *out_x,
    double *out_y,
    double *out_depth);
bool connected_mechanics_sim_viewport_pick(
    ConnectedMechanicsAppContext *context,
    const CorePaneLeafRect *center_pane,
    double screen_x,
    double screen_y,
    bool select);

#endif
