#include "connected_mechanics_sim/workspace/workspace_property_editor.h"

#include "connected_mechanics_sim/app/app_context.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/workspace/workspace.h"

#include <math.h>
#include <stdio.h>

#define CONNECTED_MECHANICS_SPRING_REST_MIN_M 0.10
#define CONNECTED_MECHANICS_SPRING_REST_MAX_M 2.00
#define CONNECTED_MECHANICS_SPRING_STIFFNESS_MIN_N_PER_M 5.0
#define CONNECTED_MECHANICS_SPRING_STIFFNESS_MAX_N_PER_M 100.0
#define CONNECTED_MECHANICS_SPRING_DAMPING_MIN_N_S_PER_M 0.0
#define CONNECTED_MECHANICS_SPRING_DAMPING_MAX_N_S_PER_M 10.0

static bool property_range(
    ConnectedMechanicsSpringProperty property,
    double *out_minimum,
    double *out_maximum,
    double *out_step) {
    if (out_minimum == NULL || out_maximum == NULL || out_step == NULL) return false;
    switch (property) {
        case CONNECTED_MECHANICS_SPRING_PROPERTY_REST_LENGTH:
            *out_minimum = CONNECTED_MECHANICS_SPRING_REST_MIN_M;
            *out_maximum = CONNECTED_MECHANICS_SPRING_REST_MAX_M;
            *out_step = 0.01;
            return true;
        case CONNECTED_MECHANICS_SPRING_PROPERTY_STIFFNESS:
            *out_minimum = CONNECTED_MECHANICS_SPRING_STIFFNESS_MIN_N_PER_M;
            *out_maximum = CONNECTED_MECHANICS_SPRING_STIFFNESS_MAX_N_PER_M;
            *out_step = 0.5;
            return true;
        case CONNECTED_MECHANICS_SPRING_PROPERTY_DAMPING:
            *out_minimum = CONNECTED_MECHANICS_SPRING_DAMPING_MIN_N_S_PER_M;
            *out_maximum = CONNECTED_MECHANICS_SPRING_DAMPING_MAX_N_S_PER_M;
            *out_step = 0.1;
            return true;
        default:
            return false;
    }
}

static bool connector_value(
    const ConnectedMechanicsSpringDamper *connector,
    ConnectedMechanicsSpringProperty property,
    double *out_value) {
    if (connector == NULL || out_value == NULL) return false;
    switch (property) {
        case CONNECTED_MECHANICS_SPRING_PROPERTY_REST_LENGTH:
            *out_value = connector->rest_length_m;
            return true;
        case CONNECTED_MECHANICS_SPRING_PROPERTY_STIFFNESS:
            *out_value = connector->stiffness_n_per_m;
            return true;
        case CONNECTED_MECHANICS_SPRING_PROPERTY_DAMPING:
            *out_value = connector->damping_n_s_per_m;
            return true;
        default:
            return false;
    }
}

static bool set_connector_value(
    ConnectedMechanicsSpringDamper *connector,
    ConnectedMechanicsSpringProperty property,
    double value) {
    if (connector == NULL || !isfinite(value)) return false;
    switch (property) {
        case CONNECTED_MECHANICS_SPRING_PROPERTY_REST_LENGTH:
            connector->rest_length_m = value;
            return true;
        case CONNECTED_MECHANICS_SPRING_PROPERTY_STIFFNESS:
            connector->stiffness_n_per_m = value;
            return true;
        case CONNECTED_MECHANICS_SPRING_PROPERTY_DAMPING:
            connector->damping_n_s_per_m = value;
            return true;
        default:
            return false;
    }
}

static bool selected_draft_connector(
    const ConnectedMechanicsAppContext *context,
    const ConnectedMechanicsSpringDamper **out_connector) {
    uint32_t index;
    if (context == NULL || out_connector == NULL || !context->workspace.initialized ||
        !context->dynamic_published || !context->dynamic_edit_mode ||
        !context->sim_loop.paused || context->viewport.inspection_3d_active) return false;
    index = context->workspace.dynamic_selected_connector_index;
    if (index >= context->dynamic_draft_assembly.connector_count) return false;
    *out_connector = &context->dynamic_draft_assembly.connectors[index];
    return true;
}

const char *connected_mechanics_sim_workspace_spring_property_label(
    ConnectedMechanicsSpringProperty property) {
    switch (property) {
        case CONNECTED_MECHANICS_SPRING_PROPERTY_REST_LENGTH: return "Rest length";
        case CONNECTED_MECHANICS_SPRING_PROPERTY_STIFFNESS: return "Stiffness";
        case CONNECTED_MECHANICS_SPRING_PROPERTY_DAMPING: return "Damping";
        default: return "Spring property";
    }
}

bool connected_mechanics_sim_workspace_spring_property_candidate(
    const CorePaneLeafRect *pane,
    ConnectedMechanicsSpringProperty property,
    ConnectedMechanicsSpringPropertyCandidate *out_candidate) {
    if (pane == NULL || out_candidate == NULL ||
        property < CONNECTED_MECHANICS_SPRING_PROPERTY_REST_LENGTH ||
        property >= CONNECTED_MECHANICS_SPRING_PROPERTY_COUNT ||
        pane->id != CONNECTED_MECHANICS_PANE_RIGHT || pane->rect.width < 44.0f) return false;
    out_candidate->property = property;
    out_candidate->bounds.x = pane->rect.x + 18.0f;
    out_candidate->bounds.y = pane->rect.y + 298.0f + (float)property * 56.0f;
    out_candidate->bounds.width = pane->rect.width - 36.0f;
    out_candidate->bounds.height = 18.0f;
    return out_candidate->bounds.width > 0.0f;
}

bool connected_mechanics_sim_workspace_spring_property_candidate_at(
    const ConnectedMechanicsAppContext *context,
    float x,
    float y,
    ConnectedMechanicsSpringPropertyCandidate *out_candidate) {
    const CorePaneLeafRect *pane;
    const ConnectedMechanicsSpringDamper *connector;
    ConnectedMechanicsSpringProperty property;
    if (out_candidate == NULL || !selected_draft_connector(context, &connector) ||
        !isfinite(x) || !isfinite(y)) return false;
    (void)connector;
    pane = connected_mechanics_sim_workspace_pane(context, CONNECTED_MECHANICS_PANE_RIGHT);
    if (pane == NULL) return false;
    for (property = CONNECTED_MECHANICS_SPRING_PROPERTY_REST_LENGTH;
         property < CONNECTED_MECHANICS_SPRING_PROPERTY_COUNT;
         property = (ConnectedMechanicsSpringProperty)(property + 1)) {
        ConnectedMechanicsSpringPropertyCandidate candidate;
        if (!connected_mechanics_sim_workspace_spring_property_candidate(pane, property, &candidate)) return false;
        if (kit_ui_point_in_rect(candidate.bounds, x, y)) {
            *out_candidate = candidate;
            return true;
        }
    }
    return false;
}

bool connected_mechanics_sim_workspace_spring_property_value_01(
    const ConnectedMechanicsDynamicAssembly *assembly,
    uint32_t connector_index,
    ConnectedMechanicsSpringProperty property,
    float *out_value_01) {
    double minimum;
    double maximum;
    double step;
    double value;
    if (assembly == NULL || out_value_01 == NULL || connector_index >= assembly->connector_count ||
        !property_range(property, &minimum, &maximum, &step) ||
        !connector_value(&assembly->connectors[connector_index], property, &value)) return false;
    (void)step;
    value = (value - minimum) / (maximum - minimum);
    if (value < 0.0) value = 0.0;
    if (value > 1.0) value = 1.0;
    *out_value_01 = (float)value;
    return true;
}

bool connected_mechanics_sim_workspace_set_spring_property_hover(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsSpringProperty property) {
    if (context == NULL || context->workspace.dynamic_hovered_spring_property == property) return false;
    context->workspace.dynamic_hovered_spring_property = property;
    return true;
}

bool connected_mechanics_sim_workspace_clear_spring_property_interaction(
    ConnectedMechanicsAppContext *context) {
    bool changed;
    if (context == NULL) return false;
    changed = context->workspace.dynamic_hovered_spring_property != CONNECTED_MECHANICS_SPRING_PROPERTY_NONE ||
        context->workspace.dynamic_dragged_spring_property != CONNECTED_MECHANICS_SPRING_PROPERTY_NONE;
    context->workspace.dynamic_hovered_spring_property = CONNECTED_MECHANICS_SPRING_PROPERTY_NONE;
    context->workspace.dynamic_dragged_spring_property = CONNECTED_MECHANICS_SPRING_PROPERTY_NONE;
    return changed;
}

static bool apply_slider_value(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsSpringPropertyCandidate candidate,
    float x) {
    ConnectedMechanicsDynamicAssembly draft;
    ConnectedMechanicsDynamicRuntime runtime;
    ConnectedMechanicsSpringDamper *connector;
    KitUiInputState input;
    KitUiSliderResult result;
    double minimum;
    double maximum;
    double step;
    double value;
    float current_value_01;
    uint32_t index;
    const ConnectedMechanicsSpringDamper *selected_connector;
    if (context == NULL || !selected_draft_connector(context, &selected_connector) ||
        !property_range(candidate.property, &minimum, &maximum, &step)) return false;
    (void)selected_connector;
    index = context->workspace.dynamic_selected_connector_index;
    if (!connected_mechanics_sim_workspace_spring_property_value_01(
            &context->dynamic_draft_assembly, index, candidate.property, &current_value_01)) return false;
    input = (KitUiInputState){0};
    input.mouse_x = x;
    input.mouse_y = candidate.bounds.y + candidate.bounds.height * 0.5f;
    input.mouse_down = 1;
    result = kit_ui_eval_slider(candidate.bounds, &input, 1, current_value_01);
    if (!result.changed) return true;
    value = minimum + (maximum - minimum) * result.value_01;
    value = round(value / step) * step;
    if (value < minimum) value = minimum;
    if (value > maximum) value = maximum;
    draft = context->dynamic_draft_assembly;
    connector = &draft.connectors[index];
    {
        double old_value;
        if (!connector_value(connector, candidate.property, &old_value) || fabs(old_value - value) < 1e-9) return true;
    }
    if (!set_connector_value(connector, candidate.property, value)) return false;
    (void)snprintf(draft.fixture_id, sizeof(draft.fixture_id), "%s", "authored_custom_v1");
    if (!connected_mechanics_sim_dynamic_assembly_validate(&draft) ||
        !connected_mechanics_sim_dynamic_runtime_reset(&draft, &runtime)) return false;
    context->dynamic_draft_assembly = draft;
    context->dynamic_draft_runtime = runtime;
    context->dynamic_draft_dirty = true;
    return true;
}

bool connected_mechanics_sim_workspace_begin_spring_property_drag(
    ConnectedMechanicsAppContext *context,
    float x,
    float y) {
    ConnectedMechanicsSpringPropertyCandidate candidate;
    if (!connected_mechanics_sim_workspace_spring_property_candidate_at(context, x, y, &candidate)) return false;
    context->workspace.dynamic_dragged_spring_property = candidate.property;
    (void)connected_mechanics_sim_workspace_set_spring_property_hover(context, candidate.property);
    return apply_slider_value(context, candidate, x);
}

bool connected_mechanics_sim_workspace_update_spring_property_drag(
    ConnectedMechanicsAppContext *context,
    float x,
    float y) {
    const CorePaneLeafRect *pane;
    ConnectedMechanicsSpringPropertyCandidate candidate;
    ConnectedMechanicsSpringProperty property;
    if (context == NULL || !isfinite(x) || !isfinite(y)) return false;
    property = context->workspace.dynamic_dragged_spring_property;
    if (property < CONNECTED_MECHANICS_SPRING_PROPERTY_REST_LENGTH ||
        property >= CONNECTED_MECHANICS_SPRING_PROPERTY_COUNT) return false;
    pane = connected_mechanics_sim_workspace_pane(context, CONNECTED_MECHANICS_PANE_RIGHT);
    if (pane == NULL || !connected_mechanics_sim_workspace_spring_property_candidate(pane, property, &candidate)) return false;
    (void)connected_mechanics_sim_workspace_set_spring_property_hover(context, property);
    return apply_slider_value(context, candidate, x);
}

void connected_mechanics_sim_workspace_end_spring_property_drag(
    ConnectedMechanicsAppContext *context) {
    if (context != NULL) {
        context->workspace.dynamic_dragged_spring_property = CONNECTED_MECHANICS_SPRING_PROPERTY_NONE;
    }
}

static bool rigid_rect(const CorePaneLeafRect *pane, float y, KitRenderRect *out) {
    if (pane == NULL || out == NULL || pane->id != CONNECTED_MECHANICS_PANE_RIGHT ||
        pane->rect.width < 44.0f) return false;
    *out = (KitRenderRect){pane->rect.x + 18.0f, pane->rect.y + y, pane->rect.width - 36.0f, 18.0f};
    return out->width > 0.0f;
}

static double rigid_slider_value(KitRenderRect bounds, float x, double minimum, double maximum) {
    double t = ((double)x - (double)bounds.x) / (double)bounds.width;
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;
    return minimum + (maximum - minimum) * t;
}

bool connected_mechanics_sim_workspace_rigid_property_pointer(
    ConnectedMechanicsAppContext *context, float x, float y) {
    const CorePaneLeafRect *pane;
    KitRenderRect bounds;
    ConnectedMechanicsRigidBodyDefinition body;
    ConnectedMechanicsRigidJointDefinition joint;
    uint32_t index;
    if (context == NULL || !context->rigid_edit_mode || !context->sim_loop.paused ||
        !isfinite(x) || !isfinite(y)) return false;
    pane = connected_mechanics_sim_workspace_pane(context, CONNECTED_MECHANICS_PANE_RIGHT);
    if (pane == NULL) return false;
    for (index = 0u; index < context->rigid_draft_world.body_count; ++index) {
        if (rigid_rect(pane, 210.0f + 22.0f * (float)index, &bounds) && kit_ui_point_in_rect(bounds, x, y)) {
            context->workspace.rigid_selected_body_index = index;
            return true;
        }
    }
    index = context->workspace.rigid_selected_body_index;
    if (index < context->rigid_draft_world.body_count) {
        body = context->rigid_draft_world.bodies[index];
        if (rigid_rect(pane, 210.0f + 22.0f * (float)context->rigid_draft_world.body_count + 8.0f, &bounds) &&
            kit_ui_point_in_rect(bounds, x, y)) {
            body.shape = body.shape.kind == CORE_COLLISION2D_SHAPE_CIRCLE ?
                core_collision2d_shape_box(0.12, 0.07) : core_collision2d_shape_circle(0.10);
            return connected_mechanics_sim_workspace_set_rigid_draft_body(context, index, &body);
        }
        if (rigid_rect(pane, 210.0f + 22.0f * (float)context->rigid_draft_world.body_count + 34.0f, &bounds) &&
            kit_ui_point_in_rect(bounds, x, y)) {
            body.mode = body.mode == CONNECTED_MECHANICS_RIGID_BODY_DYNAMIC ? CONNECTED_MECHANICS_RIGID_BODY_STATIC :
                (ConnectedMechanicsRigidBodyMode)(body.mode + 1);
            return connected_mechanics_sim_workspace_set_rigid_draft_body(context, index, &body);
        }
        if (rigid_rect(pane, 210.0f + 22.0f * (float)context->rigid_draft_world.body_count + 64.0f, &bounds) &&
            kit_ui_point_in_rect(bounds, x, y)) {
            body.mass_kg = rigid_slider_value(bounds, x, 0.10, 5.00);
            return connected_mechanics_sim_workspace_set_rigid_draft_body(context, index, &body);
        }
        if (rigid_rect(pane, 210.0f + 22.0f * (float)context->rigid_draft_world.body_count + 94.0f, &bounds) &&
            kit_ui_point_in_rect(bounds, x, y)) {
            body.torque_nm = rigid_slider_value(bounds, x, -2.0, 2.0);
            return connected_mechanics_sim_workspace_set_rigid_draft_body(context, index, &body);
        }
        if (rigid_rect(pane, 210.0f + 22.0f * (float)context->rigid_draft_world.body_count + 124.0f, &bounds) &&
            kit_ui_point_in_rect(bounds, x, y)) {
            body.angle_rad = rigid_slider_value(bounds, x, -3.141592653589793, 3.141592653589793);
            return connected_mechanics_sim_workspace_set_rigid_draft_body(context, index, &body);
        }
    }
    for (index = 0u; index < context->rigid_draft_world.joint_count; ++index) {
        if (rigid_rect(pane, 400.0f + 22.0f * (float)index, &bounds) && kit_ui_point_in_rect(bounds, x, y)) {
            context->workspace.rigid_selected_joint_index = index;
            return true;
        }
    }
    index = context->workspace.rigid_selected_joint_index;
    if (index >= context->rigid_draft_world.joint_count) return false;
    joint = context->rigid_draft_world.joints[index];
    if (joint.kind == CONNECTED_MECHANICS_RIGID_JOINT_HINGE) {
        if (rigid_rect(pane, 430.0f + 22.0f * (float)context->rigid_draft_world.joint_count, &bounds) && kit_ui_point_in_rect(bounds, x, y)) {
            joint.anchor_x_m = rigid_slider_value(bounds, x, -1.5, 1.5);
            return connected_mechanics_sim_workspace_set_rigid_draft_joint(context, index, &joint);
        }
        if (rigid_rect(pane, 460.0f + 22.0f * (float)context->rigid_draft_world.joint_count, &bounds) && kit_ui_point_in_rect(bounds, x, y)) {
            joint.anchor_y_m = rigid_slider_value(bounds, x, -0.5, 2.0);
            return connected_mechanics_sim_workspace_set_rigid_draft_joint(context, index, &joint);
        }
    } else if (joint.kind == CONNECTED_MECHANICS_RIGID_JOINT_ROPE || joint.kind == CONNECTED_MECHANICS_RIGID_JOINT_PULLEY) {
        if (rigid_rect(pane, 430.0f + 22.0f * (float)context->rigid_draft_world.joint_count, &bounds) && kit_ui_point_in_rect(bounds, x, y)) {
            joint.target_length_m = rigid_slider_value(bounds, x, 0.10, 3.00);
            return connected_mechanics_sim_workspace_set_rigid_draft_joint(context, index, &joint);
        }
        if (joint.kind == CONNECTED_MECHANICS_RIGID_JOINT_PULLEY &&
            rigid_rect(pane, 460.0f + 22.0f * (float)context->rigid_draft_world.joint_count, &bounds) && kit_ui_point_in_rect(bounds, x, y)) {
            joint.pulley_radius_m = rigid_slider_value(bounds, x, 0.01, 0.50);
            return connected_mechanics_sim_workspace_set_rigid_draft_joint(context, index, &joint);
        }
    }
    return false;
}
