#include "connected_mechanics_sim/render/render_pipeline.h"
#include "connected_mechanics_sim/viewport/viewport.h"

#include <math.h>
#include <string.h>

static const ConnectedMechanicsExperimentResult *result_for(
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const char *experiment_id) {
    size_t index;
    for (index = 0u; index < snapshot->mechanics_comparison.result_count; ++index) {
        const ConnectedMechanicsExperimentResult *result =
            &snapshot->mechanics_comparison.results[index];
        if (strcmp(result->experiment_id, experiment_id) == 0) return result;
    }
    return NULL;
}

static int node_index_for(
    const ConnectedMechanicsModel *model,
    const char *experiment_id,
    const char *node_id) {
    size_t index;
    int local = 0;
    for (index = 0u; index < model->node_count; ++index) {
        const ConnectedMechanicsNode *node = &model->nodes[index];
        if (strcmp(node->experiment_id, experiment_id) != 0) continue;
        if (strcmp(node->id, node_id) == 0) return local;
        local += 1;
    }
    return -1;
}

static const ConnectedMechanicsNode *node_for(
    const ConnectedMechanicsModel *model,
    const char *experiment_id,
    const char *node_id) {
    size_t index;
    for (index = 0u; index < model->node_count; ++index) {
        const ConnectedMechanicsNode *node = &model->nodes[index];
        if (strcmp(node->experiment_id, experiment_id) == 0 &&
            strcmp(node->id, node_id) == 0) return node;
    }
    return NULL;
}

static int experiment_index_for(
    const ConnectedMechanicsModel *model,
    const char *experiment_id) {
    size_t index;
    for (index = 0u; index < model->experiment_count; ++index) {
        if (strcmp(model->experiments[index].id, experiment_id) == 0) {
            return (int)index;
        }
    }
    return -1;
}

static double experiment_origin_x(
    const ConnectedMechanicsModel *model,
    const char *experiment_id) {
    size_t index;
    double origin = 0.0;
    bool found = false;
    for (index = 0u; index < model->node_count; ++index) {
        const ConnectedMechanicsNode *node = &model->nodes[index];
        if (strcmp(node->experiment_id, experiment_id) != 0) continue;
        if (!found || node->x_m < origin) {
            origin = node->x_m;
            found = true;
        }
    }
    return origin;
}

static double presentation_row_y(
    const ConnectedMechanicsModel *model,
    const char *experiment_id) {
    int experiment_index = experiment_index_for(model, experiment_id);
    return experiment_index / 2 == 0 ? 1.8 : -1.8;
}

static CoreViewport3DVec3d presentation_point(
    const ConnectedMechanicsModel *model,
    const char *experiment_id,
    const ConnectedMechanicsNode *node,
    double displacement_y_m) {
    int experiment_index = experiment_index_for(model, experiment_id);
    int column = experiment_index % 2;
    double origin_x = experiment_origin_x(model, experiment_id);
    /*
     * The authored fixture spaces experiments apart along model X so every
     * static solve remains independent. Presentation deliberately recentres
     * each span, then puts the four specimens into a readable 2-by-2 screen
     * comparison. Displacement remains vertical Y; no solver coordinate is
     * mutated here. The shared 3D viewport can still orbit this planar M1
     * fixture, but the default view must be structurally legible.
     */
    return (CoreViewport3DVec3d){
        (node->x_m - origin_x) + (column == 0 ? -3.0 : 3.0),
        displacement_y_m * 16.0 + presentation_row_y(model, experiment_id),
        0.0
    };
}

static CoreViewport3DVec3d presentation_annotation_point(
    const ConnectedMechanicsModel *model,
    const char *experiment_id,
    const ConnectedMechanicsNode *node,
    double local_y_offset) {
    CoreViewport3DVec3d point = presentation_point(
        model, experiment_id, node, 0.0);
    point.y += local_y_offset;
    return point;
}

static CoreResult push_line(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane,
    CoreViewport3DVec3d a,
    CoreViewport3DVec3d b,
    float thickness,
    KitRenderColor color) {
    double ax, ay, ad, bx, by, bd;
    KitRenderLineCommand command;
    if (!connected_mechanics_sim_viewport_project(
            &snapshot->viewport.camera, a,
            pane->rect.x + pane->rect.width * 0.5,
            pane->rect.y + pane->rect.height * 0.52,
            &ax, &ay, &ad) ||
        !connected_mechanics_sim_viewport_project(
            &snapshot->viewport.camera, b,
            pane->rect.x + pane->rect.width * 0.5,
            pane->rect.y + pane->rect.height * 0.52,
            &bx, &by, &bd)) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "mechanics overlay projection failed"};
    }
    (void)ad;
    (void)bd;
    command = (KitRenderLineCommand){
        {(float)ax, (float)ay}, {(float)bx, (float)by}, thickness, color,
        kit_render_identity_transform()
    };
    return kit_render_push_line(frame, &command);
}

static CoreResult draw_support(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane,
    const ConnectedMechanicsModel *model,
    const ConnectedMechanicsSupport *support) {
    const ConnectedMechanicsNode *node = node_for(
        model, support->experiment_id, support->node_id);
    CoreViewport3DVec3d apex;
    CoreViewport3DVec3d left;
    CoreViewport3DVec3d right;
    CoreResult status;
    if (node == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "mechanics support node is invalid"};
    }
    apex = presentation_annotation_point(
        model, support->experiment_id, node, -0.06);
    left = apex;
    right = apex;
    left.x -= 0.16;
    right.x += 0.16;
    left.y -= 0.20;
    right.y -= 0.20;
    status = push_line(
        frame, snapshot, pane, apex, left, 1.5f,
        (KitRenderColor){174u, 185u, 205u, 255u});
    if (status.code != CORE_OK) return status;
    status = push_line(
        frame, snapshot, pane, apex, right, 1.5f,
        (KitRenderColor){174u, 185u, 205u, 255u});
    if (status.code != CORE_OK) return status;
    return push_line(
        frame, snapshot, pane, left, right, 1.5f,
        (KitRenderColor){174u, 185u, 205u, 255u});
}

static CoreResult draw_load(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane,
    const ConnectedMechanicsModel *model,
    const ConnectedMechanicsPointLoad *load) {
    const ConnectedMechanicsNode *node = node_for(
        model, load->experiment_id, load->node_id);
    CoreViewport3DVec3d top;
    CoreViewport3DVec3d tip;
    CoreViewport3DVec3d arrow_left;
    CoreViewport3DVec3d arrow_right;
    CoreResult status;
    if (node == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "mechanics load node is invalid"};
    }
    top = presentation_annotation_point(model, load->experiment_id, node, 0.52);
    tip = presentation_annotation_point(model, load->experiment_id, node, 0.12);
    arrow_left = tip;
    arrow_right = tip;
    arrow_left.x -= 0.10;
    arrow_right.x += 0.10;
    arrow_left.y += 0.12;
    arrow_right.y += 0.12;
    status = push_line(
        frame, snapshot, pane, top, tip, 2.0f,
        (KitRenderColor){236u, 104u, 99u, 255u});
    if (status.code != CORE_OK) return status;
    status = push_line(
        frame, snapshot, pane, tip, arrow_left, 2.0f,
        (KitRenderColor){236u, 104u, 99u, 255u});
    if (status.code != CORE_OK) return status;
    return push_line(
        frame, snapshot, pane, tip, arrow_right, 2.0f,
        (KitRenderColor){236u, 104u, 99u, 255u});
}

static CoreResult draw_moment_diagram(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane,
    const ConnectedMechanicsModel *model,
    const ConnectedMechanicsExperiment *experiment) {
    const ConnectedMechanicsExperimentResult *result = result_for(
        snapshot, experiment->id);
    const ConnectedMechanicsNode *left = NULL;
    const ConnectedMechanicsNode *right = NULL;
    const ConnectedMechanicsNode *mid = NULL;
    CoreViewport3DVec3d start;
    CoreViewport3DVec3d peak;
    CoreViewport3DVec3d end;
    double maximum_moment = 0.0;
    size_t index;
    CoreResult status;
    if (result == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "mechanics result is invalid"};
    }
    for (index = 0u; index < model->support_count; ++index) {
        const ConnectedMechanicsSupport *support = &model->supports[index];
        const ConnectedMechanicsNode *node;
        if (strcmp(support->experiment_id, experiment->id) != 0) continue;
        node = node_for(model, support->experiment_id, support->node_id);
        if (node == NULL) return (CoreResult){CORE_ERR_INVALID_ARG, "mechanics support node is invalid"};
        if (left == NULL || node->x_m < left->x_m) left = node;
        if (right == NULL || node->x_m > right->x_m) right = node;
    }
    for (index = 0u; index < model->load_count; ++index) {
        const ConnectedMechanicsPointLoad *load = &model->loads[index];
        if (strcmp(load->experiment_id, experiment->id) == 0) {
            mid = node_for(model, load->experiment_id, load->node_id);
            break;
        }
    }
    for (index = 0u; index < result->member_count; ++index) {
        const ConnectedMechanicsMemberResult *member = &result->members[index];
        double candidate = fmax(
            fabs(member->bending_moment_a_nm),
            fabs(member->bending_moment_b_nm));
        if (candidate > maximum_moment) maximum_moment = candidate;
    }
    if (left == NULL || right == NULL || mid == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "mechanics diagram references are invalid"};
    }
    start = presentation_annotation_point(model, experiment->id, left, -0.58);
    peak = presentation_annotation_point(model, experiment->id, mid, -0.58);
    end = presentation_annotation_point(model, experiment->id, right, -0.58);
    peak.y -= fmin(0.36, maximum_moment / 15000.0);
    status = push_line(
        frame, snapshot, pane, start, peak, 1.5f,
        (KitRenderColor){192u, 125u, 245u, 255u});
    if (status.code != CORE_OK) return status;
    return push_line(
        frame, snapshot, pane, peak, end, 1.5f,
        (KitRenderColor){192u, 125u, 245u, 255u});
}

CoreResult connected_mechanics_sim_render_mechanics_overlay(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane) {
    const ConnectedMechanicsModel *model;
    size_t index;
    if (frame == NULL || snapshot == NULL || pane == NULL ||
        !snapshot->mechanics_published) {
        return core_result_ok();
    }
    model = &snapshot->mechanics_model;
    for (index = 0u; index < model->member_count; ++index) {
        const ConnectedMechanicsMember *member = &model->members[index];
        const ConnectedMechanicsNode *node_a = node_for(
            model, member->experiment_id, member->node_a_id);
        const ConnectedMechanicsNode *node_b = node_for(
            model, member->experiment_id, member->node_b_id);
        const ConnectedMechanicsExperimentResult *result = result_for(
            snapshot, member->experiment_id);
        int local_a = node_index_for(model, member->experiment_id, member->node_a_id);
        int local_b = node_index_for(model, member->experiment_id, member->node_b_id);
        CoreResult status;
        CoreViewport3DVec3d undeformed_a;
        CoreViewport3DVec3d undeformed_b;
        CoreViewport3DVec3d deformed_a;
        CoreViewport3DVec3d deformed_b;
        if (node_a == NULL || node_b == NULL || result == NULL || local_a < 0 || local_b < 0) {
            return (CoreResult){CORE_ERR_INVALID_ARG, "mechanics overlay references are invalid"};
        }
        undeformed_a = presentation_point(
            model, member->experiment_id, node_a, 0.0);
        undeformed_b = presentation_point(
            model, member->experiment_id, node_b, 0.0);
        deformed_a = presentation_point(
            model,
            member->experiment_id,
            node_a,
            result->displacement_y_m[(size_t)local_a]);
        deformed_b = presentation_point(
            model,
            member->experiment_id,
            node_b,
            result->displacement_y_m[(size_t)local_b]);
        status = push_line(
            frame, snapshot, pane, undeformed_a, undeformed_b, 1.0f,
            (KitRenderColor){91u, 102u, 124u, 255u});
        if (status.code != CORE_OK) return status;
        status = push_line(
            frame, snapshot, pane, deformed_a, deformed_b, 4.0f,
            (KitRenderColor){75u, 196u, 235u, 255u});
        if (status.code != CORE_OK) return status;
    }
    for (index = 0u; index < model->support_count; ++index) {
        CoreResult status = draw_support(
            frame, snapshot, pane, model, &model->supports[index]);
        if (status.code != CORE_OK) return status;
    }
    for (index = 0u; index < model->load_count; ++index) {
        CoreResult status = draw_load(
            frame, snapshot, pane, model, &model->loads[index]);
        if (status.code != CORE_OK) return status;
    }
    for (index = 0u; index < model->experiment_count; ++index) {
        CoreResult status = draw_moment_diagram(
            frame, snapshot, pane, model, &model->experiments[index]);
        if (status.code != CORE_OK) return status;
    }
    return core_result_ok();
}
