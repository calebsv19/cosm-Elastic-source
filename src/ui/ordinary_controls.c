#include "connected_mechanics_sim/review/review.h"
#include "connected_mechanics_sim/review/review3d.h"
#include "connected_mechanics_sim/ui/ordinary_controls.h"
#include "connected_mechanics_sim/app/app_context.h"
#include "connected_mechanics_sim/ui/workspace_visual.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "connected_mechanics_sim/workspace/workspace_preset_rows.h"
#include "connected_mechanics_sim/session/session.h"
#include "connected_mechanics_sim/control/control.h"
#include "connected_mechanics_sim/project/project_dialog.h"
#include "kit_ui_interaction_sdl.h"
#include "connected_mechanics_sim/input/input.h"
#include <string.h>

static bool same_key(KitUiSurfaceKey a, KitUiSurfaceKey b) {
    return a.domain == b.domain && a.value == b.value;
}
KitUiSurfaceKey cms_ui_toolbar_key(uint32_t control) {
    return (KitUiSurfaceKey){1u, (uint64_t)control + 1u};
}
KitUiSurfaceKey cms_ui_preset_key(uint32_t kind, size_t index) {
    /* Catalogue entry identity, never its currently folded/scrolled row. */
    return (KitUiSurfaceKey){10u + kind, (uint64_t)index + 1u};
}
KitRenderRect cms_ui_browser_viewport(const CorePaneLeafRect *p, float header) {
    KitRenderRect v = {0};
    if (!p) return v;
    v = (KitRenderRect){p->rect.x + 12.0f, p->rect.y + header +
        CONNECTED_MECHANICS_FIXTURE_LIST_TOP_OFFSET_PX, p->rect.width - 24.0f, 0};
    v.height = p->rect.y + p->rect.height - v.y - CONNECTED_MECHANICS_FIXTURE_LIST_BOTTOM_RESERVE_PX;
    if (v.width < 1.0f) v.width = 1.0f;
    if (v.height < 1.0f) v.height = 1.0f;
    return v;
}
static bool header_kind(ConnectedMechanicsFixtureListRowKind kind) {
    return kind != CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_PRESET &&
        kind != CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ADVANCED_PRESET &&
        kind != CONNECTED_MECHANICS_FIXTURE_LIST_ROW_WORLD_PRESET && kind != CMS_PRESET_LIVE3D;
}
static bool presets_enabled(const ConnectedMechanicsAppContext *c) {
    return c->sim_loop.paused && !c->dynamic_edit_mode && !c->rigid_edit_mode &&
        cms_control_native_source_available(c);
}
void cms_ui_controls_cancel(ConnectedMechanicsAppContext *c) {
    if (!c) return;
    KitUiInteractionEvent e = {.type = KIT_UI_INTERACTION_CANCEL};
    KitUiInteractionResult result;
    (void)kit_ui_surface_route(&c->workspace.ordinary.surface, &e, &result);
    c->workspace.hovered_control = c->workspace.pressed_control = CONNECTED_MECHANICS_WORKSPACE_CONTROL_NONE;
}
bool cms_ui_controls_sync(ConnectedMechanicsAppContext *c) {
    if (!c || !c->workspace.initialized) return false;
    CmsOrdinaryControls *ui = &c->workspace.ordinary;
    const CorePaneLeafRect *top = connected_mechanics_sim_workspace_pane(c, CONNECTED_MECHANICS_PANE_TOP);
    const CorePaneLeafRect *left = connected_mechanics_sim_workspace_pane(c, CONNECTED_MECHANICS_PANE_LEFT);
    if (!top || !left) return false;
    uint64_t source = connected_mechanics_sim_session_identity(c).source_revision;
    bool moved = memcmp(&top->rect, &ui->top_bounds, sizeof(top->rect)) != 0 ||
        memcmp(&left->rect, &ui->left_bounds, sizeof(left->rect)) != 0 ||
        c->workspace.dynamic_fixture_scroll_y != ui->scroll_y;
    if (!ui->epoch) {
        ui->epoch = 1u;
    } else if (source != ui->source_revision) {
        cms_ui_controls_cancel(c);
        if (++ui->epoch == 0u) ++ui->epoch;
    } else if (moved && (ui->surface.interaction.captured_id || ui->surface.interaction.key_owner_id)) {
        uint32_t focused = ui->surface.interaction.focused_id;
        cms_ui_controls_cancel(c);
        ui->surface.interaction.focused_id = focused;
    }
    ui->source_revision = source; ui->top_bounds = top->rect; ui->left_bounds = left->rect;
    ui->scroll_y = c->workspace.dynamic_fixture_scroll_y;
    kit_ui_surface_begin(&ui->surface, ui->epoch);
    for (uint32_t i = 0u; i < CONNECTED_MECHANICS_WORKSPACE_CONTROL_COUNT; ++i) {
        KitRenderRect rect;
        if (!connected_mechanics_sim_ui_control_rect(top, (ConnectedMechanicsWorkspaceControl)i, &rect) ||
            kit_ui_surface_register(&ui->surface, cms_ui_toolbar_key(i), rect, NULL,
                connected_mechanics_sim_workspace_control_enabled(c, (ConnectedMechanicsWorkspaceControl)i), NULL).code != CORE_OK) return false;
    }
    KitRenderRect review_button={left->rect.x+12,left->rect.y+c->workspace.pane_style.header_height+34,left->rect.width-24,26};
    if(kit_ui_surface_register(&ui->surface,(KitUiSurfaceKey){42,1},review_button,NULL,
        !c->dynamic_edit_mode&&!c->rigid_edit_mode,NULL).code!=CORE_OK)return false;
    review_button.y+=30;
    if(kit_ui_surface_register(&ui->surface,(KitUiSurfaceKey){42,2},review_button,NULL,
        !c->dynamic_edit_mode&&!c->rigid_edit_mode,NULL).code!=CORE_OK)return false;
    if(c->live3d){
        const CorePaneLeafRect *right=connected_mechanics_sim_workspace_pane(c,CONNECTED_MECHANICS_PANE_RIGHT);
        CmsLive3dView live;cms_live3d_view(c->live3d,&live);
        if(right)for(unsigned i=0;i<CMS_LIVE3D_EDITS;i++){KitRenderRect b=cms_live3d_edit_rect(right->rect,c->workspace.pane_style.header_height,i+1);
            KitRenderRect clip={right->rect.x,right->rect.y+c->workspace.pane_style.header_height,right->rect.width,right->rect.height-c->workspace.pane_style.header_height};
            bool enabled=c->sim_loop.paused&&cms_live3d_edit_enabled(live.params,i+1);
            if(kit_ui_surface_register(&ui->surface,(KitUiSurfaceKey){43,i+1},b,&clip,enabled,NULL).code!=CORE_OK)return false;}
        if(right)for(unsigned field=1;field<=4;field++){KitRenderRect b=cms_live3d_field_rect(right->rect,c->workspace.pane_style.header_height,field);KitRenderRect clip={right->rect.x,right->rect.y+c->workspace.pane_style.header_height,right->rect.width,right->rect.height-c->workspace.pane_style.header_height};if(kit_ui_surface_register(&ui->surface,(KitUiSurfaceKey){44,field},b,&clip,c->sim_loop.paused,NULL).code!=CORE_OK)return false;}
    }
    if ((c->dynamic_published && !c->cloth3d_active)||c->live3d) {
        KitRenderRect viewport = cms_ui_browser_viewport(left, c->workspace.pane_style.header_height);
        size_t count = connected_mechanics_sim_preset_row_count(c->workspace.dynamic_fixture_original_collapsed,
            c->workspace.dynamic_fixture_advanced_collapsed, c->workspace.dynamic_fixture_collapsed_groups);
        for (size_t row = 0u; row < count; ++row) {
            ConnectedMechanicsFixtureListRowKind kind; size_t index;
            if (!connected_mechanics_sim_preset_row_at(c->workspace.dynamic_fixture_original_collapsed,
                    c->workspace.dynamic_fixture_advanced_collapsed, c->workspace.dynamic_fixture_collapsed_groups,
                    row, &kind, &index)) return false;
            KitRenderRect rect = {viewport.x, viewport.y + (float)row * CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX - ui->scroll_y,
                viewport.width - 10.0f, CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX};
            if (rect.width <= 0.0f) continue;
            if (kit_ui_surface_register(&ui->surface, cms_ui_preset_key((uint32_t)kind, index), rect,
                    &viewport, header_kind(kind) || presets_enabled(c), NULL).code != CORE_OK) return false;
        }
    }
    return kit_ui_surface_end(&ui->surface).code == CORE_OK;
}
static void activate(ConnectedMechanicsAppContext *c, KitUiSurfaceKey key, KitRenderRect bounds) {
    if(key.domain==44u){cms_live3d_editor_begin(c,(unsigned)key.value);return;}
    if(key.domain==43u){cms_live3d_edit(c,(unsigned)key.value);return;}
    if(key.domain==42u){if(key.value==2)cms_review3d_examples(c);else cms_review_dialog(c,false);return;}
    if (key.domain == 1u) {
        ConnectedMechanicsWorkspaceControl control = (ConnectedMechanicsWorkspaceControl)(key.value - 1u);
        if (control == CONNECTED_MECHANICS_WORKSPACE_CONTROL_SAVE && (c->live3d || !c->project_session.current_path[0]))
            connected_mechanics_sim_project_save_dialog(c);
        else (void)connected_mechanics_sim_workspace_activate_control(c, control);
    } else {
        /* Resolve only the still-registered semantic entry, then use the existing
         * app-owned fold/source-selection service and its final admission checks. */
        (void)connected_mechanics_sim_workspace_select_dynamic_fixture_at(c,
            bounds.x + bounds.width * .5f, bounds.y + bounds.height * .5f);
    }
}
int cms_ui_controls_event(ConnectedMechanicsAppContext *c, const SDL_Event *native) {
    if (!c || !native) return -1;
    if(cms_live3d_editor_event(c,native)>0)return 1;
    if ((native->type == SDL_KEYDOWN && native->key.keysym.sym == SDLK_ESCAPE) ||
        (native->type == SDL_MOUSEBUTTONDOWN && native->button.button != SDL_BUTTON_LEFT)) {
        cms_ui_controls_cancel(c);
        return 0;
    }
    if (native->type == SDL_MOUSEWHEEL) { cms_ui_controls_cancel(c); return 0; }
    if ((native->type == SDL_KEYDOWN || native->type == SDL_KEYUP) &&
        (native->key.keysym.sym == SDLK_ESCAPE || (c->experiment_ui.draft && c->experiment_ui.focused >= 0))) return 0;
    if (c->workspace.dynamic_drag_active || c->viewport.drag_active || c->workspace.splitter.drag_active ||
        c->workspace.dynamic_fixture_scroll_drag_active ||
        c->workspace.dynamic_dragged_spring_property != CONNECTED_MECHANICS_SPRING_PROPERTY_NONE) return 0;
    KitUiInteractionEvent e; KitUiInteractionResult result;
    if (!kit_ui_interaction_event_from_sdl(native, &e)) return 0;
    if (!cms_ui_controls_sync(c)) return -1;
    KitUiSurface *surface = &c->workspace.ordinary.surface;
    if (kit_ui_surface_route(surface, &e, &result).code != CORE_OK) return -1;
    if (result.consumed && (native->type == SDL_MOUSEBUTTONDOWN || native->type == SDL_MOUSEBUTTONUP)) {
        ConnectedMechanicsRawInput raw = {0};
        raw.kind = CONNECTED_MECHANICS_INPUT_POINTER_PRIMARY;
        connected_mechanics_sim_input_begin_frame(c);
        if (!connected_mechanics_sim_input_intake(c, &raw) || !connected_mechanics_sim_input_process(c)) return -1;
    }
    CmsOrdinaryPaint paint; cms_ui_controls_paint(c, &paint);
    c->workspace.hovered_control = paint.hovered.domain == 1u ?
        (ConnectedMechanicsWorkspaceControl)(paint.hovered.value - 1u) : CONNECTED_MECHANICS_WORKSPACE_CONTROL_NONE;
    c->workspace.pressed_control = paint.pressed.domain == 1u ?
        (ConnectedMechanicsWorkspaceControl)(paint.pressed.value - 1u) : CONNECTED_MECHANICS_WORKSPACE_CONTROL_NONE;
    if (result.activated_id) {
        for (uint32_t i = 0u; i < surface->count; ++i) if (surface->controls[i].id == result.activated_id) {
            KitUiSurfaceKey key = surface->keys[i]; KitRenderRect bounds = surface->controls[i].bounds;
            (void)kit_ui_surface_take_activation(surface, result.activated_id);
            activate(c, key, bounds); break;
        }
    }
    return result.consumed;
}
void cms_ui_controls_paint(const ConnectedMechanicsAppContext *c, CmsOrdinaryPaint *paint) {
    memset(paint, 0, sizeof(*paint)); paint->presets_enabled = presets_enabled(c);
    const KitUiSurface *s = &c->workspace.ordinary.surface;
    for (uint32_t i = 0u; i < s->count; ++i) {
        KitUiButtonState state = kit_ui_interaction_button_state(&s->interaction, &s->controls[i], 0);
        if (state.hovered) paint->hovered = s->keys[i];
        if (state.pressed) paint->pressed = s->keys[i];
        if (state.focused) paint->focused = s->keys[i];
    }
}
KitUiButtonState cms_ui_control_state(const CmsOrdinaryPaint *p, KitUiSurfaceKey key, bool enabled, bool selected) {
    return (KitUiButtonState){same_key(p->hovered,key), selected, same_key(p->pressed,key), !enabled, same_key(p->focused,key)};
}
bool cms_ui_scrollbar_strip(const ConnectedMechanicsAppContext *c, float x, float y) {
    const CorePaneLeafRect *left = connected_mechanics_sim_workspace_pane(c, CONNECTED_MECHANICS_PANE_LEFT);
    KitRenderRect v = cms_ui_browser_viewport(left, c->workspace.pane_style.header_height);
    return !c->cloth3d_active && x >= v.x + v.width - 10.0f && x < v.x + v.width && y >= v.y && y < v.y + v.height;
}
