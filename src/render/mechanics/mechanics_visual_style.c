#include "connected_mechanics_sim/render/mechanics_visual_style.h"

#include <stddef.h>

static const ConnectedMechanicsMechanicsVisualStyle styles[
    CONNECTED_MECHANICS_MECHANICS_STYLE_COUNT] = {
    {CONNECTED_MECHANICS_MECHANICS_STYLE_SPRING_DEFAULT,
     {27u, 32u, 38u, 255u}, {27u, 32u, 38u, 255u},
     {86u, 182u, 205u, 255u}, 1.75f, 2.0f, 5u, 10u, 0.20, 0.14, 0.042},
    {CONNECTED_MECHANICS_MECHANICS_STYLE_SUPPORT_FIXED,
     {245u, 247u, 248u, 255u}, {27u, 32u, 38u, 255u},
     {27u, 32u, 38u, 255u}, 1.5f, 0.0f, 0u, 0u, 0.0, 0.0, 0.0},
    {CONNECTED_MECHANICS_MECHANICS_STYLE_MASS_DEFAULT,
     {248u, 249u, 250u, 255u}, {27u, 32u, 38u, 255u},
     {69u, 187u, 216u, 255u}, 1.5f, 0.0f, 0u, 0u, 0.0, 0.0, 0.0},
    {CONNECTED_MECHANICS_MECHANICS_STYLE_LOAD_FORCE,
     {209u, 73u, 67u, 255u}, {209u, 73u, 67u, 255u},
     {244u, 154u, 145u, 255u}, 2.0f, 2.0f, 0u, 0u, 0.0, 0.0, 0.0},
    {CONNECTED_MECHANICS_MECHANICS_STYLE_RIGID_BODY,
     {27u, 32u, 38u, 255u}, {27u, 32u, 38u, 255u},
     {69u, 187u, 216u, 255u}, 2.0f, 0.0f, 0u, 0u, 0.0, 0.0, 0.0},
    {CONNECTED_MECHANICS_MECHANICS_STYLE_PULLEY,
     {27u, 32u, 38u, 255u}, {27u, 32u, 38u, 255u},
     {88u, 180u, 206u, 255u}, 2.5f, 0.0f, 0u, 0u, 0.0, 0.0, 0.0}
};

const ConnectedMechanicsMechanicsVisualStyle *
connected_mechanics_sim_mechanics_visual_style(
    ConnectedMechanicsMechanicsVisualStyleId id) {
    if (id >= CONNECTED_MECHANICS_MECHANICS_STYLE_COUNT) return NULL;
    return &styles[id];
}
