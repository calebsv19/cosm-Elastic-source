#ifndef CONNECTED_MECHANICS_SIM_PROJECT_MECHANICS_FORMAT_H
#define CONNECTED_MECHANICS_SIM_PROJECT_MECHANICS_FORMAT_H

#include <stddef.h>

#include "connected_mechanics_sim/project/project_types.h"

bool connected_mechanics_sim_project_mechanics_serialize(
    const ConnectedMechanicsModel *model,
    char *output,
    size_t output_capacity,
    size_t *output_size);
bool connected_mechanics_sim_project_mechanics_parse(
    const char *text,
    ConnectedMechanicsModel *model);
bool connected_mechanics_sim_project_dynamic_serialize(
    const ConnectedMechanicsDynamicAssembly *assembly,
    char *output,
    size_t output_capacity,
    size_t *output_size);
bool connected_mechanics_sim_project_dynamic_parse(
    const char *text,
    ConnectedMechanicsDynamicAssembly *assembly);
bool connected_mechanics_sim_project_rigid_serialize(const ConnectedMechanicsRigidWorld *world,
    char *output, size_t output_capacity, size_t *output_size);
bool connected_mechanics_sim_project_rigid_parse(const char *text, ConnectedMechanicsRigidWorld *world);
bool connected_mechanics_sim_project_mixed_scene_serialize(
    const ConnectedMechanicsMixedScene2D *scene, char *output,
    size_t output_capacity, size_t *output_size);
bool connected_mechanics_sim_project_mixed_scene_parse(
    const char *text, ConnectedMechanicsMixedScene2D *scene);
bool connected_mechanics_sim_project_scalable_cloth_serialize(
    const ConnectedMechanicsScalableClothSource *source, char *output,
    size_t output_capacity, size_t *output_size);
bool connected_mechanics_sim_project_scalable_cloth_parse(
    const char *text, uint32_t project_schema_minor,
    ConnectedMechanicsScalableClothSource *source);

#endif
