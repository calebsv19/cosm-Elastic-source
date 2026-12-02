#ifndef CONNECTED_MECHANICS_SIM_PROJECT_TYPES_H
#define CONNECTED_MECHANICS_SIM_PROJECT_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "core_config.h"
#include "connected_mechanics_sim/cloth3d/cloth3d.h"
#include "connected_mechanics_sim/mechanics/mechanics_types.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid.h"
#include "connected_mechanics_sim/mechanics/mechanics_scene.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_cloth.h"

#define CONNECTED_MECHANICS_PATH_CAPACITY 1024u
#define CONNECTED_MECHANICS_PROJECT_ID_CAPACITY 64u
#define CONNECTED_MECHANICS_PROJECT_UNITS_CAPACITY 16u
#define CONNECTED_MECHANICS_PROJECT_THEME_CAPACITY 32u
#define CONNECTED_MECHANICS_PROJECT_SCHEMA_MAJOR 1u
#define CONNECTED_MECHANICS_PROJECT_SCHEMA_MINOR 24u
#define CONNECTED_MECHANICS_PROJECT_SURFACE3D_SCHEMA_MINOR 25u
#define CONNECTED_MECHANICS_PROJECT_COUPLED_SCHEMA_MINOR 26u
#define CONNECTED_MECHANICS_PROJECT_CONFIG_CAPACITY 8u

typedef enum ConnectedMechanicsRootKind {
    CONNECTED_MECHANICS_ROOT_RUNTIME = 0,
    CONNECTED_MECHANICS_ROOT_INPUT = 1,
    CONNECTED_MECHANICS_ROOT_OUTPUT = 2,
    CONNECTED_MECHANICS_ROOT_PROJECT = 3,
    CONNECTED_MECHANICS_ROOT_COUNT = 4
} ConnectedMechanicsRootKind;

typedef struct ConnectedMechanicsRootState {
    char values[CONNECTED_MECHANICS_ROOT_COUNT][CONNECTED_MECHANICS_PATH_CAPACITY];
    char resource_root[CONNECTED_MECHANICS_PATH_CAPACITY];
    bool defaults_resolved;
    bool validated;
} ConnectedMechanicsRootState;

typedef enum ConnectedMechanicsImportPolicy {
    CONNECTED_MECHANICS_IMPORT_NONE = 0,
    CONNECTED_MECHANICS_IMPORT_COPY = 1,
    CONNECTED_MECHANICS_IMPORT_REFERENCE = 2
} ConnectedMechanicsImportPolicy;

/* Source representations may coexist in one project. This selector alone
 * determines which family owns the active runtime and visible viewport. */
typedef enum ConnectedMechanicsActiveSystem {
    CONNECTED_MECHANICS_ACTIVE_SYSTEM_ORIGINAL = 0,
    CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH = 1,
    CONNECTED_MECHANICS_ACTIVE_SYSTEM_SURFACE3D = 2
} ConnectedMechanicsActiveSystem;

typedef struct ConnectedMechanicsProjectDocument {
    uint32_t schema_major;
    uint32_t schema_minor;
    char project_id[CONNECTED_MECHANICS_PROJECT_ID_CAPACITY];
    char units[CONNECTED_MECHANICS_PROJECT_UNITS_CAPACITY];
    double world_scale;
    double camera_target_x;
    double camera_target_y;
    double camera_target_z;
    double camera_azimuth;
    double camera_elevation;
    double camera_scale;
    double left_ratio;
    double right_ratio;
    double bottom_ratio;
    char theme[CONNECTED_MECHANICS_PROJECT_THEME_CAPACITY];
    bool grid_visible;
    uint32_t scene_count;
    uint32_t experiment_count;
    ConnectedMechanicsImportPolicy import_policy;
    ConnectedMechanicsModel mechanics_model;
    ConnectedMechanicsDynamicAssembly dynamic_assembly;
    bool rigid_present;
    ConnectedMechanicsRigidWorld rigid_world;
    /* K14 authored input.  The dynamic/rigid members above remain the
     * backward-readable compiled project payload. */
    bool mixed_scene_present;
    ConnectedMechanicsMixedScene2D mixed_scene;
    /* K17-S1 compact declarative source. It is deliberately not compiled into
     * the fixed-capacity K16 runtime until K17-S2 owns that boundary. */
    bool scalable_cloth_source_present;
    ConnectedMechanicsScalableClothSource scalable_cloth_source;
    ConnectedMechanicsActiveSystem active_system;
    bool cloth3d_source_present;
    CmsCloth3dSource cloth3d_source;
} ConnectedMechanicsProjectDocument;

typedef enum ConnectedMechanicsProjectResultCode {
    CONNECTED_MECHANICS_PROJECT_OK = 0,
    CONNECTED_MECHANICS_PROJECT_INVALID_ARGUMENT = 1,
    CONNECTED_MECHANICS_PROJECT_ROOT_EMPTY = 2,
    CONNECTED_MECHANICS_PROJECT_ROOT_NOT_ABSOLUTE = 3,
    CONNECTED_MECHANICS_PROJECT_ROOT_NOT_DIRECTORY = 4,
    CONNECTED_MECHANICS_PROJECT_ROOT_NOT_WRITABLE = 5,
    CONNECTED_MECHANICS_PROJECT_ROOT_IN_RESOURCES = 6,
    CONNECTED_MECHANICS_PROJECT_IO_FAILED = 7,
    CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID = 8,
    CONNECTED_MECHANICS_PROJECT_FORWARD_VERSION = 9,
    CONNECTED_MECHANICS_PROJECT_NO_ACTIVE_PROJECT = 10,
    CONNECTED_MECHANICS_PROJECT_NO_SAVE_PATH = 11,
    CONNECTED_MECHANICS_PROJECT_RANGE_INVALID = 12
} ConnectedMechanicsProjectResultCode;

typedef struct ConnectedMechanicsProjectResult {
    ConnectedMechanicsProjectResultCode code;
    const char *message;
} ConnectedMechanicsProjectResult;

typedef struct ConnectedMechanicsProjectDiagnostics {
    ConnectedMechanicsProjectResultCode last_code;
    uint64_t new_count;
    uint64_t open_count;
    uint64_t save_count;
    uint64_t save_as_count;
    uint64_t atomic_write_count;
    uint64_t failed_operation_count;
} ConnectedMechanicsProjectDiagnostics;

typedef struct ConnectedMechanicsProjectSession {
    ConnectedMechanicsProjectDocument document;
    CoreConfigEntry config_backing[CONNECTED_MECHANICS_PROJECT_CONFIG_CAPACITY];
    CoreConfigTable display_config;
    char project_root[CONNECTED_MECHANICS_PATH_CAPACITY];
    char resource_root[CONNECTED_MECHANICS_PATH_CAPACITY];
    char current_path[CONNECTED_MECHANICS_PATH_CAPACITY];
    bool initialized;
    bool loaded;
    bool dirty;
    ConnectedMechanicsProjectDiagnostics diagnostics;
} ConnectedMechanicsProjectSession;

typedef struct ConnectedMechanicsProjectLaunchRequest {
    bool new_project;
    bool save_project;
    char open_path[CONNECTED_MECHANICS_PATH_CAPACITY];
    char save_as_path[CONNECTED_MECHANICS_PATH_CAPACITY];
} ConnectedMechanicsProjectLaunchRequest;

#endif
