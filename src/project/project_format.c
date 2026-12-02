#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "project_mechanics_format.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define CONNECTED_MECHANICS_PROJECT_TEXT_CAPACITY 65536u

static ConnectedMechanicsProjectResult format_result(
    ConnectedMechanicsProjectResultCode code,
    const char *message) {
    ConnectedMechanicsProjectResult result = {code, message};
    return result;
}

static bool token_is_safe(const char *value) {
    return value != NULL && value[0] != '\0' &&
           strchr(value, '\n') == NULL && strchr(value, '\r') == NULL &&
           strchr(value, '=') == NULL;
}

const char *connected_mechanics_sim_import_policy_name(
    ConnectedMechanicsImportPolicy policy) {
    switch (policy) {
        case CONNECTED_MECHANICS_IMPORT_NONE:
            return "none";
        case CONNECTED_MECHANICS_IMPORT_COPY:
            return "copy";
        case CONNECTED_MECHANICS_IMPORT_REFERENCE:
            return "reference";
    }
    return "invalid";
}

static bool parse_import_policy(
    const char *name,
    ConnectedMechanicsImportPolicy *policy) {
    if (name == NULL || policy == NULL) {
        return false;
    }
    if (strcmp(name, "none") == 0) {
        *policy = CONNECTED_MECHANICS_IMPORT_NONE;
        return true;
    }
    if (strcmp(name, "copy") == 0) {
        *policy = CONNECTED_MECHANICS_IMPORT_COPY;
        return true;
    }
    if (strcmp(name, "reference") == 0) {
        *policy = CONNECTED_MECHANICS_IMPORT_REFERENCE;
        return true;
    }
    return false;
}

static bool document_values_valid(
    const ConnectedMechanicsProjectDocument *document) {
    ConnectedMechanicsDynamicAssembly compiled_dynamic;
    ConnectedMechanicsRigidWorld compiled_rigid;
    bool compiled_rigid_present;
    return document != NULL &&
           (!document->cloth3d_source_present || (document->schema_minor==25u && document->active_system==CONNECTED_MECHANICS_ACTIVE_SYSTEM_SURFACE3D)) &&
           (!document->mixed_scene_present || document->mixed_scene.version!=6u || (document->schema_minor==26u && document->world_scale==1.0 && strcmp(document->units,"SI")==0)) &&
           (document->schema_minor!=26u || (document->mixed_scene_present && document->mixed_scene.version==6u && document->active_system==CONNECTED_MECHANICS_ACTIVE_SYSTEM_ORIGINAL && !document->scalable_cloth_source_present && !document->cloth3d_source_present)) &&
           token_is_safe(document->project_id) &&
           token_is_safe(document->units) &&
           token_is_safe(document->theme) &&
           isfinite(document->world_scale) && document->world_scale > 0.0 &&
           isfinite(document->camera_target_x) &&
           isfinite(document->camera_target_y) &&
           isfinite(document->camera_target_z) &&
           isfinite(document->camera_azimuth) &&
           isfinite(document->camera_elevation) &&
           isfinite(document->camera_scale) && document->camera_scale > 0.0 &&
           isfinite(document->left_ratio) &&
           document->left_ratio > 0.0 && document->left_ratio < 1.0 &&
           isfinite(document->right_ratio) &&
           document->right_ratio > 0.0 && document->right_ratio < 1.0 &&
           isfinite(document->bottom_ratio) &&
           document->bottom_ratio > 0.0 && document->bottom_ratio < 1.0 &&
           document->scene_count == document->mechanics_model.node_count &&
           document->experiment_count == document->mechanics_model.experiment_count &&
           connected_mechanics_sim_model_validate(&document->mechanics_model) &&
           (document->schema_minor < 2u ||
            connected_mechanics_sim_dynamic_assembly_validate(&document->dynamic_assembly)) &&
           (document->schema_minor < 6u ||
            (!document->rigid_present || connected_mechanics_sim_rigid_world_validate(&document->rigid_world))) &&
           (document->schema_minor < 8u || !document->mixed_scene_present ||
            (connected_mechanics_sim_mixed_scene2d_compile(&document->mixed_scene,
                &compiled_dynamic, &compiled_rigid, &compiled_rigid_present) &&
             memcmp(&compiled_dynamic, &document->dynamic_assembly,
                 sizeof(compiled_dynamic)) == 0 &&
             compiled_rigid_present == document->rigid_present &&
             (!compiled_rigid_present || memcmp(&compiled_rigid, &document->rigid_world,
                 sizeof(compiled_rigid)) == 0))) &&
           (document->schema_minor < 10u || !document->scalable_cloth_source_present ||
            connected_mechanics_sim_scalable_cloth_source_validate(
                &document->scalable_cloth_source)) &&
           (document->schema_minor < 11u ||
            (document->active_system == CONNECTED_MECHANICS_ACTIVE_SYSTEM_ORIGINAL ||
             (document->active_system == CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH &&
              document->scalable_cloth_source_present) ||
             (document->active_system == CONNECTED_MECHANICS_ACTIVE_SYSTEM_SURFACE3D &&
              document->schema_minor==25u && document->cloth3d_source_present &&
              !document->mixed_scene_present && !document->rigid_present && !document->scalable_cloth_source_present &&
              document->world_scale==1.0 && strcmp(document->units,"SI")==0 && cms_c3_source_valid(&document->cloth3d_source)))) &&
           strcmp(
               connected_mechanics_sim_import_policy_name(
                   document->import_policy),
               "invalid") != 0;
}

ConnectedMechanicsProjectResult connected_mechanics_sim_project_serialize(
    const ConnectedMechanicsProjectDocument *document,
    char *output,
    size_t output_capacity,
    size_t *output_size) {
    int written;
    size_t mechanics_size = 0u;
    size_t dynamic_size = 0u;
    size_t rigid_size = 0u;
    size_t mixed_size = 0u;
    size_t scalable_cloth_size = 0u, cloth3d_size=0u;
    if (document == NULL || output == NULL || output_capacity == 0u ||
        output_size == NULL) {
        return format_result(
            CONNECTED_MECHANICS_PROJECT_INVALID_ARGUMENT,
            "invalid project serialization arguments");
    }
    if (document->schema_major != CONNECTED_MECHANICS_PROJECT_SCHEMA_MAJOR ||
        (document->schema_minor != CONNECTED_MECHANICS_PROJECT_SCHEMA_MINOR &&
         document->schema_minor != CONNECTED_MECHANICS_PROJECT_SURFACE3D_SCHEMA_MINOR &&
         document->schema_minor != CONNECTED_MECHANICS_PROJECT_COUPLED_SCHEMA_MINOR) ||
        !document_values_valid(document)) {
        return format_result(
            CONNECTED_MECHANICS_PROJECT_RANGE_INVALID,
            "project document contains invalid foundation values");
    }
    written = snprintf(
        output,
        output_capacity,
        "CMS_PROJECT %u.%u\n"
        "project.id=%s\n"
        "units=%s\n"
        "world.scale=%.17g\n"
        "camera.target=%.17g,%.17g,%.17g\n"
        "camera.orientation=%.17g,%.17g\n"
        "camera.scale=%.17g\n"
        "layout.ratios=%.17g,%.17g,%.17g\n"
        "display.theme=%s\n"
        "display.grid=%u\n"
        "scene.count=%u\n"
        "experiment.count=%u\n"
        "import.policy=%s\n"
        "system.active=%s\n",
        document->schema_major,
        document->schema_minor,
        document->project_id,
        document->units,
        document->world_scale,
        document->camera_target_x,
        document->camera_target_y,
        document->camera_target_z,
        document->camera_azimuth,
        document->camera_elevation,
        document->camera_scale,
        document->left_ratio,
        document->right_ratio,
        document->bottom_ratio,
        document->theme,
        document->grid_visible ? 1u : 0u,
        document->scene_count,
        document->experiment_count,
        connected_mechanics_sim_import_policy_name(document->import_policy),
        document->active_system == CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH
            ? "scalable_cloth" : document->active_system==CONNECTED_MECHANICS_ACTIVE_SYSTEM_SURFACE3D ? "surface3d" : "original");
    if (written < 0 || (size_t)written >= output_capacity) {
        return format_result(
            CONNECTED_MECHANICS_PROJECT_RANGE_INVALID,
            "project serialization buffer is too small");
    }
    if (!connected_mechanics_sim_project_mechanics_serialize(
            &document->mechanics_model,
            output + (size_t)written,
            output_capacity - (size_t)written,
            &mechanics_size)) {
        return format_result(
            CONNECTED_MECHANICS_PROJECT_RANGE_INVALID,
            "mechanics project payload cannot be serialized");
    }
    if (!connected_mechanics_sim_project_dynamic_serialize(
            &document->dynamic_assembly,
            output + (size_t)written + mechanics_size,
            output_capacity - (size_t)written - mechanics_size,
            &dynamic_size)) {
        return format_result(CONNECTED_MECHANICS_PROJECT_RANGE_INVALID,
            "dynamic project payload cannot be serialized");
    }
    if (document->rigid_present && !connected_mechanics_sim_project_rigid_serialize(
            &document->rigid_world, output + (size_t)written + mechanics_size + dynamic_size,
            output_capacity - (size_t)written - mechanics_size - dynamic_size, &rigid_size)) {
        return format_result(CONNECTED_MECHANICS_PROJECT_RANGE_INVALID,
            "rigid project payload cannot be serialized");
    }
    if (document->mixed_scene_present &&
        !connected_mechanics_sim_project_mixed_scene_serialize(&document->mixed_scene,
            output + (size_t)written + mechanics_size + dynamic_size + rigid_size,
            output_capacity - (size_t)written - mechanics_size - dynamic_size - rigid_size,
            &mixed_size)) return format_result(CONNECTED_MECHANICS_PROJECT_RANGE_INVALID,
                "mixed scene project payload cannot be serialized");
    if (document->scalable_cloth_source_present &&
        !connected_mechanics_sim_project_scalable_cloth_serialize(
            &document->scalable_cloth_source,
            output + (size_t)written + mechanics_size + dynamic_size + rigid_size + mixed_size,
            output_capacity - (size_t)written - mechanics_size - dynamic_size - rigid_size - mixed_size,
            &scalable_cloth_size)) return format_result(CONNECTED_MECHANICS_PROJECT_RANGE_INVALID,
                "scalable cloth source cannot be serialized");
    size_t base=(size_t)written+mechanics_size+dynamic_size+rigid_size+mixed_size+scalable_cloth_size;
    if(document->cloth3d_source_present && !cms_c3_source_write(&document->cloth3d_source,output+base,output_capacity-base,&cloth3d_size))
        return format_result(CONNECTED_MECHANICS_PROJECT_RANGE_INVALID,"3D source serialization rejected");
    *output_size=base+cloth3d_size;
    return format_result(CONNECTED_MECHANICS_PROJECT_OK, "ok");
}

ConnectedMechanicsProjectResult connected_mechanics_sim_project_parse(
    const void *data,
    size_t size,
    ConnectedMechanicsProjectDocument *document) {
    char text[CONNECTED_MECHANICS_PROJECT_TEXT_CAPACITY];
    char import_name[16];
    ConnectedMechanicsProjectDocument parsed;
    unsigned int schema_major;
    unsigned int schema_minor;
    unsigned int grid_visible;
    unsigned int scene_count;
    unsigned int experiment_count;
    int consumed = 0;
    int matched;
    if (data == NULL || document == NULL || size == 0u ||
        size >= sizeof(text)) {
        return format_result(
            CONNECTED_MECHANICS_PROJECT_INVALID_ARGUMENT,
            "invalid project parse arguments");
    }
    memcpy(text, data, size);
    text[size] = '\0';
    memset(&parsed, 0, sizeof(parsed));
    memset(import_name, 0, sizeof(import_name));
    matched = sscanf(
        text,
        "CMS_PROJECT %u.%u\n"
        "project.id=%63[^\n]\n"
        "units=%15[^\n]\n"
        "world.scale=%lf\n"
        "camera.target=%lf,%lf,%lf\n"
        "camera.orientation=%lf,%lf\n"
        "camera.scale=%lf\n"
        "layout.ratios=%lf,%lf,%lf\n"
        "display.theme=%31[^\n]\n"
        "display.grid=%u\n"
        "scene.count=%u\n"
        "experiment.count=%u\n"
        "import.policy=%15[^\n]\n%n",
        &schema_major,
        &schema_minor,
        parsed.project_id,
        parsed.units,
        &parsed.world_scale,
        &parsed.camera_target_x,
        &parsed.camera_target_y,
        &parsed.camera_target_z,
        &parsed.camera_azimuth,
        &parsed.camera_elevation,
        &parsed.camera_scale,
        &parsed.left_ratio,
        &parsed.right_ratio,
        &parsed.bottom_ratio,
        parsed.theme,
        &grid_visible,
        &scene_count,
        &experiment_count,
        import_name,
        &consumed);
    if (matched != 19) {
        return format_result(
            CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,
            "project text does not match schema");
    }
    if (schema_major > CONNECTED_MECHANICS_PROJECT_SCHEMA_MAJOR ||
        (schema_major == CONNECTED_MECHANICS_PROJECT_SCHEMA_MAJOR &&
         schema_minor > CONNECTED_MECHANICS_PROJECT_COUPLED_SCHEMA_MINOR)) {
        return format_result(
            CONNECTED_MECHANICS_PROJECT_FORWARD_VERSION,
            "project schema is newer than this program");
    }
    if (schema_major != CONNECTED_MECHANICS_PROJECT_SCHEMA_MAJOR ||
        schema_minor > CONNECTED_MECHANICS_PROJECT_COUPLED_SCHEMA_MINOR) {
        return format_result(
            CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,
            "unsupported legacy project schema");
    }
    parsed.schema_major = schema_major;
    if(schema_minor<23u && strstr(text,"dynamic.contact_material=")!=NULL)
        return format_result(CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,"contact material bindings require schema 1.23");
    if(schema_minor<22u && strstr(text,"dynamic.mass_decay=")!=NULL)
        return format_result(CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,"mass decay requires schema 1.22");
    if(schema_minor<20u && strstr(text,"dynamic.friction=")!=NULL)
        return format_result(CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,"particle friction requires schema 1.20");
    if(schema_minor<19u && strstr(text,"dynamic.surface=")!=NULL)
        return format_result(CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,"surface material requires schema 1.19");
    if(schema_minor<18u && strstr(text,"dynamic.momentum=")!=NULL)
        return format_result(CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,"momentum policy requires schema 1.18");
    if (schema_minor < 15u && strstr(text,"dynamic.constraint.v3=") != NULL)
        return format_result(CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,"new deformable constraints require schema 1.15");
    if(schema_minor<17u && strstr(text,"mixed.version=3\n")!=NULL)
        return format_result(CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID, "mixed contact needs schema 1.17");
    if(schema_minor<16u && strstr(text,"mixed.version=2\n")!=NULL)
        return format_result(CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,"coupling requires schema 1.16");
    parsed.schema_minor = schema_minor;
    parsed.grid_visible = grid_visible != 0u;
    parsed.scene_count = scene_count;
    parsed.experiment_count = experiment_count;
    connected_mechanics_sim_model_init(&parsed.mechanics_model);
    connected_mechanics_sim_dynamic_assembly_init(&parsed.dynamic_assembly);
    if (schema_minor == 1u && !connected_mechanics_sim_project_mechanics_parse(
            text + consumed,
            &parsed.mechanics_model)) {
        return format_result(
            CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,
            "project mechanics payload does not match schema");
    }
    if (schema_minor >= 2u) {
        if (schema_minor >= 11u) {
            int active_consumed = 0;
            const char *active = text + consumed;
            if (strncmp(active, "system.active=original\n", 23u) == 0) {
                parsed.active_system = CONNECTED_MECHANICS_ACTIVE_SYSTEM_ORIGINAL;
                consumed += 23;
            } else if (strncmp(active, "system.active=scalable_cloth\n", 29u) == 0) {
                parsed.active_system = CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH;
                active_consumed = 29;
                consumed += active_consumed;
            } else if(schema_minor==25u && strncmp(active,"system.active=surface3d\n",24u)==0) {
                parsed.active_system=CONNECTED_MECHANICS_ACTIVE_SYSTEM_SURFACE3D;consumed+=24;
            } else return format_result(CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,
                "project active system record is invalid");
        } else {
            parsed.active_system = CONNECTED_MECHANICS_ACTIVE_SYSTEM_ORIGINAL;
        }
        const char *dynamic = strstr(text + consumed, "dynamic.fixture=");
        const char *rigid = schema_minor >= 6u ? strstr(text + consumed, "rigid.world=") : NULL;
        const char *mixed = schema_minor >= 8u ? strstr(text + consumed, "mixed.scene=") : NULL;
        const char *scalable = schema_minor >= 10u ? strstr(text + consumed, "scalable_cloth.version=") : NULL;
        const char *cloth3d=strstr(text+consumed,"cloth3d.version=");
        if(cloth3d && schema_minor!=25u)return format_result(CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,"3D source requires schema 1.25");
        char mechanics_text[CONNECTED_MECHANICS_PROJECT_TEXT_CAPACITY];
        size_t mechanics_length;
        if (dynamic == NULL) return format_result(CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,
            "project dynamic payload is missing");
        mechanics_length = (size_t)(dynamic - (text + consumed));
        if (mechanics_length == 0u || mechanics_length >= sizeof(mechanics_text)) return format_result(
            CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID, "project mechanics payload is invalid");
        memcpy(mechanics_text, text + consumed, mechanics_length);
        mechanics_text[mechanics_length] = '\0';
        if (!connected_mechanics_sim_project_mechanics_parse(mechanics_text, &parsed.mechanics_model)) return format_result(
            CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID, "project mechanics/dynamic payload does not match schema");
        if (rigid != NULL) {
            char dynamic_text[CONNECTED_MECHANICS_PROJECT_TEXT_CAPACITY];
            size_t dynamic_length = (size_t)(rigid - dynamic);
            if (dynamic_length == 0u || dynamic_length >= sizeof(dynamic_text)) return format_result(CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID, "project dynamic payload is invalid");
            memcpy(dynamic_text, dynamic, dynamic_length); dynamic_text[dynamic_length] = '\0';
            char rigid_text[CONNECTED_MECHANICS_PROJECT_TEXT_CAPACITY];
            const char *rigid_end = mixed != NULL ? mixed : (scalable != NULL ? scalable : (cloth3d != NULL ? cloth3d : text + size));
            size_t rigid_length = (size_t)(rigid_end - rigid);
            if (rigid_length == 0u || rigid_length >= sizeof(rigid_text)) return format_result(
                CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID, "project rigid payload is invalid");
            memcpy(rigid_text, rigid, rigid_length); rigid_text[rigid_length] = '\0';
            if (!connected_mechanics_sim_project_dynamic_parse(dynamic_text, &parsed.dynamic_assembly) ||
                !connected_mechanics_sim_project_rigid_parse(rigid_text, &parsed.rigid_world)) return format_result(
                CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID, "project dynamic/rigid payload does not match schema");
            parsed.rigid_present = true;
        } else {
            char dynamic_text[CONNECTED_MECHANICS_PROJECT_TEXT_CAPACITY];
            const char *dynamic_end = mixed != NULL ? mixed : (scalable != NULL ? scalable : (cloth3d != NULL ? cloth3d : text + size));
            size_t dynamic_length = (size_t)(dynamic_end - dynamic);
            if (dynamic_length == 0u || dynamic_length >= sizeof(dynamic_text)) return format_result(
                CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID, "project dynamic payload is invalid");
            memcpy(dynamic_text, dynamic, dynamic_length); dynamic_text[dynamic_length] = '\0';
            if (!connected_mechanics_sim_project_dynamic_parse(dynamic_text, &parsed.dynamic_assembly)) return format_result(
            CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID, "project dynamic payload does not match schema");
        }
        if (mixed != NULL) {
            char mixed_text[CONNECTED_MECHANICS_PROJECT_TEXT_CAPACITY];
            size_t mixed_length = (size_t)((scalable != NULL ? scalable : (cloth3d != NULL ? cloth3d : text + size)) - mixed);
            if (mixed_length == 0u || mixed_length >= sizeof(mixed_text)) return format_result(
                CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID, "project mixed scene payload is invalid");
            memcpy(mixed_text, mixed, mixed_length); mixed_text[mixed_length] = '\0';
            if (!connected_mechanics_sim_project_mixed_scene_parse(mixed_text, &parsed.mixed_scene)) return format_result(
                CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID, "project mixed scene payload does not match schema");
            if(parsed.mixed_scene.version>=4u && schema_minor<21u)return format_result(
                CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,"edge friction requires schema 1.21");
            if(parsed.mixed_scene.version==5u && schema_minor<24u)return format_result(
                CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,"mixed material contacts require schema 1.24");
            if(parsed.mixed_scene.version==6u && schema_minor!=26u)return format_result(CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,"coupled solver requires schema 1.26");
            parsed.mixed_scene_present = true;
        }
        if(cloth3d!=NULL) {
            if(scalable || !cms_c3_source_parse(cloth3d,&parsed.cloth3d_source))return format_result(CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,"3D source grammar rejected");
            parsed.cloth3d_source_present=true;
        }
        if (scalable != NULL) {
            if (!connected_mechanics_sim_project_scalable_cloth_parse(scalable, schema_minor,
                    &parsed.scalable_cloth_source)) return format_result(
                CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,
                "project scalable cloth source does not match schema");
            parsed.scalable_cloth_source_present = true;
            parsed.schema_minor = CONNECTED_MECHANICS_PROJECT_SCHEMA_MINOR;
        }
    }
    if (schema_minor == 0u &&
        (size_t)consumed + strspn(text + consumed, " \t\r\n") != size) {
        return format_result(
            CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID,
            "project text does not match schema");
    }
    if (grid_visible > 1u ||
        !parse_import_policy(import_name, &parsed.import_policy) ||
        !document_values_valid(&parsed)) {
        return format_result(
            CONNECTED_MECHANICS_PROJECT_RANGE_INVALID,
            "project values are outside the foundation contract");
    }
    *document = parsed;
    return format_result(CONNECTED_MECHANICS_PROJECT_OK, "ok");
}

bool connected_mechanics_sim_project_documents_equal(
    const ConnectedMechanicsProjectDocument *a,
    const ConnectedMechanicsProjectDocument *b) {
    return a != NULL && b != NULL &&
           a->schema_major == b->schema_major &&
           a->schema_minor == b->schema_minor &&
           strcmp(a->project_id, b->project_id) == 0 &&
           strcmp(a->units, b->units) == 0 &&
           a->world_scale == b->world_scale &&
           a->camera_target_x == b->camera_target_x &&
           a->camera_target_y == b->camera_target_y &&
           a->camera_target_z == b->camera_target_z &&
           a->camera_azimuth == b->camera_azimuth &&
           a->camera_elevation == b->camera_elevation &&
           a->camera_scale == b->camera_scale &&
           a->left_ratio == b->left_ratio &&
           a->right_ratio == b->right_ratio &&
           a->bottom_ratio == b->bottom_ratio &&
           strcmp(a->theme, b->theme) == 0 &&
           a->grid_visible == b->grid_visible &&
           a->scene_count == b->scene_count &&
           a->experiment_count == b->experiment_count &&
           a->import_policy == b->import_policy &&
           memcmp(&a->mechanics_model, &b->mechanics_model,
                  sizeof(a->mechanics_model)) == 0 &&
           memcmp(&a->dynamic_assembly, &b->dynamic_assembly,
                  sizeof(a->dynamic_assembly)) == 0 &&
           a->rigid_present == b->rigid_present &&
           (!a->rigid_present || memcmp(&a->rigid_world, &b->rigid_world,
                  sizeof(a->rigid_world)) == 0) &&
           a->mixed_scene_present == b->mixed_scene_present &&
           (!a->mixed_scene_present || memcmp(&a->mixed_scene, &b->mixed_scene,
                  sizeof(a->mixed_scene)) == 0) &&
           a->scalable_cloth_source_present == b->scalable_cloth_source_present &&
           (!a->scalable_cloth_source_present || memcmp(&a->scalable_cloth_source,
               &b->scalable_cloth_source, sizeof(a->scalable_cloth_source)) == 0) &&
           a->active_system == b->active_system && a->cloth3d_source_present==b->cloth3d_source_present &&
           (!a->cloth3d_source_present || memcmp(&a->cloth3d_source,&b->cloth3d_source,sizeof(a->cloth3d_source))==0);
}
