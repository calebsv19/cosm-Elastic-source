#ifndef CONNECTED_MECHANICS_SIM_DIAGNOSTICS_TYPES_H
#define CONNECTED_MECHANICS_SIM_DIAGNOSTICS_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "connected_mechanics_sim/project/project_types.h"

#define CONNECTED_MECHANICS_DIAGNOSTICS_SCHEMA_MAJOR 1u
#define CONNECTED_MECHANICS_DIAGNOSTICS_SCHEMA_MINOR 0u
#define CONNECTED_MECHANICS_DIAGNOSTICS_TEXT_CAPACITY 4096u

typedef struct ConnectedMechanicsDiagnosticsRequest {
    bool print_config;
    bool self_test;
    char run_record_path[CONNECTED_MECHANICS_PATH_CAPACITY];
    char trace_output_path[CONNECTED_MECHANICS_PATH_CAPACITY];
} ConnectedMechanicsDiagnosticsRequest;

typedef struct ConnectedMechanicsRunRecord {
    uint32_t schema_major;
    uint32_t schema_minor;
    char mode[24];
    char renderer[16];
    uint64_t ticks;
    uint64_t mechanics_substeps;
    uint32_t passes;
    size_t trace_samples;
    size_t trace_markers;
    size_t ui_commands;
    uint32_t project_schema_major;
    uint32_t project_schema_minor;
    uint32_t scene_count;
    uint32_t experiment_count;
    unsigned int iterations;
    bool captured;
} ConnectedMechanicsRunRecord;

typedef struct ConnectedMechanicsDiagnosticsState {
    ConnectedMechanicsDiagnosticsRequest request;
    ConnectedMechanicsRunRecord run_record;
    uint32_t self_test_checks;
    bool self_test_passed;
    bool trace_exported;
    bool run_record_written;
} ConnectedMechanicsDiagnosticsState;

#endif
