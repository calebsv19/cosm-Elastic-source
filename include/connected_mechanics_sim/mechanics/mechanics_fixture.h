#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_FIXTURE_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_FIXTURE_H

#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_world.h"

#define CONNECTED_MECHANICS_FIXTURE_SCHEMA_MAJOR 1u
#define CONNECTED_MECHANICS_FIXTURE_SCHEMA_MINOR 0u
#define CONNECTED_MECHANICS_FIXTURE_CASE_CAPACITY 2u
#define CONNECTED_MECHANICS_FIXTURE_TICK_CAPACITY 24u

typedef enum ConnectedMechanicsFixtureRunCode {
    CONNECTED_MECHANICS_FIXTURE_RUN_OK = 0,
    CONNECTED_MECHANICS_FIXTURE_RUN_INVALID_CASE = 1,
    CONNECTED_MECHANICS_FIXTURE_RUN_INVALID_ASSEMBLY = 2,
    CONNECTED_MECHANICS_FIXTURE_RUN_CAPACITY_EXCEEDED = 3,
    CONNECTED_MECHANICS_FIXTURE_RUN_NUMERIC_FAILURE = 4,
    CONNECTED_MECHANICS_FIXTURE_RUN_EXPECTATION_MISMATCH = 5,
    CONNECTED_MECHANICS_FIXTURE_RUN_REPLAY_MISMATCH = 6,
    CONNECTED_MECHANICS_FIXTURE_RUN_LIMIT_EXCEEDED = 7
} ConnectedMechanicsFixtureRunCode;

typedef enum ConnectedMechanicsFixtureTerminal {
    CONNECTED_MECHANICS_FIXTURE_TERMINAL_RUNNING = 0,
    CONNECTED_MECHANICS_FIXTURE_TERMINAL_HORIZON_REACHED = 1,
    CONNECTED_MECHANICS_FIXTURE_TERMINAL_SETTLED = 2,
    CONNECTED_MECHANICS_FIXTURE_TERMINAL_LIMIT_EXCEEDED = 3,
    CONNECTED_MECHANICS_FIXTURE_TERMINAL_NUMERIC_FAILURE = 4,
    CONNECTED_MECHANICS_FIXTURE_TERMINAL_REJECTED = 5
} ConnectedMechanicsFixtureTerminal;

typedef struct ConnectedMechanicsFixtureExpected {
    double final_time_s;
    double final_total_energy_j;
    double final_maximum_extension_m;
    double final_maximum_force_n;
    size_t focus_node_index;
    double focus_position_y_m;
    double focus_velocity_y_m_per_s;
    size_t focus_connector_index;
    double focus_extension_m;
    double focus_combined_force_n;
} ConnectedMechanicsFixtureExpected;

typedef struct ConnectedMechanicsFixtureCase {
    char case_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char fixture_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    uint32_t tick_count;
    uint32_t substeps_per_tick;
    double fixed_dt_seconds;
    double absolute_tolerance;
    double relative_tolerance;
    ConnectedMechanicsFixtureExpected expected;
} ConnectedMechanicsFixtureCase;

typedef struct ConnectedMechanicsFixtureTickEvidence {
    uint32_t tick_index;
    size_t node_count;
    size_t node_capacity;
    size_t connector_count;
    size_t connector_capacity;
    ConnectedMechanicsRuntimeNodeState nodes[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY];
    ConnectedMechanicsRuntimeConstraintState constraints[CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY];
    ConnectedMechanicsRuntimeMeasurementState measurements;
    ConnectedMechanicsFixtureTerminal terminal;
    bool finite;
} ConnectedMechanicsFixtureTickEvidence;

typedef struct ConnectedMechanicsFixtureRun {
    char case_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char fixture_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    ConnectedMechanicsFixtureRunCode code;
    ConnectedMechanicsFixtureTerminal terminal;
    char message[96];
    size_t node_count;
    size_t node_capacity;
    size_t connector_count;
    size_t connector_capacity;
    size_t evidence_count;
    size_t evidence_capacity;
    ConnectedMechanicsFixtureTickEvidence evidence[CONNECTED_MECHANICS_FIXTURE_TICK_CAPACITY];
    uint64_t digest;
    bool finite;
    bool expected_match;
    bool exact_replay;
    bool accepted;
} ConnectedMechanicsFixtureRun;

typedef struct ConnectedMechanicsFixtureParity {
    char case_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    uint64_t legacy_digest;
    uint64_t world_digest;
    size_t compared_tick_count;
    size_t mismatch_tick_index;
    double maximum_absolute_delta;
    ConnectedMechanicsWorldDiagnostics world_diagnostics;
    bool legacy_accepted;
    bool world_accepted;
    bool within_frozen_tolerance;
    bool rollback_available;
} ConnectedMechanicsFixtureParity;

size_t connected_mechanics_sim_fixture_case_count(void);
const ConnectedMechanicsFixtureCase *connected_mechanics_sim_fixture_case_at(size_t index);
const ConnectedMechanicsFixtureCase *connected_mechanics_sim_fixture_case_find(const char *case_id);
bool connected_mechanics_sim_fixture_seed(
    const ConnectedMechanicsFixtureCase *fixture_case,
    ConnectedMechanicsDynamicAssembly *assembly);
bool connected_mechanics_sim_fixture_run_assembly(
    const ConnectedMechanicsFixtureCase *fixture_case,
    const ConnectedMechanicsDynamicAssembly *assembly,
    ConnectedMechanicsFixtureRun *run);
bool connected_mechanics_sim_fixture_run_world_assembly(
    const ConnectedMechanicsFixtureCase *fixture_case,
    const ConnectedMechanicsDynamicAssembly *assembly,
    ConnectedMechanicsFixtureRun *run,
    ConnectedMechanicsWorldDiagnostics *diagnostics);
bool connected_mechanics_sim_fixture_run_parity(
    const ConnectedMechanicsFixtureCase *fixture_case,
    ConnectedMechanicsFixtureParity *parity);
bool connected_mechanics_sim_fixture_run(
    const ConnectedMechanicsFixtureCase *fixture_case,
    ConnectedMechanicsFixtureRun *run);
bool connected_mechanics_sim_fixture_run_repeat(
    const ConnectedMechanicsFixtureCase *fixture_case,
    ConnectedMechanicsFixtureRun *run);
bool connected_mechanics_sim_fixture_values_close(
    double actual,
    double expected,
    double absolute_tolerance,
    double relative_tolerance);
const char *connected_mechanics_sim_fixture_run_code_name(ConnectedMechanicsFixtureRunCode code);
const char *connected_mechanics_sim_fixture_terminal_name(ConnectedMechanicsFixtureTerminal terminal);

#endif
