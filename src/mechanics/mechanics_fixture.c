#include "connected_mechanics_sim/mechanics/mechanics_fixture.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static const ConnectedMechanicsFixtureCase fixture_cases[] = {
    {
        "k0_vertical_spring_weight",
        "vertical_spring_weight_v1",
        24u,
        4u,
        1.0 / 120.0,
        1e-10,
        1e-9,
        {
            0.2,
            24.368896757374205,
            0.22359220764443455,
            8.6949504554601464,
            1u,
            0.57510946584404299,
            -0.62319672553084215,
            0u,
            0.22359220764443455,
            8.6949504554601464
        }
    },
    {
        "k0_two_mass_chain",
        "two_mass_chain_v1",
        24u,
        4u,
        1.0 / 120.0,
        1e-10,
        1e-9,
        {
            0.2,
            32.745064814760873,
            0.33047993353546845,
            11.59946446213063,
            2u,
            0.24647471738831606,
            -0.66900176890170471,
            1u,
            0.12165159539100379,
            3.5931442110643861
        }
    }
};

static void set_failure(ConnectedMechanicsFixtureRun *run,
                        ConnectedMechanicsFixtureRunCode code,
                        const char *message) {
    if (run == NULL) return;
    run->code = code;
    run->terminal = CONNECTED_MECHANICS_FIXTURE_TERMINAL_REJECTED;
    run->accepted = false;
    (void)snprintf(run->message, sizeof(run->message), "%s", message);
}

static bool finite_measurements(const ConnectedMechanicsRuntimeMeasurementState *measurements) {
    return measurements != NULL &&
        isfinite(measurements->simulation_time_s) &&
        isfinite(measurements->kinetic_energy_j) &&
        isfinite(measurements->potential_energy_j) &&
        isfinite(measurements->total_energy_j) &&
        isfinite(measurements->maximum_extension_m) &&
        isfinite(measurements->peak_extension_m) &&
        isfinite(measurements->maximum_force_n) &&
        isfinite(measurements->peak_force_n);
}

static bool capture_tick(const ConnectedMechanicsDynamicAssembly *assembly,
                         const ConnectedMechanicsDynamicRuntime *runtime,
                         uint32_t tick_index,
                         ConnectedMechanicsFixtureTickEvidence *evidence) {
    size_t index;
    bool limit_exceeded = false;
    if (assembly == NULL || runtime == NULL || evidence == NULL) return false;
    memset(evidence, 0, sizeof(*evidence));
    evidence->tick_index = tick_index;
    evidence->node_count = assembly->node_count;
    evidence->node_capacity = CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY;
    evidence->connector_count = assembly->connector_count;
    evidence->connector_capacity = CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY;
    evidence->measurements = runtime->measurements;
    evidence->finite = finite_measurements(&runtime->measurements);
    for (index = 0u; index < assembly->node_count; ++index) {
        evidence->nodes[index] = runtime->nodes[index];
        evidence->finite = evidence->finite &&
            isfinite(runtime->nodes[index].position_x_m) &&
            isfinite(runtime->nodes[index].position_y_m) &&
            isfinite(runtime->nodes[index].velocity_x_m_per_s) &&
            isfinite(runtime->nodes[index].velocity_y_m_per_s);
    }
    for (index = 0u; index < assembly->connector_count; ++index) {
        const ConnectedMechanicsRuntimeConstraintState *constraint =
            &runtime->constraints[index];
        evidence->constraints[index] = *constraint;
        evidence->finite = evidence->finite &&
            isfinite(constraint->length_m) && isfinite(constraint->extension_m) &&
            isfinite(constraint->relative_speed_m_per_s) &&
            isfinite(constraint->spring_force_n) &&
            isfinite(constraint->damping_force_n);
        limit_exceeded = limit_exceeded || constraint->limit_exceeded;
    }
    if (!evidence->finite) {
        evidence->terminal = CONNECTED_MECHANICS_FIXTURE_TERMINAL_NUMERIC_FAILURE;
    } else if (limit_exceeded) {
        evidence->terminal = CONNECTED_MECHANICS_FIXTURE_TERMINAL_LIMIT_EXCEEDED;
    } else if (runtime->measurements.settled) {
        evidence->terminal = CONNECTED_MECHANICS_FIXTURE_TERMINAL_SETTLED;
    } else {
        evidence->terminal = CONNECTED_MECHANICS_FIXTURE_TERMINAL_RUNNING;
    }
    return evidence->finite && !limit_exceeded;
}

static uint64_t hash_bytes(uint64_t hash, const void *data, size_t size) {
    const unsigned char *bytes = data;
    size_t index;
    for (index = 0u; index < size; ++index) {
        hash ^= (uint64_t)bytes[index];
        hash *= UINT64_C(1099511628211);
    }
    return hash;
}

static uint64_t run_digest(const ConnectedMechanicsFixtureRun *run) {
    uint64_t hash = UINT64_C(14695981039346656037);
    size_t tick_index;
    if (run == NULL) return 0u;
    hash = hash_bytes(hash, run->case_id, strlen(run->case_id) + 1u);
    hash = hash_bytes(hash, run->fixture_id, strlen(run->fixture_id) + 1u);
    hash = hash_bytes(hash, &run->node_count, sizeof(run->node_count));
    hash = hash_bytes(hash, &run->connector_count, sizeof(run->connector_count));
    hash = hash_bytes(hash, &run->evidence_count, sizeof(run->evidence_count));
    for (tick_index = 0u; tick_index < run->evidence_count; ++tick_index) {
        const ConnectedMechanicsFixtureTickEvidence *tick = &run->evidence[tick_index];
        size_t index;
        hash = hash_bytes(hash, &tick->tick_index, sizeof(tick->tick_index));
        for (index = 0u; index < tick->node_count; ++index) {
            hash = hash_bytes(hash, &tick->nodes[index], sizeof(tick->nodes[index]));
        }
        for (index = 0u; index < tick->connector_count; ++index) {
            hash = hash_bytes(hash, &tick->constraints[index], sizeof(tick->constraints[index]));
        }
        hash = hash_bytes(hash, &tick->measurements, sizeof(tick->measurements));
        hash = hash_bytes(hash, &tick->terminal, sizeof(tick->terminal));
        hash = hash_bytes(hash, &tick->finite, sizeof(tick->finite));
    }
    return hash;
}

bool connected_mechanics_sim_fixture_values_close(
    double actual,
    double expected,
    double absolute_tolerance,
    double relative_tolerance) {
    double scale;
    double limit;
    if (!isfinite(actual) || !isfinite(expected) ||
        !isfinite(absolute_tolerance) || !isfinite(relative_tolerance) ||
        absolute_tolerance < 0.0 || relative_tolerance < 0.0 ||
        (absolute_tolerance == 0.0 && relative_tolerance == 0.0)) return false;
    scale = fmax(fabs(actual), fabs(expected));
    limit = absolute_tolerance + relative_tolerance * scale;
    return fabs(actual - expected) <= limit;
}

static bool matches_expected(const ConnectedMechanicsFixtureCase *fixture_case,
                             const ConnectedMechanicsFixtureRun *run) {
    const ConnectedMechanicsFixtureTickEvidence *final_tick;
    const ConnectedMechanicsFixtureExpected *expected;
    double connector_force;
    if (fixture_case == NULL || run == NULL || run->evidence_count == 0u) return false;
    expected = &fixture_case->expected;
    if (expected->focus_node_index >= run->node_count ||
        expected->focus_connector_index >= run->connector_count) return false;
    final_tick = &run->evidence[run->evidence_count - 1u];
    connector_force = final_tick->constraints[expected->focus_connector_index].spring_force_n +
        final_tick->constraints[expected->focus_connector_index].damping_force_n;
#define EXPECTED_CLOSE(actual_value, expected_value) \
    connected_mechanics_sim_fixture_values_close( \
        (actual_value), (expected_value), fixture_case->absolute_tolerance, \
        fixture_case->relative_tolerance)
    return EXPECTED_CLOSE(final_tick->measurements.simulation_time_s, expected->final_time_s) &&
        EXPECTED_CLOSE(final_tick->measurements.total_energy_j, expected->final_total_energy_j) &&
        EXPECTED_CLOSE(final_tick->measurements.maximum_extension_m,
                       expected->final_maximum_extension_m) &&
        EXPECTED_CLOSE(final_tick->measurements.maximum_force_n,
                       expected->final_maximum_force_n) &&
        EXPECTED_CLOSE(final_tick->nodes[expected->focus_node_index].position_y_m,
                       expected->focus_position_y_m) &&
        EXPECTED_CLOSE(final_tick->nodes[expected->focus_node_index].velocity_y_m_per_s,
                       expected->focus_velocity_y_m_per_s) &&
        EXPECTED_CLOSE(final_tick->constraints[expected->focus_connector_index].extension_m,
                       expected->focus_extension_m) &&
        EXPECTED_CLOSE(connector_force, expected->focus_combined_force_n);
#undef EXPECTED_CLOSE
}

size_t connected_mechanics_sim_fixture_case_count(void) {
    return sizeof(fixture_cases) / sizeof(fixture_cases[0]);
}

const ConnectedMechanicsFixtureCase *connected_mechanics_sim_fixture_case_at(size_t index) {
    return index < connected_mechanics_sim_fixture_case_count() ? &fixture_cases[index] : NULL;
}

const ConnectedMechanicsFixtureCase *connected_mechanics_sim_fixture_case_find(const char *case_id) {
    size_t index;
    if (case_id == NULL) return NULL;
    for (index = 0u; index < connected_mechanics_sim_fixture_case_count(); ++index) {
        if (strcmp(fixture_cases[index].case_id, case_id) == 0) return &fixture_cases[index];
    }
    return NULL;
}

bool connected_mechanics_sim_fixture_seed(
    const ConnectedMechanicsFixtureCase *fixture_case,
    ConnectedMechanicsDynamicAssembly *assembly) {
    if (fixture_case == NULL || assembly == NULL) return false;
    if (strcmp(fixture_case->fixture_id, "vertical_spring_weight_v1") == 0) {
        return connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(assembly);
    }
    if (strcmp(fixture_case->fixture_id, "two_mass_chain_v1") == 0) {
        return connected_mechanics_sim_dynamic_assembly_seed_two_mass_chain(assembly);
    }
    return false;
}

static bool fixture_run_assembly_engine(
    const ConnectedMechanicsFixtureCase *fixture_case,
    const ConnectedMechanicsDynamicAssembly *assembly,
    bool use_world,
    ConnectedMechanicsFixtureRun *run,
    ConnectedMechanicsWorldDiagnostics *world_diagnostics) {
    ConnectedMechanicsDynamicRuntime runtime;
    ConnectedMechanicsCompiledWorld world;
    ConnectedMechanicsWorldState world_state;
    ConnectedMechanicsWorldScratch world_scratch;
    uint32_t tick_index;
    uint32_t substep;
    double substep_dt;
    if (run == NULL) return false;
    memset(run, 0, sizeof(*run));
    run->node_capacity = CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY;
    run->connector_capacity = CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY;
    run->evidence_capacity = CONNECTED_MECHANICS_FIXTURE_TICK_CAPACITY;
    if (fixture_case == NULL || fixture_case->case_id[0] == '\0' ||
        fixture_case->fixture_id[0] == '\0' || fixture_case->tick_count == 0u ||
        fixture_case->substeps_per_tick == 0u ||
        !isfinite(fixture_case->fixed_dt_seconds) || fixture_case->fixed_dt_seconds <= 0.0 ||
        !connected_mechanics_sim_fixture_values_close(
            0.0, 0.0, fixture_case->absolute_tolerance,
            fixture_case->relative_tolerance)) {
        set_failure(run, CONNECTED_MECHANICS_FIXTURE_RUN_INVALID_CASE, "invalid fixture case");
        return false;
    }
    (void)snprintf(run->case_id, sizeof(run->case_id), "%s", fixture_case->case_id);
    (void)snprintf(run->fixture_id, sizeof(run->fixture_id), "%s", fixture_case->fixture_id);
    if (fixture_case->tick_count > CONNECTED_MECHANICS_FIXTURE_TICK_CAPACITY) {
        set_failure(run, CONNECTED_MECHANICS_FIXTURE_RUN_CAPACITY_EXCEEDED,
                    "fixture tick capacity exceeded");
        return false;
    }
    if (!connected_mechanics_sim_dynamic_assembly_validate(assembly) ||
        strcmp(assembly->fixture_id, fixture_case->fixture_id) != 0) {
        set_failure(run, CONNECTED_MECHANICS_FIXTURE_RUN_INVALID_ASSEMBLY,
                    "fixture assembly rejected");
        return false;
    }
    run->node_count = assembly->node_count;
    run->connector_count = assembly->connector_count;
    if ((use_world && !connected_mechanics_sim_world_runtime_reset(
            assembly, &world, &world_state, &world_scratch, &runtime,
            world_diagnostics)) ||
        (!use_world && !connected_mechanics_sim_dynamic_runtime_reset(assembly, &runtime))) {
        set_failure(run, CONNECTED_MECHANICS_FIXTURE_RUN_NUMERIC_FAILURE,
                    "fixture reset failed");
        return false;
    }
    substep_dt = fixture_case->fixed_dt_seconds / (double)fixture_case->substeps_per_tick;
    for (tick_index = 0u; tick_index < fixture_case->tick_count; ++tick_index) {
        for (substep = 0u; substep < fixture_case->substeps_per_tick; ++substep) {
            bool advanced = use_world
                ? connected_mechanics_sim_world_step(&world, &world_state, &world_scratch,
                      substep_dt, &runtime, world_diagnostics)
                : connected_mechanics_sim_dynamic_runtime_advance(assembly, &runtime, substep_dt);
            if (!advanced) {
                (void)capture_tick(assembly, &runtime, tick_index + 1u,
                                   &run->evidence[run->evidence_count]);
                run->evidence[run->evidence_count].terminal =
                    CONNECTED_MECHANICS_FIXTURE_TERMINAL_NUMERIC_FAILURE;
                run->evidence_count += 1u;
                run->code = CONNECTED_MECHANICS_FIXTURE_RUN_NUMERIC_FAILURE;
                run->terminal = CONNECTED_MECHANICS_FIXTURE_TERMINAL_NUMERIC_FAILURE;
                (void)snprintf(run->message, sizeof(run->message), "%s",
                               "fixture advance failed");
                return false;
            }
        }
        if (!capture_tick(assembly, &runtime, tick_index + 1u,
                          &run->evidence[run->evidence_count])) {
            run->evidence_count += 1u;
            run->terminal = run->evidence[run->evidence_count - 1u].terminal;
            run->code = run->terminal == CONNECTED_MECHANICS_FIXTURE_TERMINAL_NUMERIC_FAILURE
                ? CONNECTED_MECHANICS_FIXTURE_RUN_NUMERIC_FAILURE
                : CONNECTED_MECHANICS_FIXTURE_RUN_LIMIT_EXCEEDED;
            (void)snprintf(run->message, sizeof(run->message), "%s",
                           run->terminal == CONNECTED_MECHANICS_FIXTURE_TERMINAL_NUMERIC_FAILURE
                               ? "fixture emitted non-finite evidence"
                               : "fixture connector limit exceeded");
            return false;
        }
        run->evidence_count += 1u;
    }
    run->finite = true;
    run->terminal = run->evidence[run->evidence_count - 1u].terminal;
    if (run->terminal == CONNECTED_MECHANICS_FIXTURE_TERMINAL_RUNNING) {
        run->terminal = CONNECTED_MECHANICS_FIXTURE_TERMINAL_HORIZON_REACHED;
        run->evidence[run->evidence_count - 1u].terminal = run->terminal;
    }
    run->expected_match = matches_expected(fixture_case, run);
    run->code = run->expected_match
        ? CONNECTED_MECHANICS_FIXTURE_RUN_OK
        : CONNECTED_MECHANICS_FIXTURE_RUN_EXPECTATION_MISMATCH;
    (void)snprintf(run->message, sizeof(run->message), "%s",
                   run->expected_match ? "ok" : "frozen expectation mismatch");
    run->digest = run_digest(run);
    run->accepted = run->expected_match;
    return run->accepted;
}

bool connected_mechanics_sim_fixture_run_assembly(
    const ConnectedMechanicsFixtureCase *fixture_case,
    const ConnectedMechanicsDynamicAssembly *assembly,
    ConnectedMechanicsFixtureRun *run) {
    return fixture_run_assembly_engine(fixture_case, assembly, false, run, NULL);
}

bool connected_mechanics_sim_fixture_run_world_assembly(
    const ConnectedMechanicsFixtureCase *fixture_case,
    const ConnectedMechanicsDynamicAssembly *assembly,
    ConnectedMechanicsFixtureRun *run,
    ConnectedMechanicsWorldDiagnostics *diagnostics) {
    return fixture_run_assembly_engine(fixture_case, assembly, true, run, diagnostics);
}

bool connected_mechanics_sim_fixture_run(
    const ConnectedMechanicsFixtureCase *fixture_case,
    ConnectedMechanicsFixtureRun *run) {
    ConnectedMechanicsDynamicAssembly assembly;
    if (run == NULL) return false;
    if (!connected_mechanics_sim_fixture_seed(fixture_case, &assembly)) {
        memset(run, 0, sizeof(*run));
        set_failure(run, CONNECTED_MECHANICS_FIXTURE_RUN_INVALID_CASE,
                    "fixture seed failed");
        return false;
    }
    return connected_mechanics_sim_fixture_run_assembly(fixture_case, &assembly, run);
}

bool connected_mechanics_sim_fixture_run_repeat(
    const ConnectedMechanicsFixtureCase *fixture_case,
    ConnectedMechanicsFixtureRun *run) {
    ConnectedMechanicsFixtureRun replay;
    bool first_complete;
    bool replay_complete;
    if (run == NULL) return false;
    (void)connected_mechanics_sim_fixture_run(fixture_case, run);
    (void)connected_mechanics_sim_fixture_run(fixture_case, &replay);
    first_complete = fixture_case != NULL &&
        run->evidence_count == (size_t)fixture_case->tick_count && run->finite;
    replay_complete = fixture_case != NULL &&
        replay.evidence_count == (size_t)fixture_case->tick_count && replay.finite;
    run->exact_replay = first_complete && replay_complete && run->digest == replay.digest &&
        run->evidence_count == replay.evidence_count &&
        memcmp(run->evidence, replay.evidence,
               run->evidence_count * sizeof(run->evidence[0])) == 0;
    if (!run->exact_replay) {
        set_failure(run, CONNECTED_MECHANICS_FIXTURE_RUN_REPLAY_MISMATCH,
                    "exact replay mismatch");
        return false;
    }
    run->accepted = run->expected_match;
    return run->accepted;
}

static bool parity_value(const ConnectedMechanicsFixtureCase *fixture_case,
                         double legacy_value, double world_value,
                         double *maximum_absolute_delta) {
    double delta;
    if (!isfinite(legacy_value) || !isfinite(world_value)) return false;
    delta = fabs(legacy_value - world_value);
    if (delta > *maximum_absolute_delta) *maximum_absolute_delta = delta;
    return connected_mechanics_sim_fixture_values_close(
        world_value, legacy_value, fixture_case->absolute_tolerance,
        fixture_case->relative_tolerance);
}

static bool parity_tick(const ConnectedMechanicsFixtureCase *fixture_case,
                        const ConnectedMechanicsFixtureTickEvidence *legacy,
                        const ConnectedMechanicsFixtureTickEvidence *world,
                        double *maximum_absolute_delta) {
    size_t index;
    const ConnectedMechanicsRuntimeMeasurementState *a = &legacy->measurements;
    const ConnectedMechanicsRuntimeMeasurementState *b = &world->measurements;
    if (legacy->tick_index != world->tick_index ||
        legacy->node_count != world->node_count ||
        legacy->connector_count != world->connector_count ||
        legacy->terminal != world->terminal || legacy->finite != world->finite) return false;
    for (index = 0u; index < legacy->node_count; ++index) {
        const ConnectedMechanicsRuntimeNodeState *left = &legacy->nodes[index];
        const ConnectedMechanicsRuntimeNodeState *right = &world->nodes[index];
        if (!parity_value(fixture_case, left->position_x_m, right->position_x_m, maximum_absolute_delta) ||
            !parity_value(fixture_case, left->position_y_m, right->position_y_m, maximum_absolute_delta) ||
            !parity_value(fixture_case, left->velocity_x_m_per_s, right->velocity_x_m_per_s, maximum_absolute_delta) ||
            !parity_value(fixture_case, left->velocity_y_m_per_s, right->velocity_y_m_per_s, maximum_absolute_delta)) return false;
    }
    for (index = 0u; index < legacy->connector_count; ++index) {
        const ConnectedMechanicsRuntimeConstraintState *left = &legacy->constraints[index];
        const ConnectedMechanicsRuntimeConstraintState *right = &world->constraints[index];
        if (!parity_value(fixture_case, left->length_m, right->length_m, maximum_absolute_delta) ||
            !parity_value(fixture_case, left->extension_m, right->extension_m, maximum_absolute_delta) ||
            !parity_value(fixture_case, left->relative_speed_m_per_s, right->relative_speed_m_per_s, maximum_absolute_delta) ||
            !parity_value(fixture_case, left->spring_force_n, right->spring_force_n, maximum_absolute_delta) ||
            !parity_value(fixture_case, left->damping_force_n, right->damping_force_n, maximum_absolute_delta) ||
            left->limit_exceeded != right->limit_exceeded) return false;
    }
    return parity_value(fixture_case, a->simulation_time_s, b->simulation_time_s, maximum_absolute_delta) &&
        parity_value(fixture_case, a->kinetic_energy_j, b->kinetic_energy_j, maximum_absolute_delta) &&
        parity_value(fixture_case, a->potential_energy_j, b->potential_energy_j, maximum_absolute_delta) &&
        parity_value(fixture_case, a->total_energy_j, b->total_energy_j, maximum_absolute_delta) &&
        parity_value(fixture_case, a->maximum_extension_m, b->maximum_extension_m, maximum_absolute_delta) &&
        parity_value(fixture_case, a->peak_extension_m, b->peak_extension_m, maximum_absolute_delta) &&
        parity_value(fixture_case, a->maximum_force_n, b->maximum_force_n, maximum_absolute_delta) &&
        parity_value(fixture_case, a->peak_force_n, b->peak_force_n, maximum_absolute_delta) &&
        a->settled == b->settled;
}

bool connected_mechanics_sim_fixture_run_parity(
    const ConnectedMechanicsFixtureCase *fixture_case,
    ConnectedMechanicsFixtureParity *parity) {
    ConnectedMechanicsDynamicAssembly assembly;
    ConnectedMechanicsFixtureRun legacy;
    ConnectedMechanicsFixtureRun world;
    size_t tick_index;
    if (parity == NULL) return false;
    memset(parity, 0, sizeof(*parity));
    if (!connected_mechanics_sim_fixture_seed(fixture_case, &assembly)) return false;
    (void)snprintf(parity->case_id, sizeof(parity->case_id), "%s", fixture_case->case_id);
    parity->legacy_accepted = connected_mechanics_sim_fixture_run_assembly(
        fixture_case, &assembly, &legacy);
    parity->world_accepted = connected_mechanics_sim_fixture_run_world_assembly(
        fixture_case, &assembly, &world, &parity->world_diagnostics);
    parity->legacy_digest = legacy.digest;
    parity->world_digest = world.digest;
    parity->rollback_available = true;
    if (!parity->legacy_accepted || !parity->world_accepted ||
        legacy.evidence_count != world.evidence_count) return false;
    for (tick_index = 0u; tick_index < legacy.evidence_count; ++tick_index) {
        if (!parity_tick(fixture_case, &legacy.evidence[tick_index],
                         &world.evidence[tick_index],
                         &parity->maximum_absolute_delta)) {
            parity->mismatch_tick_index = tick_index + 1u;
            return false;
        }
        parity->compared_tick_count += 1u;
    }
    parity->within_frozen_tolerance = true;
    return true;
}

const char *connected_mechanics_sim_fixture_run_code_name(ConnectedMechanicsFixtureRunCode code) {
    switch (code) {
        case CONNECTED_MECHANICS_FIXTURE_RUN_OK: return "ok";
        case CONNECTED_MECHANICS_FIXTURE_RUN_INVALID_CASE: return "invalid_case";
        case CONNECTED_MECHANICS_FIXTURE_RUN_INVALID_ASSEMBLY: return "invalid_assembly";
        case CONNECTED_MECHANICS_FIXTURE_RUN_CAPACITY_EXCEEDED: return "capacity_exceeded";
        case CONNECTED_MECHANICS_FIXTURE_RUN_NUMERIC_FAILURE: return "numeric_failure";
        case CONNECTED_MECHANICS_FIXTURE_RUN_EXPECTATION_MISMATCH: return "expectation_mismatch";
        case CONNECTED_MECHANICS_FIXTURE_RUN_REPLAY_MISMATCH: return "replay_mismatch";
        case CONNECTED_MECHANICS_FIXTURE_RUN_LIMIT_EXCEEDED: return "limit_exceeded";
        default: return "unknown";
    }
}

const char *connected_mechanics_sim_fixture_terminal_name(ConnectedMechanicsFixtureTerminal terminal) {
    switch (terminal) {
        case CONNECTED_MECHANICS_FIXTURE_TERMINAL_RUNNING: return "running";
        case CONNECTED_MECHANICS_FIXTURE_TERMINAL_HORIZON_REACHED: return "horizon_reached";
        case CONNECTED_MECHANICS_FIXTURE_TERMINAL_SETTLED: return "settled";
        case CONNECTED_MECHANICS_FIXTURE_TERMINAL_LIMIT_EXCEEDED: return "limit_exceeded";
        case CONNECTED_MECHANICS_FIXTURE_TERMINAL_NUMERIC_FAILURE: return "numeric_failure";
        case CONNECTED_MECHANICS_FIXTURE_TERMINAL_REJECTED: return "rejected";
        default: return "unknown";
    }
}
