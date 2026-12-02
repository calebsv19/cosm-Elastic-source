#include "connected_mechanics_sim/mechanics/mechanics_scalable_world.h"
#include "test_support/test_harness.h"
#include <stdlib.h>
#include <string.h>

/* Only the checkpoint translation unit is compiled with calloc renamed. The
 * production allocator and ABI have no test hook. */
static int allocations_until_failure = -1;
void *cms_test_checkpoint_calloc(size_t count, size_t size);
void *cms_test_checkpoint_calloc(size_t count, size_t size) {
    if (allocations_until_failure == 0) return NULL;
    if (allocations_until_failure > 0) --allocations_until_failure;
    return calloc(count, size);
}
static void allocation_failures(CmsTestSuite *suite) {
    ConnectedMechanicsScalableClothWorld world, before;
    ConnectedMechanicsScalableClothSource source, replacement;
    connected_mechanics_sim_scalable_cloth_world_init(&world);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_preset_at(0u, &source));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_preset_at(1u, &replacement));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_world_compile(&source, &world));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_world_step(&world, 1.0/480.0));
    before = world;
    uint64_t digest = connected_mechanics_sim_scalable_cloth_world_state_digest(&world);
    for (int failure = 0; failure < 2; ++failure) {
        allocations_until_failure = failure;
        CMS_TEST_CHECK(suite, !connected_mechanics_sim_scalable_cloth_world_compile(&replacement, &world));
        CMS_TEST_CHECK(suite, memcmp(&world, &before, sizeof(world)) == 0 &&
            connected_mechanics_sim_scalable_cloth_world_state_digest(&world) == digest);
    }
    allocations_until_failure = -1;
    CMS_TEST_CHECK(suite, connected_mechanics_sim_scalable_cloth_world_compile(&replacement, &world));
    CMS_TEST_CHECK(suite, world.step_count == 0u && world.source.scene_id[0] != '\0');
    connected_mechanics_sim_scalable_cloth_world_destroy(&world);
    connected_mechanics_sim_scalable_cloth_world_destroy(&world);
}
int main(void) {
    CmsTestSuite suite;
    cms_test_suite_init(&suite, "CMS P1 checkpoint allocation contracts");
    allocation_failures(&suite);
    return cms_test_suite_finish(&suite);
}
