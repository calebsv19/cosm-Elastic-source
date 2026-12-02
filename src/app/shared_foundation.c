#include "connected_mechanics_sim/app/shared_foundation.h"

#include "core_base.h"

#include <string.h>

uint64_t connected_mechanics_sim_shared_foundation_id(void) {
    static const char key[] = CONNECTED_MECHANICS_SHARED_FOUNDATION_KEY;
    return core_hash64_fnv1a(key, strlen(key));
}
