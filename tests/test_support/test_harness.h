#ifndef CONNECTED_MECHANICS_SIM_TEST_HARNESS_H
#define CONNECTED_MECHANICS_SIM_TEST_HARNESS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdlib.h>

/* All invocation-owned filesystem fixtures honor the enclosing sandbox root. */
static inline const char *cms_test_temporary_root(void) {
    const char *root = getenv("TMPDIR");
    return root != NULL && root[0] != '\0' ? root : "/tmp";
}


typedef struct CmsTestSuite {
    const char *name;
    size_t checks;
    size_t failures;
    bool quiet;
} CmsTestSuite;

void cms_test_suite_init(CmsTestSuite *suite, const char *name);
void cms_test_suite_set_quiet(CmsTestSuite *suite, bool quiet);
bool cms_test_check(
    CmsTestSuite *suite,
    bool condition,
    const char *expression,
    const char *message,
    const char *file,
    int line);
int cms_test_suite_finish(const CmsTestSuite *suite);

#define CMS_TEST_CHECK(suite, condition) \
    ((void)cms_test_check( \
        (suite), \
        (condition), \
        #condition, \
        NULL, \
        __FILE__, \
        __LINE__))

#define CMS_TEST_CHECK_MSG(suite, condition, message) \
    ((void)cms_test_check( \
        (suite), \
        (condition), \
        #condition, \
        (message), \
        __FILE__, \
        __LINE__))

#define CMS_TEST_REQUIRE(suite, condition) \
    do { \
        if (!cms_test_check( \
                (suite), \
                (condition), \
                #condition, \
                "required precondition", \
                __FILE__, \
                __LINE__)) { \
            return; \
        } \
    } while (0)

#endif

