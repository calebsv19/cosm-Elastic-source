#include "test_harness.h"

#include <stdio.h>

void cms_test_suite_init(CmsTestSuite *suite, const char *name) {
    if (suite == NULL) {
        return;
    }
    suite->name = name != NULL ? name : "unnamed";
    suite->checks = 0U;
    suite->failures = 0U;
    suite->quiet = false;
}

void cms_test_suite_set_quiet(CmsTestSuite *suite, bool quiet) {
    if (suite != NULL) {
        suite->quiet = quiet;
    }
}

bool cms_test_check(
    CmsTestSuite *suite,
    bool condition,
    const char *expression,
    const char *message,
    const char *file,
    int line) {
    if (suite == NULL) {
        return false;
    }

    suite->checks += 1U;
    if (condition) {
        return true;
    }

    suite->failures += 1U;
    if (!suite->quiet) {
        (void)fprintf(
            stderr,
            "FAIL: suite=%s expression=%s message=%s at %s:%d\n",
            suite->name,
            expression != NULL ? expression : "unknown",
            message != NULL ? message : "none",
            file != NULL ? file : "unknown",
            line);
    }
    return false;
}

int cms_test_suite_finish(const CmsTestSuite *suite) {
    if (suite == NULL) {
        return 1;
    }
    if (!suite->quiet) {
        (void)printf(
            "%s: %s checks=%zu failures=%zu\n",
            suite->failures == 0U ? "PASS" : "FAIL",
            suite->name,
            suite->checks,
            suite->failures);
    }
    return suite->failures == 0U ? 0 : 1;
}

