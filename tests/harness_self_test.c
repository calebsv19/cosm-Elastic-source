#include "test_support/test_harness.h"

static void exercise_success_path(CmsTestSuite *suite) {
    CMS_TEST_CHECK(suite, true);
    CMS_TEST_CHECK_MSG(suite, 2 + 2 == 4, "integer equality");
}

int main(void) {
    CmsTestSuite parent;
    CmsTestSuite child;

    cms_test_suite_init(&parent, "CMS-F1 harness self-test");
    exercise_success_path(&parent);

    cms_test_suite_init(&child, "expected failure probe");
    cms_test_suite_set_quiet(&child, true);
    CMS_TEST_CHECK_MSG(&child, false, "intentional failure");
    CMS_TEST_CHECK(&parent, child.checks == 1U);
    CMS_TEST_CHECK(&parent, child.failures == 1U);
    CMS_TEST_CHECK(&parent, cms_test_suite_finish(&child) == 1);

    return cms_test_suite_finish(&parent);
}

