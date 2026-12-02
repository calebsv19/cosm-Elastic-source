.DEFAULT_GOAL := all
override SHARED_ROOT := third_party/codework_shared

include make/config.mk
include make/shared.mk
include make/sources.mk
include make/rules-build.mk
include make/rules-shared.mk
include make/rules-runtime.mk
include make/rules-contracts.mk
include make/rules-tests.mk
include make/standalone.mk
