#include <stdlib.h>
#include <string.h>

#include "app/settings.h"
#include "check.h"

void test_settings(void) {
    unsetenv("KA_IR");
    CHECK(env_int("KA_IR", 2) == 2);           // unset: the default
    setenv("KA_IR", "", 1);
    CHECK(env_int("KA_IR", 2) == 2);           // empty: the default too
    CHECK(env_str("KA_IR") == NULL);
    setenv("KA_IR", "0", 1);
    CHECK(env_int("KA_IR", 2) == 0);
    setenv("KA_DUMP", "/tmp/x", 1);
    CHECK(env_str("KA_DUMP") && !strcmp(env_str("KA_DUMP"), "/tmp/x"));
    setenv("KA_NOT_A_SETTING", "1", 1);
    // Pruned env overrides (run 97): named, ignored, revive nothing.
    CHECK(settings_pruned_env("KA_RDO_SKIP"));
    CHECK(settings_pruned_env("KA_LOOP_FILTER_OFF"));
    CHECK(settings_pruned_env("KA_STRIP_SHAPE"));
    CHECK(settings_pruned_env("KA_STRIP_GEOM"));
    CHECK(settings_pruned_env("KA_SEARCH_PRUNE"));
    CHECK(settings_pruned_env("KA_STRIP_OVERLAP"));
    CHECK(settings_pruned_env("KA_CHROMA_QP"));
    CHECK(!settings_pruned_env("KA_EARLY_STRIP_FRAC"));
    CHECK(!settings_pruned_env("KA_IR"));
    setenv("KA_STRIP_GEOM", "2", 1);
    settings_log();                            // names them, and does not stop
    unsetenv("KA_IR"); unsetenv("KA_DUMP"); unsetenv("KA_NOT_A_SETTING");
    unsetenv("KA_STRIP_GEOM");
}
