/* Runs the tests of tests.def one after the other, each in a task with a large stack, and ends with
 * `brody tests: N passed, M failed`. Each test prints its own `<name>: PASS` line; a test returns non-zero on failure. */
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define T(lib, file, name) int brody_test_##lib##_##file(void);
#include "../tests.def"
#undef T

typedef struct {
    const char *name;
    int (*fn)(void);
} test_entry;

static const test_entry tests[] = {
#define T(lib, file, name) {#lib "/" #file, brody_test_##lib##_##file},
#include "../tests.def"
#undef T
};

static void run_all(void *arg)
{
    int passed = 0, failed = 0;
    (void)arg;
    for (unsigned i = 0; i < sizeof tests / sizeof tests[0]; i++) {
        int rc;
        printf("brody test start: %s\n", tests[i].name);
        fflush(stdout);
        rc = tests[i].fn();
        if (rc == 0) {
            passed++;
        } else {
            failed++;
            printf("brody test failed: %s (returned %d)\n", tests[i].name, rc);
        }
        fflush(stdout);
    }
    printf("brody tests: %d passed, %d failed\n", passed, failed);
    fflush(stdout);
    vTaskDelete(NULL);
}

void app_main(void)
{
    xTaskCreate(run_all, "tests", 65536, NULL, 5, NULL);
}
