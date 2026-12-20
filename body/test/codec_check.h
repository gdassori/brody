/* The checks of the codec tests (it needs no machine, so not the harness of the other tests of the body). */
#ifndef BRODY_CODEC_TEST_CHECK_H
#define BRODY_CODEC_TEST_CHECK_H

#include <stdio.h>
#include <string.h>

static int failures;

#define CHECK(cond)                                                                                  \
    do {                                                                                             \
        if (!(cond)) {                                                                               \
            printf("%s:%d: check failed: %s\n", __FILE__, __LINE__, #cond);                          \
            failures++;                                                                              \
        }                                                                                            \
    } while (0)

#define EQ(a, b) CHECK((long long)(a) == (long long)(b))

#endif
