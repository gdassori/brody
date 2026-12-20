#include <stdio.h>
#include <string.h>

#include "brody/core.h"

int main(void)
{
    if (strcmp(brody_core_version(), "0.0.0") != 0) {
        printf("core_smoke: FAIL\n");
        return 1;
    }
    printf("core_smoke: PASS\n");
    return 0;
}
