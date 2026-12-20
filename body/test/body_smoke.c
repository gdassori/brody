#include <stdio.h>
#include <string.h>

#include "brody/body.h"

int main(void)
{
    if (strcmp(brody_body_version(), "0.0.0") != 0) {
        printf("body_smoke: FAIL\n");
        return 1;
    }
    printf("body_smoke: PASS\n");
    return 0;
}
