#include <stdio.h>
#include <string.h>

#include "brody/bus.h"

int main(void)
{
    if (strcmp(brody_bus_version(), "0.0.0") != 0) {
        printf("bus_smoke: FAIL\n");
        return 1;
    }
    printf("bus_smoke: PASS\n");
    return 0;
}
