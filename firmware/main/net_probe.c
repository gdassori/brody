/* Stage 1 only: a socket on port 8765 that answers one byte, to show from the PC that a connection reaches the chip. */
#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

static void probe_task(void *arg)
{
    (void)arg;
    int ls = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(8765), .sin_addr.s_addr = htonl(INADDR_ANY)};
    bind(ls, (struct sockaddr *)&a, sizeof a);
    listen(ls, 2);
    for (;;) {
        int c = accept(ls, NULL, NULL);
        if (c < 0) {
            continue;
        }
        ESP_LOGI("brody-probe", "connection accepted");
        send(c, "B", 1, 0);
        close(c);
    }
}

void brody_probe_start(void)
{
    xTaskCreate(probe_task, "probe", 3072, NULL, 5, NULL);
}
