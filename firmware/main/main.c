/* The control task of the body: one task, period CONFIG_BRODY_CONTROL_PERIOD_MS (20 ms), that runs the body's step.
 * The machine under the body (brody_machine, body/include/brody/msg.h) is made here of six functions:
 *   now_us   the chip's clock (esp_timer)           power  one pin (CONFIG_BRODY_POWER_GPIO)
 *   bus_send / bus_recv   stubs (bus_port.h)         send   a short log line, rate limited
 *   sense    stub: no sensors
 * With no answer on the buses the body stays at rest; every message it sends is logged. */
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "brody/body.h"
#include "bus_port.h"
#include "net.h"
#include "server.h"

#define PERIOD_US ((uint64_t)CONFIG_BRODY_CONTROL_PERIOD_MS * 1000u)
#define LOG_MIN_INTERVAL_US 500000u /* at most one line of the body's messages in this time */
#define STATS_INTERVAL_US 5000000u

static const char *TAG = "brody";

static brody_body body; /* static: the body is large and the task's stack is not */
static SemaphoreHandle_t body_lock; /* around brody_body_run (here) and brody_body_push (the server): see server.c */

typedef struct {
    uint64_t last_log_us;
    uint32_t suppressed;
} send_state;

static uint64_t m_now_us(void *user)
{
    (void)user;
    return (uint64_t)esp_timer_get_time();
}

static void m_power(void *user, int on)
{
    (void)user;
    gpio_set_level(CONFIG_BRODY_POWER_GPIO, on ? 1 : 0);
    ESP_LOGI(TAG, "power %s (gpio %d)", on ? "on" : "off", CONFIG_BRODY_POWER_GPIO);
}

static void m_bus_send(void *user, int bus, const uint8_t *data, size_t len)
{
    (void)user;
    bus_port_send(bus, data, len);
}

static size_t m_bus_recv(void *user, int bus, uint8_t *out, size_t max)
{
    (void)user;
    return bus_port_recv(bus, out, max);
}

/* Every message goes to the server (to the clients that said hello) and, one line at most every half second, to the
 * console. It is called inside brody_body_run, or inside a push: it must not wait. */
static void m_send(void *user, const brody_msg_out *msg)
{
    send_state *s = user;
    brody_server_post(msg);
    uint64_t now = (uint64_t)esp_timer_get_time();
    if (s->last_log_us != 0 && now - s->last_log_us < LOG_MIN_INTERVAL_US) {
        s->suppressed++;
        return;
    }
    s->last_log_us = now;
    ESP_LOGI(TAG, "msg kind=%d state=%d moving=%d fault=%d event=%d servo=%d bus=%d overruns=%" PRIu32 " (+%" PRIu32 " not shown)",
             msg->kind, msg->state, msg->moving, msg->fault, msg->event, msg->servo, msg->bus, msg->overruns,
             s->suppressed);
    s->suppressed = 0;
}

/* No sensors: the body then behaves as if it had none (the latest readings stay zero, with no sample). */
static void m_sense(void *user, brody_sense *out)
{
    (void)user;
    memset(out, 0, sizeof *out);
}

static void control_task(void *arg)
{
    (void)arg;
    uint32_t overruns = 0;
    uint64_t last_stats_us = 0;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(CONFIG_BRODY_CONTROL_PERIOD_MS);

    for (;;) {
        uint64_t t0 = (uint64_t)esp_timer_get_time();
        xSemaphoreTake(body_lock, portMAX_DELAY);
        (void)brody_body_run(&body); /* the body is called every period, whatever it asks for */
        xSemaphoreGive(body_lock);
        uint64_t t1 = (uint64_t)esp_timer_get_time();
        /* An overrun: the step took more than a period, or the task woke later than the tick it was due. */
        BaseType_t on_time = xTaskDelayUntil(&last_wake, period_ticks);
        if (t1 - t0 > PERIOD_US || on_time == pdFALSE) {
            overruns++;
            ESP_LOGW(TAG, "overrun %" PRIu32 ": the step took %" PRIu32 " us%s", overruns, (uint32_t)(t1 - t0),
                     on_time == pdFALSE ? ", woke late" : "");
        }
        if (t1 - last_stats_us >= STATS_INTERVAL_US) {
            const brody_legs_status *st = brody_body_status(&body);
            last_stats_us = t1;
            uint32_t httpd_free, pump_free;
            brody_server_stacks(&httpd_free, &pump_free);
            ESP_LOGI(TAG, "state=%d cycles=%" PRIu32 " overruns=%" PRIu32 " (body counts %" PRIu32 ") bus tx A=%" PRIu32 " B=%" PRIu32 " bytes, no answers; clients=%d lost=%" PRIu32 " stack free: control=%u httpd=%" PRIu32 " pump=%" PRIu32,
                     (int)st->state, st->cycles, overruns, st->overruns, bus_port_sent(0), bus_port_sent(1),
                     brody_server_clients(), brody_server_dropped(), (unsigned)uxTaskGetStackHighWaterMark(NULL), httpd_free,
                     pump_free);
        }
    }
}

void app_main(void)
{
    static send_state ss;
    brody_machine m;
    memset(&m, 0, sizeof m);
    m.user = &ss;
    m.bus_send = m_bus_send;
    m.bus_recv = m_bus_recv;
    m.now_us = m_now_us;
    m.power = m_power;
    m.send = m_send;
    m.sense = m_sense;

    gpio_config_t io = {
        .pin_bit_mask = 1ull << CONFIG_BRODY_POWER_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    gpio_set_level(CONFIG_BRODY_POWER_GPIO, 0); /* the servos are off until the body asks */

    brody_body_init(&body, &m);
    ESP_LOGI(TAG, "body %s, control period %d ms", brody_body_version(), CONFIG_BRODY_CONTROL_PERIOD_MS);
    body_lock = xSemaphoreCreateMutex();
    configASSERT(body_lock != NULL);
    /* The server before the control task: no message of the body is posted before it listens (and with no token it does not
     * start, and neither does the network: the body then has no way to be reached, which is the point). */
    if (strlen(CONFIG_BRODY_TOKEN) > 0) {
        brody_net_start();
        (void)brody_server_start(&body, body_lock, CONFIG_BRODY_TOKEN, CONFIG_BRODY_NAME);
    } else {
        ESP_LOGE(TAG, "no network and no server: CONFIG_BRODY_TOKEN is empty (no robot with a default password)");
    }
    xTaskCreate(control_task, "control", 8192, NULL, configMAX_PRIORITIES - 2, NULL);
}
