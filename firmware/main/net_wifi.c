/* The network of the board: the Wi-Fi station. The name and the password of the network come from the configuration
 * (CONFIG_BRODY_WIFI_SSID, CONFIG_BRODY_WIFI_PASSWORD: in sdkconfig or sdkconfig.local, neither is committed). When the
 * network goes (the access point is off, the signal is lost) the station tries again, after 1 s, then 2, 4, 8, 10 s
 * between tries, for as long as it takes. NEVER RUN: QEMU has no Wi-Fi, and this file was only built (see README.md). */
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#include "net.h"

static const char *TAG = "brody-net";

#define RETRY_MIN_MS 1000
#define RETRY_MAX_MS 10000

static esp_timer_handle_t retry_timer;
static uint32_t retry_ms = RETRY_MIN_MS;

static void retry(void *arg)
{
    (void)arg;
    esp_err_t e = esp_wifi_connect();
    if (e != ESP_OK) {
        ESP_LOGW(TAG, "esp_wifi_connect: %s", esp_err_to_name(e));
    }
}

static void on_wifi(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    if (id == WIFI_EVENT_STA_START) {
        ESP_LOGI(TAG, "wifi started, connecting to \"%s\"", CONFIG_BRODY_WIFI_SSID);
        retry(NULL);
    } else if (id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *d = data;
        ESP_LOGW(TAG, "wifi lost or not reached (reason %d): trying again in %u ms", d->reason, (unsigned)retry_ms);
        (void)esp_timer_start_once(retry_timer, (uint64_t)retry_ms * 1000u);
        retry_ms = retry_ms * 2 > RETRY_MAX_MS ? RETRY_MAX_MS : retry_ms * 2;
    }
}

static void on_got_ip(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    (void)id;
    const ip_event_got_ip_t *e = data;
    retry_ms = RETRY_MIN_MS;
    ESP_LOGI(TAG, "got address " IPSTR " (netmask " IPSTR ", gateway " IPSTR ")", IP2STR(&e->ip_info.ip),
             IP2STR(&e->ip_info.netmask), IP2STR(&e->ip_info.gw));
}

void brody_net_start(void)
{
    if (CONFIG_BRODY_WIFI_SSID[0] == '\0') {
        ESP_LOGE(TAG, "no network: CONFIG_BRODY_WIFI_SSID is empty (set the name and the password of the network)");
        return;
    }
    esp_err_t e = nvs_flash_init(); /* the radio keeps its calibration there */
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    const esp_timer_create_args_t targs = {.callback = retry, .name = "wifi-retry"};
    ESP_ERROR_CHECK(esp_timer_create(&targs, &retry_timer));
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_got_ip, NULL));

    wifi_config_t cfg;
    memset(&cfg, 0, sizeof cfg);
    strlcpy((char *)cfg.sta.ssid, CONFIG_BRODY_WIFI_SSID, sizeof cfg.sta.ssid);
    strlcpy((char *)cfg.sta.password, CONFIG_BRODY_WIFI_PASSWORD, sizeof cfg.sta.password);
    cfg.sta.threshold.authmode = CONFIG_BRODY_WIFI_PASSWORD[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    cfg.sta.pmf_cfg.capable = true;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE)); /* no modem sleep: it adds up to 100 ms to every message */
    ESP_ERROR_CHECK(esp_wifi_start());
}
