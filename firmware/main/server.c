/* The server of the body protocol: the transport of the session layer (body/src/session.c) on esp_http_server with
 * WebSocket support. emu/bodyserver.py is the worked example of the same job.
 *
 * Tasks and who calls what:
 *   httpd task  (esp_http_server's own)  the ONLY task that calls the session layer: the handler of a frame, the hook
 *               after the handshake, the hook of a closed socket, and the work that the pump task queues for it
 *               (httpd_queue_work). It also writes every frame to the sockets.
 *   pump task   knows nothing of the layer: it sleeps until a message of the body is posted (or, with texts waiting
 *               for a slow client, 50 ms), and then asks the httpd task to run `work`.
 *   control     the body's task: its `send` (brody_server_post) puts a copy of the message in `outq`, never waits.
 *
 * The lock: the control task holds `lock` while brody_body_run runs; this file holds it while brody_body_push runs
 * (the `push` of the layer, from the httpd task). The mutex gives the holder the priority of the waiter, so the
 * control task is never held back by a lower task for more than the push takes. The server never takes the lock
 * anywhere else and never waits for the control task on any other path.
 *
 * Queues: `outq` holds OUT_QUEUE messages of the body; each connection has a byte ring of CLIENT_QUEUE_BYTES with the
 * texts the layer gave it (a 2-byte length before each). The ring is the queue of the layer's contract: `send` answers
 * FULL when the text does not fit. A text is written to the socket only if the socket can take it (select), so a client
 * that does not read fills its ring, and the layer closes it (telemetry is dropped first). */
#include <errno.h>
#include <string.h>
#include <sys/select.h>

#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

#include "brody/session.h"
#include "server.h"

#define MAX_FRAME 4096            /* a larger frame closes the connection (1009), as the contract says */
#define CLIENT_QUEUE_BYTES 8192
#define OUT_QUEUE 32
#define PUMP_PERIOD_MS 50
#define CLOSE_UNSUPPORTED 1003
#define CLOSE_TOO_BIG 1009
#define CLOSE_TRY_AGAIN 1013
#define MAX_OPEN_SOCKETS 7        /* the most esp_http_server allows with CONFIG_LWIP_MAX_SOCKETS 10: 4 clients, the others are refused at once */

static const char *TAG = "brody-server";

typedef struct {
    int fd;                       /* the socket, -1 if this place is free */
    int closing;                  /* asked to close: nothing more is written */
    uint16_t head, tail, used;    /* the ring: bytes */
    uint8_t buf[CLIENT_QUEUE_BYTES];
} conn;

static struct {
    brody_session session;
    brody_body *body;
    SemaphoreHandle_t lock;
    httpd_handle_t hd;
    QueueHandle_t outq;
    TaskHandle_t pump;
    conn c[BRODY_SESSION_MAX_CLIENTS];
    volatile int ready;           /* set when everything runs: brody_server_post does nothing before */
    volatile int work_pending;
    volatile int backlog;         /* some ring holds texts */
    volatile uint32_t dropped;
    char rx[MAX_FRAME];           /* the frame being read (httpd task only) */
    uint8_t tx[BRODY_CODEC_MAX_OUT];
} S;

/* --- the rings ----------------------------------------------------------------------------------------- */

static void ring_put(conn *c, const void *p, size_t n)
{
    const uint8_t *b = p;
    for (size_t i = 0; i < n; i++) {
        c->buf[c->head] = b[i];
        c->head = (uint16_t)((c->head + 1u) % CLIENT_QUEUE_BYTES);
    }
    c->used = (uint16_t)(c->used + n);
}

static void ring_get(conn *c, void *p, size_t n)
{
    uint8_t *b = p;
    for (size_t i = 0; i < n; i++) {
        b[i] = c->buf[c->tail];
        c->tail = (uint16_t)((c->tail + 1u) % CLIENT_QUEUE_BYTES);
    }
    c->used = (uint16_t)(c->used - n);
}

static void ring_reset(conn *c, int fd)
{
    c->fd = fd;
    c->closing = 0;
    c->head = c->tail = c->used = 0;
}

static int find(int fd)
{
    for (int i = 0; i < BRODY_SESSION_MAX_CLIENTS; i++) {
        if (S.c[i].fd == fd && fd >= 0) {
            return i;
        }
    }
    return -1;
}

/* --- the sockets --------------------------------------------------------------------------------------- */

static int writable(int fd)
{
    fd_set w;
    struct timeval now = {0, 0};
    FD_ZERO(&w);
    FD_SET(fd, &w);
    return select(fd + 1, NULL, &w, NULL, &now) > 0;
}

static void close_payload(uint8_t out[2], int code)
{
    out[0] = (uint8_t)(code >> 8);
    out[1] = (uint8_t)(code & 0xff);
}

/* A close frame with a code, if the socket can take it now (the peer reads the code; if it cannot, the socket is closed
 * all the same). */
static void send_close(int fd, int code)
{
    uint8_t payload[2];
    close_payload(payload, code);
    httpd_ws_frame_t f = {.final = true, .type = HTTPD_WS_TYPE_CLOSE, .payload = payload, .len = sizeof payload};
    if (writable(fd)) {
        (void)httpd_ws_send_frame_async(S.hd, fd, &f);
    }
}

static void shut(int fd, int code)
{
    int cl = find(fd);
    if (cl >= 0) {
        S.c[cl].closing = 1;
    }
    send_close(fd, code);
    httpd_sess_trigger_close(S.hd, fd);
}

static void flush_all(void)
{
    int backlog = 0;
    for (int i = 0; i < BRODY_SESSION_MAX_CLIENTS; i++) {
        conn *c = &S.c[i];
        while (c->fd >= 0 && !c->closing && c->used > 0) {
            if (!writable(c->fd)) {
                break;
            }
            uint16_t len;
            ring_get(c, &len, sizeof len);
            ring_get(c, S.tx, len);
            httpd_ws_frame_t f = {.final = true, .type = HTTPD_WS_TYPE_TEXT, .payload = S.tx, .len = len};
            if (httpd_ws_send_frame_async(S.hd, c->fd, &f) != ESP_OK) {
                ESP_LOGW(TAG, "client %d: a send failed, closing it", i);
                c->closing = 1;
                httpd_sess_trigger_close(S.hd, c->fd);
                break;
            }
        }
        if (c->fd >= 0 && !c->closing && c->used > 0) {
            backlog = 1;
        }
    }
    S.backlog = backlog;
}

/* --- what the session layer asks ---------------------------------------------------------------------- */

static uint64_t op_now_us(void *user)
{
    (void)user;
    return (uint64_t)esp_timer_get_time();
}

static int op_send(void *user, int client, const char *text, size_t len)
{
    (void)user;
    conn *c = &S.c[client];
    if (c->fd < 0 || c->closing || len > BRODY_CODEC_MAX_OUT || c->used + 2u + len > CLIENT_QUEUE_BYTES) {
        return BRODY_SESSION_FULL;
    }
    uint16_t n = (uint16_t)len;
    ring_put(c, &n, sizeof n);
    ring_put(c, text, len);
    return BRODY_SESSION_SENT;
}

static int op_push(void *user, const brody_msg_in *msg)
{
    (void)user;
    xSemaphoreTake(S.lock, portMAX_DELAY);
    int r = brody_body_push(S.body, msg);
    xSemaphoreGive(S.lock);
    return r;
}

static void op_close(void *user, int client)
{
    (void)user;
    conn *c = &S.c[client];
    if (c->fd >= 0 && !c->closing) {
        ESP_LOGW(TAG, "client %d is too slow: closing it (1013)", client);
        shut(c->fd, CLOSE_TRY_AGAIN);
    }
}

/* The messages of the body, in order, to the layer. */
static void drain_out(void)
{
    static brody_msg_out m;
    while (xQueueReceive(S.outq, &m, 0) == pdTRUE) {
        brody_session_out(&S.session, &m);
    }
}

static void settle(void)
{
    drain_out();
    flush_all();
}

/* --- esp_http_server hooks (all run in the httpd task) ----------------------------------------------- */

static esp_err_t after_handshake(httpd_req_t *req)
{
    int fd = httpd_req_to_sockfd(req);
    int cl = brody_session_connect(&S.session);
    if (cl < 0) {
        ESP_LOGW(TAG, "a fifth connection (socket %d): closing it (1013)", fd);
        uint8_t payload[2];
        close_payload(payload, CLOSE_TRY_AGAIN);
        httpd_ws_frame_t f = {.final = true, .type = HTTPD_WS_TYPE_CLOSE, .payload = payload, .len = sizeof payload};
        (void)httpd_ws_send_frame(req, &f);
        return ESP_FAIL;
    }
    ring_reset(&S.c[cl], fd);
    ESP_LOGI(TAG, "client %d connected (socket %d)", cl, fd);
    return ESP_OK;
}

static void on_close(httpd_handle_t hd, int fd)
{
    (void)hd;
    int cl = find(fd);
    if (cl >= 0) {
        S.c[cl].fd = -1;
        brody_session_left(&S.session, cl);
        ESP_LOGI(TAG, "client %d left", cl);
    }
    close(fd);
}

static esp_err_t on_frame(httpd_req_t *req)
{
    int fd = httpd_req_to_sockfd(req);
    int cl = find(fd);
    httpd_ws_frame_t pkt;
    memset(&pkt, 0, sizeof pkt);
    esp_err_t r = httpd_ws_recv_frame(req, &pkt, 0);
    if (r != ESP_OK || cl < 0) {
        return ESP_FAIL;
    }
    if (pkt.len > MAX_FRAME) {
        ESP_LOGW(TAG, "client %d: a frame of %u bytes: closing it (1009)", cl, (unsigned)pkt.len);
        shut(fd, CLOSE_TOO_BIG);
        return ESP_OK;
    }
    if (pkt.fragmented) {
        ESP_LOGW(TAG, "client %d: a fragmented message: closing it (1003)", cl);
        shut(fd, CLOSE_UNSUPPORTED);
        return ESP_OK;
    }
    if (pkt.len > 0) {
        pkt.payload = (uint8_t *)S.rx;
        if (httpd_ws_recv_frame(req, &pkt, pkt.len) != ESP_OK) {
            return ESP_FAIL;
        }
    }
    if (pkt.type == HTTPD_WS_TYPE_BINARY) {
        brody_session_binary(&S.session, cl);
    } else if (pkt.type == HTTPD_WS_TYPE_TEXT) {
        brody_session_text(&S.session, cl, S.rx, pkt.len);
    }
    settle();
    return ESP_OK;
}

static void work(void *arg)
{
    (void)arg;
    S.work_pending = 0;
    settle();
}

/* --- the pump task ------------------------------------------------------------------------------------- */

static void pump_task(void *arg)
{
    (void)arg;
    uint32_t reported = 0;
    for (;;) {
        uint32_t woken = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(PUMP_PERIOD_MS));
        if ((woken || S.backlog) && !S.work_pending) {
            S.work_pending = 1;
            if (httpd_queue_work(S.hd, work, NULL) != ESP_OK) {
                S.work_pending = 0;
            }
        }
        if (S.dropped != reported) {
            reported = S.dropped;
            ESP_LOGW(TAG, "%u messages of the body lost: the queue to the server was full", (unsigned)reported);
        }
    }
}

void brody_server_post(const brody_msg_out *msg)
{
    if (!S.ready) {
        return;
    }
    if (xQueueSend(S.outq, msg, 0) != pdTRUE) {
        S.dropped++;
    }
    xTaskNotifyGive(S.pump);
}

uint32_t brody_server_dropped(void)
{
    return S.dropped;
}

int brody_server_clients(void)
{
    int n = 0;
    for (int i = 0; i < BRODY_SESSION_MAX_CLIENTS; i++) {
        n += S.c[i].fd >= 0;
    }
    return n;
}

void brody_server_stacks(uint32_t *httpd, uint32_t *pump)
{
    TaskHandle_t h = xTaskGetHandle("httpd");
    *httpd = h ? (uint32_t)uxTaskGetStackHighWaterMark(h) : 0;
    *pump = S.pump ? (uint32_t)uxTaskGetStackHighWaterMark(S.pump) : 0;
}

int brody_server_start(brody_body *body, SemaphoreHandle_t lock, const char *token, const char *name)
{
    if (token == NULL || token[0] == '\0') {
        ESP_LOGE(TAG, "the server does not start: CONFIG_BRODY_TOKEN is empty (no robot with a default password; "
                      "set a token in the configuration)");
        return -1;
    }
    memset(&S, 0, sizeof S);
    S.body = body;
    S.lock = lock;
    for (int i = 0; i < BRODY_SESSION_MAX_CLIENTS; i++) {
        S.c[i].fd = -1;
    }
    brody_session_ops ops = {.now_us = op_now_us, .send = op_send, .push = op_push, .close = op_close};
    if (brody_session_init(&S.session, &ops, token, name) != 0) {
        ESP_LOGE(TAG, "the server does not start: the token is longer than %d characters", BRODY_CODEC_TOKEN_MAX);
        return -1;
    }
    S.outq = xQueueCreate(OUT_QUEUE, sizeof(brody_msg_out));
    if (S.outq == NULL) {
        ESP_LOGE(TAG, "the server does not start: no memory for its queue");
        return -1;
    }

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = BRODY_SERVER_PORT;
    cfg.stack_size = 6144;
    cfg.max_open_sockets = MAX_OPEN_SOCKETS;
    cfg.max_uri_handlers = 1;
    cfg.lru_purge_enable = false;          /* a fifth connection is refused (1013), no live client is pushed out */
    cfg.recv_wait_timeout = 5;
    cfg.send_wait_timeout = 2;
    cfg.keep_alive_enable = true;          /* a peer that went away without closing is found in 25 s, and its place freed */
    cfg.keep_alive_idle = 10;
    cfg.keep_alive_interval = 5;
    cfg.keep_alive_count = 3;
    cfg.close_fn = on_close;
    if (httpd_start(&S.hd, &cfg) != ESP_OK) {
        ESP_LOGE(TAG, "the server does not start: httpd_start failed");
        return -1;
    }
    static const httpd_uri_t uri = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = on_frame,
        .is_websocket = true,
        .ws_post_handshake_cb = after_handshake,
    };
    if (httpd_register_uri_handler(S.hd, &uri) != ESP_OK) {
        ESP_LOGE(TAG, "the server does not start: the path / was not registered");
        return -1;
    }
    if (xTaskCreate(pump_task, "pump", 3072, NULL, 5, &S.pump) != pdPASS) {
        ESP_LOGE(TAG, "the server does not start: no memory for its task");
        return -1;
    }
    S.ready = 1;
    ESP_LOGI(TAG, "listening on port %d, path /, up to %d clients", BRODY_SERVER_PORT, BRODY_SESSION_MAX_CLIENTS);
    return 0;
}
