#ifndef BRODY_SERVER_H
#define BRODY_SERVER_H
/* The server of the body protocol (docs/campaign/body-protocol.md): a WebSocket on port 8765, path `/`, as the
 * transport of the session layer (body/include/brody/session.h). */
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "brody/body.h"
#include "brody/msg.h"

#define BRODY_SERVER_PORT 8765

/* Start the server. `lock` is the mutex that the control task takes around brody_body_run: the server takes it around
 * brody_body_push, the one place where the two tasks meet. Returns 0, or -1 (with the reason in the log) if it did not
 * start: the token is empty or longer than the protocol allows, or a resource is missing. */
int brody_server_start(brody_body *body, SemaphoreHandle_t lock, const char *token, const char *name);

/* The `send` of the machine: a message of the body. Called from the control task (inside brody_body_run) or from the
 * server's own task (inside a push); it never waits and never calls the session layer: the message goes into a queue
 * and the server's task takes it out. A message that finds the queue full is lost and counted. A no-op before start. */
void brody_server_post(const brody_msg_out *msg);

/* Records for the log: messages lost because the queue was full; connections now. */
uint32_t brody_server_dropped(void);
int brody_server_clients(void);
/* The stack that the server's tasks have never used, in bytes (the least free so far). */
void brody_server_stacks(uint32_t *httpd, uint32_t *pump);

#endif
