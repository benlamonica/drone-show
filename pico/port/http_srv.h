/*------------------------------------------------------------------------------
* http_srv.h : a very small HTTP/1.0 server on lwIP's raw TCP API
*
* One request per connection. The handler runs in lwIP's context (with the
* lwIP lock held), so it must be quick and must not touch flash: it should
* record what to do and let the main loop do it.
*-----------------------------------------------------------------------------*/
#ifndef HTTP_SRV_H
#define HTTP_SRV_H
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    int         status;      /* 200 if left alone                              */
    const char *ctype;       /* "application/json" if left alone              */
    const char *body;        /* the scratch buffer, or static data             */
    int         len;
    bool        is_static;   /* body is constant data that outlives the reply  */
} http_resp_t;

/* `params` is the query string (GET) or the url-encoded body (POST). */
typedef void (*http_handler_t)(const char *method, const char *path, const char *params,
                               http_resp_t *resp, char *scratch, int scratch_len);

bool http_srv_start(uint16_t port, http_handler_t handler);

/* Streamed request bodies (firmware upload). For a POST to `path`, `begin` is
 * called once the headers are in, with the request's headers (for things like
 * a hash) and Content-Length; it returns NULL to accept or an error string to
 * reject with 400. Body bytes then go to `data` as they arrive, and are NOT
 * acknowledged to TCP until the application calls http_stream_consumed(), so
 * a slow consumer (flash writes) throttles the sender instead of overflowing.
 * `abort` is called if the connection goes away before http_stream_reply().
 * One streamed request at a time. All callbacks run in lwIP's context. */
typedef const char *(*http_stream_begin_t)(const char *headers, long content_length);
typedef void (*http_stream_data_t)(const uint8_t *d, uint16_t n);
typedef void (*http_stream_abort_t)(void);
void http_srv_set_stream(const char *path, http_stream_begin_t begin,
                         http_stream_data_t data, http_stream_abort_t abort);
/* Main loop, with the lwIP lock held: */
void http_stream_consumed(uint32_t n);
void http_stream_reply(int status, const char *json);
bool http_stream_active(void);
/* Read "name=value" from a url-encoded parameter string. */
bool http_param_int(const char *params, const char *name, long *out);
bool http_param_float(const char *params, const char *name, float *out);
#endif
