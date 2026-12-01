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
/* Read "name=value" from a url-encoded parameter string. */
bool http_param_int(const char *params, const char *name, long *out);
bool http_param_float(const char *params, const char *name, float *out);
#endif
