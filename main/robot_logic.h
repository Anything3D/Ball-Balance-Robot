#pragma once
#include "esp_http_server.h"
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
void robot_logic_init(void);
void robot_logic_register_http_handlers(httpd_handle_t server);
void process_vision_frame(const uint8_t *fb,size_t len,int width,int height,uint32_t format);
const uint8_t *robot_logic_get_sample_buf(void);
bool robot_logic_should_encode_preview(void);
void robot_logic_update_jpeg(const uint8_t *data, size_t size);
void robot_camera_error(const char *message);
static inline esp_err_t robot_unavailable(httpd_req_t *r,const char *message){
    httpd_resp_set_status(r,"503 Service Unavailable");
    httpd_resp_set_type(r,"text/plain");
    return httpd_resp_send(r,message,HTTPD_RESP_USE_STRLEN);
}
