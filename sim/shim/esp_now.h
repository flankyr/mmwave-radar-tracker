#pragma once
#include <stdint.h>
#include <string.h>
typedef enum { ESP_NOW_SEND_SUCCESS = 0, ESP_NOW_SEND_FAIL } esp_now_send_status_t;
typedef void (*esp_now_recv_cb_t)(const uint8_t*, const uint8_t*, int);
typedef void (*esp_now_send_cb_t)(const uint8_t*, esp_now_send_status_t);
struct esp_now_peer_info_t { uint8_t peer_addr[6]; uint8_t channel; int ifidx; bool encrypt; };
int esp_now_init();
int esp_now_register_recv_cb(esp_now_recv_cb_t);
int esp_now_register_send_cb(esp_now_send_cb_t);
int esp_now_add_peer(const esp_now_peer_info_t*);
int esp_now_send(const uint8_t* mac, const uint8_t* data, size_t len);
