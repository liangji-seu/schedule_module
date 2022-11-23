#ifndef CALLBELL_H
#define CALLBELL_H

#include "esp_now.h"
#include "espnow_doorbell.h"

/* device id of callbell */
#define CALLBELL_DEV_ID                 (0x41)
/* device id offset in register packet: AA AA ... DEV_ID ... 55 55 */
#define CALLBELL_DEV_ID_INDEX           (9)
#define CALLBELL_TOPIC_INDEX            (10)

/* topic of app data */
#define CALLBELL_TOPIC_CONTROL          (0x1d)
#define CALLBELL_TOPIC_ACK              (0x1e)
#define CALLBELL_TOPIC_REGISTER         (0x20)

/* cmd_type of app data */
#define CALLBELL_CMD_TYPE_PROP          (0x00)

/* cmd of app data */
#define CALLBELL_CMD_READ               (0x00)
#define CALLBELL_CMD_WRITE              (0x01)
#define CALLBELL_CMD_REPLY              (0x02)

/* status of app data */
#define CALLBELL_STATUS_DEFAULT         (0x00)

/* device type of app data */
#define CALLBELL_DEV_TYPE_GATEWAY       (0x00)
#define CALLBELL_DEV_TYPE_REPEATER      (0x01)
#define CALLBELL_DEV_TYPE_SCHEDULE      (0x02)

#define CALLBELL_DEV_NUM_MAX            (20)
#define CALLBELL_REGISTER_INTERVAL_MS   (2000)

/* tlv data type */
#define TLV_DATA_TAG_U8                 (0x01)
#define TLV_DATA_TAG_S8                 (0x02)

typedef enum {
    TYPE_BROADCAST,
    TYPE_MULTICAST,
    TYPE_UNICAST
} send_type_t;

typedef struct {
    uint8_t dev_type;
    uint8_t mac[6];
}__attribute__((packed)) dev_mac_t;

typedef struct {
    uint8_t tag;
    uint8_t len;
    dev_mac_t dev_mac;
}__attribute__((packed)) tlv_mac_register_t;

typedef struct {
    uint8_t tag;
    uint8_t len;
    dev_mac_t macs[CALLBELL_DEV_NUM_MAX];
}__attribute__((packed)) tlv_mac_list_t;

typedef struct {
    uint8_t num;
    dev_mac_t macs[CALLBELL_DEV_NUM_MAX];
}__attribute__((packed)) nvs_mac_list_t;

typedef struct {
    uint8_t seq;
    uint8_t dev;
    uint8_t topic;
    uint8_t type;
    uint8_t cmd;
    uint8_t status;
    uint16_t length;
} __attribute__((packed)) callbell_data_header_t;

typedef struct {
    callbell_data_header_t header;
    tlv_mac_register_t mac_register;
} __attribute__((packed)) callbell_data_register_t;

typedef struct {
    uint8_t seq;
    uint8_t cmd_type;
    uint8_t cmd;
    uint8_t status;
    uint16_t length;
    callbell_data_register_t data;
} __attribute__((packed)) callbell_trans_pkt_t;

extern bool connected_gateway;
extern esp_now_peer_info_t *espnow_peer;
extern bool flag_wifi_ota;
esp_err_t nvs_clear_mac_list(void);
void nvs_print_mac_list(void);
int callbell_espnow_data_parse(uint8_t *data, int len);
void callbell_register(doorbell_espnow_send_param_t *send_param, send_type_t type);
void callbell_init(doorbell_espnow_send_param_t *send_param);

#endif // CALLBELL_H
