#ifndef WIFI_OTA_H
#define WIFI_OTA_H

#define UART_BUF_SIZE             (4600)

#define WIFI_OTA_SEND_INTERVAL_MS (7)
                                  
#define WIFI_OTA_CMD_DATA         (0x20)  // data send from robot to bell
#define WIFI_OTA_CMD_RESEND       (0x21)  // data resend from robot to bell
#define WIFI_OTA_CMD_ACK          (0x22)  // recv data ok
#define WIFI_OTA_CMD_NACK         (0x23)  // recv data fail
#define WIFI_OTA_CMD_NOTIFY       (0x24)  // notify bell enter ota mode
#define WIFI_OTA_CMD_READY        (0x25)  // bell is ready to receive ota data
#define WIFI_OTA_CMD_FINISH       (0x26)  // robot finish transmission
#define WIFI_OTA_CMD_SUCCESS      (0x27)  // ota success
#define WIFI_OTA_CMD_FAIL         (0x28)  // ota failed
                                  
#define WIFI_OTA_DATA_HEAD        (0xAAAA)
#define WIFI_OTA_DATA_TAIL        (0x5555)
#define WIFI_OTA_DATA_FRAME_LEN   (230)   // espnow max frame size is 250

typedef struct {
    uint16_t head;
    uint8_t cmd;
    uint8_t mac[ESP_NOW_ETH_ALEN]; // mac addr of doorbell
    uint16_t id; // data id, 0~65535
    uint8_t reserved[3];
    uint16_t crc; 
    uint16_t len;
    uint8_t data[WIFI_OTA_DATA_FRAME_LEN];
    uint16_t tail;
} __attribute__((packed)) wifi_ota_data_t;

typedef struct {
    uint16_t head;
    uint8_t cmd;
    uint8_t mac[ESP_NOW_ETH_ALEN]; // mac addr of doorbell
    uint16_t id; // data id, 0~65535
    uint8_t reserved[3];
    uint16_t crc; 
    uint16_t tail;
} __attribute__((packed)) wifi_ota_cmd_t;

typedef struct {
    uint8_t send_mac[ESP_NOW_ETH_ALEN]; // mac addr of broadcast
    uint8_t bell_mac[ESP_NOW_ETH_ALEN]; // mac addr of doorbell
    wifi_ota_data_t *wifi_ota_data;
    wifi_ota_cmd_t *wifi_ota_cmd;
} __attribute__((packed)) wifi_ota_config_t;

typedef struct {
    uint8_t cmd;
    uint16_t id_nack;
    uint16_t pkt_cnt;
    uint16_t resend_times;
} wifi_ota_status_t;

#define WIFI_OTA_DATA_SIZE  (sizeof(wifi_ota_data_t))
#define WIFI_OTA_CMD_SIZE   (sizeof(wifi_ota_cmd_t))

/* wifi ota related */
void doorbell_wifi_ota_task(void *pvParameter);
bool wifi_ota_valid_check(uint8_t *data, uint8_t len);
void wifi_ota_data_init(wifi_ota_config_t *cfg);
void wifi_ota_cmd_init(wifi_ota_config_t *cfg);
void wifi_ota_send_frame(wifi_ota_config_t *cfg, uint8_t *data, uint8_t len);
void wifi_ota_send_data(wifi_ota_config_t *cfg, uint8_t *old_data, uint8_t *data, uint16_t datalen);
void wifi_ota_send_cmd(wifi_ota_config_t *cfg, uint8_t cmd, uint16_t id);
void wifi_ota_start(esp_ota_handle_t *ota_handle);
void wifi_ota_end(esp_ota_handle_t ota_handle, wifi_ota_config_t *cfg);

extern wifi_ota_data_t g_wifi_ota_data;
extern wifi_ota_cmd_t g_wifi_ota_cmd;
extern wifi_ota_status_t g_wifi_ota_status;

#endif
