/* ESPNOW Doorbell */

#ifndef ESPNOW_DOORBELL_H
#define ESPNOW_DOORBELL_H

/* uart */
#define BUF_SIZE 1024
#define OTA_BUF_SIZE (1024*4)

/* ESPNOW can work in both station and softap mode. It is configured in menuconfig. */
#if CONFIG_ESPNOW_WIFI_MODE_STATION
#define ESPNOW_WIFI_MODE WIFI_MODE_STA
#define ESPNOW_WIFI_IF   ESP_IF_WIFI_STA
#else
#define ESPNOW_WIFI_MODE WIFI_MODE_AP
#define ESPNOW_WIFI_IF   ESP_IF_WIFI_AP
#endif

#define ESPNOW_QUEUE_SIZE           20

#define IS_BROADCAST_ADDR(addr) (memcmp(addr, s_doorbell_broadcast_mac, ESP_NOW_ETH_ALEN) == 0)

typedef enum {
    ESPNOW_ACK_DEFAULT,
    ESPNOW_ACK_CHANNEL,
} espnow_ack_type_t;

typedef enum {
    DOORBELL_ESPNOW_SEND_CB,
    DOORBELL_ESPNOW_RECV_CB,
} doorbell_espnow_event_id_t;

typedef enum {
    ESPNOW_RECV_FROM_ROBOT,
    ESPNOW_RECV_FROM_DOORBELL,
} espnow_recv_from_t;

typedef struct {
    uint8_t mac_addr[ESP_NOW_ETH_ALEN];
    esp_now_send_status_t status;
} doorbell_espnow_event_send_cb_t;

typedef struct {
    uint8_t mac_addr[ESP_NOW_ETH_ALEN];
    uint8_t *data;
    int data_len;
    espnow_recv_from_t from;
} doorbell_espnow_event_recv_cb_t;

typedef union {
    doorbell_espnow_event_send_cb_t send_cb;
    doorbell_espnow_event_recv_cb_t recv_cb;
} doorbell_espnow_event_info_t;

/* When ESPNOW sending or receiving callback function is called, post event to ESPNOW task. */
typedef struct {
    doorbell_espnow_event_id_t id;
    doorbell_espnow_event_info_t info;
} doorbell_espnow_event_t;

enum {
    DOORBELL_ESPNOW_DATA_BROADCAST,
    DOORBELL_ESPNOW_DATA_UNICAST,
    DOORBELL_ESPNOW_DATA_MAX,
};

typedef enum {
    DOORBELL_ESPNOW_RECV_ACK,
    DOORBELL_ESPNOW_RECV_DATA,
    DOORBELL_ESPNOW_RECV_BELL_ID,
    DOORBELL_ESPNOW_RECV_BELL_CHANNEL,
    DOORBELL_ESPNOW_RECV_BELL_OTA_DATA,
    DOORBELL_ESPNOW_RECV_TRANS_DATA,
    DOORBELL_ESPNOW_RECV_BAD_CRC,
} doorbell_espnow_recv_code_t;

/* Copy from mesh 1.3 for compatible */
typedef struct {
    uint8_t type;                         //Broadcast or unicast ESPNOW data.
    uint8_t state;                        //Indicate that if has received broadcast ESPNOW data or not.
    //can not use but for meshv1.0 data is 10
    uint16_t seq_num;                     //Sequence number of ESPNOW data.
    uint16_t crc;                         //CRC16 value of ESPNOW data.
    //can not use but for meshv1.0 data is 10
    uint32_t magic;                       //Magic number which is used to determine which device to send unicast ESPNOW data.
    uint8_t payload[0];                   //Real payload of ESPNOW data.
} __attribute__((packed)) doorbell_espnow_robot_data_t;

/* User defined field of ESPNOW data in this doorbell. */
typedef struct {
    uint16_t head; // 0xAAAA
    uint8_t magic; // magic_number, 6F or DE
    uint8_t mac[ESP_NOW_ETH_ALEN]; // mac addr of sender or receiver
    uint8_t cmd[2]; // command
    uint16_t crc; 
    uint16_t tail; // 0x5555
} __attribute__((packed)) doorbell_espnow_bell_data_t;

/* Parameters of sending ESPNOW data. */
typedef struct {
    //bool unicast;                         //Send unicast ESPNOW data.
    //bool broadcast;                       //Send broadcast ESPNOW data.
    uint8_t state;                        //Indicate that if has received broadcast ESPNOW data or not.
    uint8_t magic;                       //Magic number which is used to determine which device to send unicast ESPNOW data.
    //uint16_t count;                       //Total count of unicast ESPNOW data to be sent.
    uint16_t delay;                       //Delay between sending two ESPNOW data, unit: ms.
    int len_robot;                        //Length of ESPNOW data to be sent for robot, unit: byte.
    int len_bell;                         //Length of ESPNOW data to be sent for bell, unit: byte.
    int len_callbell;                     //Length of ESPNOW data to be sent for callbell, unit: byte.
    uint8_t *buf_robot;                   //Buffer pointing to ESPNOW data for robot.
    uint8_t *buf_bell;                    //Buffer pointing to ESPNOW data for bell.
    uint8_t *buf_callbell;                //Buffer pointing to ESPNOW data for callbell.
    uint8_t dest_mac[ESP_NOW_ETH_ALEN];   //MAC address of destination device.
    uint8_t src_mac[ESP_NOW_ETH_ALEN];   //MAC address of source device.
} doorbell_espnow_send_param_t;

#endif
