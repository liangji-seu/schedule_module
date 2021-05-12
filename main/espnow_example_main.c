/* ESPNOW Example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/

/*
   This example shows how to use ESPNOW.
   Prepare two device, one for sending ESPNOW data and another for receiving
   ESPNOW data.
*/
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <string.h>
#include <assert.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_event.h"
#include "tcpip_adapter.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_now.h"
#include "esp32/rom/ets_sys.h"
#include "esp32/rom/crc.h"
#include "espnow_example.h"
#include "driver/uart.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"

#define ESPNOW_PMK "pmk1234567890123" 
#define ESPNOW_SEND_DELAY 25
#define ESPNOW_SEND_LEN 250


#define ECHO_TEST_TXD  (GPIO_NUM_1)
#define ECHO_TEST_RXD  (GPIO_NUM_3)
#define ECHO_TEST_RTS  (UART_PIN_NO_CHANGE)
#define ECHO_TEST_CTS  (UART_PIN_NO_CHANGE)

#define READ_DATA_DELAY 50
#define XQUEUESEND_TIMEOUT 512

// #define CHANNEL_CMD_SET_LEN 7
// #define CHANNEL_CMD_GET_LEN 7

static int32_t resetFlashChannel = 0; // value will default to 0, if not set yet in NVS
static  nvs_handle_t my_handle;
static uint8_t defaultChannel = 0;

static const char *TAG = "ESP";
static const char configBuf[] = "channel";
static const char getConfigBuf[] = "get channel";
static const char getMeshVersion[] = "get version";
static const char meshVersion[] = "mesh-v1.1";
static uint8_t module_restart_flag = 0;
// static const int8_t tx_power_value = 52;
static xQueueHandle s_example_espnow_queue;

static uint8_t s_example_broadcast_mac[ESP_NOW_ETH_ALEN] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
// static uint8_t setChannel[CHANNEL_CMD_SET_LEN] = { 0x00, 0x70, 0x20, 0x00, 0x01, 0x00, 0x00 };
// static uint8_t getChannel[CHANNEL_CMD_GET_LEN] = { 0x00, 0x71, 0x20, 0x00, 0x00, 0x00, 0x00 };

struct espUartData
{
    uint8_t * data;
    uint16_t len;
};

static struct espUartData uartRead_;
// static uint8_t tmp = sizeof(example_espnow_data_t);
//esp uart
/////////////////////////////////////////////////////////////////////
#define EX_UART_NUM UART_NUM_0
#define BUF_SIZE (1024)
#define RD_BUF_SIZE (BUF_SIZE)
// #define SEND_BUF_HEAD sizeof(example_espnow_data_t)
#define SEND_BUF_HEAD 10
////////////////////////////////////////////////////////////////////

/* WiFi should start before using ESPNOW */
static void example_wifi_init(void)
{
    tcpip_adapter_init();
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK( esp_wifi_init(&cfg) );
    ESP_ERROR_CHECK( esp_wifi_set_storage(WIFI_STORAGE_RAM) );
    ESP_ERROR_CHECK( esp_wifi_set_mode(ESPNOW_WIFI_MODE) );
    ESP_ERROR_CHECK( esp_wifi_start());
    if(resetFlashChannel == 0){
        esp_wifi_set_channel(defaultChannel, WIFI_SECOND_CHAN_NONE);
    }
    else{
        if(resetFlashChannel >= 13){
            resetFlashChannel = 13;
        }
        esp_wifi_set_channel(resetFlashChannel, WIFI_SECOND_CHAN_NONE);
    }

}

static void example_espnow_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status)
{
    example_espnow_event_t evt;
    example_espnow_event_send_cb_t *send_cb = &evt.info.send_cb;

    if (mac_addr == NULL) {
        ESP_LOGE(TAG, "Send cb arg error");
        return;
    }

    evt.id = EXAMPLE_ESPNOW_SEND_CB;
    memcpy(send_cb->mac_addr, mac_addr, ESP_NOW_ETH_ALEN);
    send_cb->status = status;
    if (xQueueSend(s_example_espnow_queue, &evt, XQUEUESEND_TIMEOUT) != pdTRUE) {// portMAX_DELAY 2000/portTICK_RATE_MS
        ESP_LOGW(TAG, "Send send queue fail");
    }
}

static void example_espnow_recv_cb(const uint8_t *mac_addr, const uint8_t *data, int len)
{
    example_espnow_event_t evt;
    example_espnow_event_recv_cb_t *recv_cb = &evt.info.recv_cb;

    if (mac_addr == NULL || data == NULL || len <= 0) {
        ESP_LOGE(TAG, "Receive cb arg error");
        return;
    }

    evt.id = EXAMPLE_ESPNOW_RECV_CB;
    memcpy(recv_cb->mac_addr, mac_addr, ESP_NOW_ETH_ALEN);
    recv_cb->data = malloc(len);
    if (recv_cb->data == NULL) {
        ESP_LOGE(TAG, "Malloc receive data fail");
        return;
    }   
    memcpy(recv_cb->data, data, len);
    recv_cb->data_len = len;
    if (xQueueSend(s_example_espnow_queue, &evt, XQUEUESEND_TIMEOUT) != pdTRUE) {//portMAX_DELAY 2000/portTICK_RATE_MS
        ESP_LOGW(TAG, "Send receive queue fail");
        free(recv_cb->data);
    }
}

/* Parse received ESPNOW data. */
int example_espnow_data_parse(uint8_t *data, uint16_t data_len, uint8_t *state)
{
    example_espnow_data_t *buf = (example_espnow_data_t *)data;
    uint16_t crc, crc_cal = 0;

    if (data_len < sizeof(example_espnow_data_t)) {
        ESP_LOGE(TAG, "Receive ESPNOW data too short, len:%d", data_len);
        return -1;
    }

    *state = buf->state;
    crc = buf->crc;
    buf->crc = 0;
    crc_cal = crc16_le(UINT16_MAX, (uint8_t const *)buf, data_len);

    if (crc_cal == crc) {
        return buf->type;
    }

    return -1;
}

/* Prepare ESPNOW data to be sent. */
void example_espnow_data_prepare(example_espnow_send_param_t *send_param)
{
    example_espnow_data_t *buf = (example_espnow_data_t *)send_param->buffer;

    assert(send_param->len >= sizeof(example_espnow_data_t));

    buf->type = IS_BROADCAST_ADDR(send_param->dest_mac) ? EXAMPLE_ESPNOW_DATA_BROADCAST : EXAMPLE_ESPNOW_DATA_UNICAST;
    buf->state = send_param->state;
    buf->crc = 0;
    buf->crc = crc16_le(UINT16_MAX, (uint8_t const *)buf, send_param->len);
}


static void example_espnow_task(void *pvParameter)
{
    example_espnow_event_t evt;
    uint8_t recv_state = 0;
    int ret;

    uint8_t* configBuftmp;
    char* getConfig_Char;

    vTaskDelay(50 / portTICK_RATE_MS);

    example_espnow_send_param_t *send_param = (example_espnow_send_param_t *)pvParameter;
    
    send_param->state = 0;
    example_espnow_data_prepare(send_param);
    
    esp_err_t tmpSendFristFlag = 0;
    uint32_t tmpSendErrorNs = 0;

    do{
        tmpSendFristFlag = esp_now_send(send_param->dest_mac, send_param->buffer, send_param->len);
        if(tmpSendFristFlag != ESP_OK){
            tmpSendErrorNs ++;
            vTaskDelay(send_param->delay/portTICK_RATE_MS);
        }else{
            tmpSendErrorNs = 0;  
        }
        if(tmpSendErrorNs >= 10){
            ESP_LOGE(TAG, "send data first fail many times");
            esp_restart();
        }
    }while(tmpSendFristFlag != ESP_OK);

    tmpSendErrorNs = 0;

    uint8_t* dtmp = (uint8_t*) malloc(RD_BUF_SIZE);
    if (dtmp == NULL) {
        ESP_LOGE(TAG, "Malloc dtmp fail");
        esp_restart();
    }
    uartRead_.data = dtmp;
    esp_err_t tmpSendValue = 0;
    uint8_t config_len = strlen(configBuf);
    uint8_t cmpValue = 0;
    uint8_t getCmpConfigValue = 0;
    uint8_t getCmpMeshValue = 0;
    uint8_t getChannelVe = 0;
    uint8_t getVersionVe = 0;
    uint8_t setChannelVe = 0;
    example_espnow_event_recv_cb_t *recv_cb = NULL;
    while ( (xQueueReceive(s_example_espnow_queue, &evt, portMAX_DELAY) == pdTRUE) && (module_restart_flag == 0) ) {//portMAX_DELAY
        switch (evt.id) {
        case EXAMPLE_ESPNOW_SEND_CB:
        {
            tmpSendValue = 0;
            bzero(dtmp, RD_BUF_SIZE);

            int uarlen = uart_read_bytes(EX_UART_NUM, dtmp, BUF_SIZE, 5 / portTICK_RATE_MS); //UART_NUM_1 EX_UART_NUM READ_DATA_DELAY
            uartRead_.len = uarlen;
            if (uarlen > (ESPNOW_SEND_LEN - SEND_BUF_HEAD))
            {
                uartRead_.len = ESPNOW_SEND_LEN - SEND_BUF_HEAD;
            }
        

            getChannelVe = 0;
            getVersionVe = 0;
            setChannelVe = 0;
            if ((uartRead_.len > 0) && (uartRead_.len <= (ESPNOW_SEND_LEN - SEND_BUF_HEAD)))
            {
                cmpValue = memcmp(configBuf, (char *)uartRead_.data, strlen(configBuf));
                getCmpConfigValue = memcmp(getConfigBuf, (char *)uartRead_.data, strlen(getConfigBuf));
                getCmpMeshValue = memcmp(getMeshVersion, (char *)uartRead_.data, strlen(getMeshVersion));
                if (getCmpConfigValue == 0)
                {
                    getCmpConfigValue = resetFlashChannel;
                    getConfig_Char = (char *)malloc(sizeof(uint8_t) * 3);
                    if (getConfig_Char == NULL)
                    {
                        ESP_LOGE(TAG, "malloc for channel judge is  error!");
                        module_restart_flag = 1;
                        break;
                        // esp_restart();
                    }
                    bzero(getConfig_Char, sizeof(uint8_t) * 3);
                    itoa(getCmpConfigValue, getConfig_Char, 10);
                    uart_write_bytes(EX_UART_NUM, (const char *)(getConfig_Char), strlen(getConfig_Char)); //UART_NUM_1 EX_UART_NUM
                    free(getConfig_Char);
                    getChannelVe = 1;
                }
                if (getCmpMeshValue == 0)
                {
                    uart_write_bytes(EX_UART_NUM, (const char *)(meshVersion), strlen(meshVersion)); //UART_NUM_1 EX_UART_NUM
                    getVersionVe = 1;
                }
                if (cmpValue == 0)
                {
                    configBuftmp = (uint8_t *)malloc((uartRead_.len - config_len + 1) * sizeof(uint8_t));
                    if (configBuftmp == NULL)
                    {
                        ESP_LOGE(TAG, "malloc for channel judge is  error!");
                        module_restart_flag = 1;
                        break;
                        // esp_restart();
                    }
                    bzero(configBuftmp, (uartRead_.len - config_len + 1) * sizeof(uint8_t));
                    memcpy(configBuftmp, &uartRead_.data[config_len], (uartRead_.len - config_len) * sizeof(uint8_t));
                    resetFlashChannel = atoi((char *)configBuftmp);
                    free(configBuftmp);
                    if (resetFlashChannel <= 0)
                    {
                        resetFlashChannel = defaultChannel;
                    }
                    else if (resetFlashChannel >= 13)
                    {
                        resetFlashChannel = 13;
                    }
                    nvs_set_i32(my_handle, "reset_nvs", resetFlashChannel);
                    setChannelVe = 1;
                    module_restart_flag = 1;
                    // esp_restart();
                }
                send_param->len = SEND_BUF_HEAD + uartRead_.len;
                memset(send_param->buffer, 0, sizeof(uint8_t) * send_param->len);
                memcpy(&(send_param->buffer[SEND_BUF_HEAD]), uartRead_.data, sizeof(uint8_t) * uartRead_.len);
                send_param->state = 1;
                if (getChannelVe == 1 || getVersionVe == 1 || setChannelVe == 1)
                {
                    send_param->state = 0;
                }
            }
            else
            {
                send_param->len = SEND_BUF_HEAD;
                memset(send_param->buffer, 0, sizeof(uint8_t) * send_param->len);
                send_param->state = 0;
            }

            example_espnow_data_prepare(send_param);

            while (tmpSendErrorNs <= 20)
            {
                tmpSendValue = esp_now_send(send_param->dest_mac, send_param->buffer, send_param->len);
                if (tmpSendValue != ESP_OK)
                {
                    tmpSendErrorNs++;
                    printf("send data in xQueue fail times: %d", tmpSendErrorNs);
                    vTaskDelay(5 / portTICK_RATE_MS);
                }
                else
                {
                    tmpSendErrorNs = 0;
                    break;
                }
            }

            if (tmpSendErrorNs >= 20)
            {
                ESP_LOGE(TAG, "send data in xQueue fail many times");
                module_restart_flag = 1;
            }
            break;
        }
            case EXAMPLE_ESPNOW_RECV_CB:
            {
                recv_cb = &evt.info.recv_cb;
                ret = example_espnow_data_parse(recv_cb->data, recv_cb->data_len, &recv_state);
      
                if (ret == EXAMPLE_ESPNOW_DATA_BROADCAST) {
                    if( (recv_cb->data_len >= 11) && (recv_state == 1) ){
                        uart_write_bytes(EX_UART_NUM, (const char*) (&recv_cb->data[SEND_BUF_HEAD]), recv_cb->data_len - SEND_BUF_HEAD);//UART_NUM_1 EX_UART_NUM
                    }
                }
             
                free(recv_cb->data);
                break;
            }
            default:
                break;
        }
    }
    ESP_LOGE(TAG, "xQueueReceive s_example_espnow_queue end");
    esp_now_deinit();
    vQueueDelete(s_example_espnow_queue);
    ESP_LOGE(TAG, "xQueueReceive task delete");
    esp_restart();
    vTaskDelete(NULL);
}


static esp_err_t example_espnow_init(void)
{
    example_espnow_send_param_t *send_param;

    s_example_espnow_queue = xQueueCreate(5, sizeof(example_espnow_event_t));
    if (s_example_espnow_queue == NULL) {
        ESP_LOGE(TAG, "Create mutex fail");
        esp_restart();
    }

    /* Initialize ESPNOW and register sending and receiving callback function. */
    ESP_ERROR_CHECK( esp_now_init() );
    ESP_ERROR_CHECK( esp_now_register_send_cb(example_espnow_send_cb) );
    ESP_ERROR_CHECK( esp_now_register_recv_cb(example_espnow_recv_cb) );

    /* Set primary master key. */
    ESP_ERROR_CHECK( esp_now_set_pmk((uint8_t *)ESPNOW_PMK) );

    /* Add broadcast peer information to peer list. */
    esp_now_peer_info_t *peer = malloc(sizeof(esp_now_peer_info_t));
    if (peer == NULL) {
        ESP_LOGE(TAG, "Malloc peer information fail");
        esp_restart();
    }
    memset(peer, 0, sizeof(esp_now_peer_info_t));
    if(resetFlashChannel == 0){
        peer->channel = defaultChannel;
    }
    else{
        peer->channel = resetFlashChannel;
        if(peer->channel >= 13){
            peer->channel = 13;
        }
    }   
    peer->ifidx = ESPNOW_WIFI_IF;
    peer->encrypt = false;
    memcpy(peer->peer_addr, s_example_broadcast_mac, ESP_NOW_ETH_ALEN);
    ESP_ERROR_CHECK( esp_now_add_peer(peer) );
    free(peer);

    /* Initialize sending parameters. */
    send_param = malloc(sizeof(example_espnow_send_param_t));
    memset(send_param, 0, sizeof(example_espnow_send_param_t));
    if (send_param == NULL) {
        ESP_LOGE(TAG, "Malloc send parameter fail");
        esp_restart();
    }
    send_param->broadcast = true;
    send_param->state = 0;
    send_param->delay = ESPNOW_SEND_DELAY;
    send_param->len = ESPNOW_SEND_LEN;
    send_param->buffer = malloc(ESPNOW_SEND_LEN);
    if (send_param->buffer == NULL) {
        ESP_LOGE(TAG, "Malloc send buffer fail");
        esp_restart();
    }
    memset(send_param->buffer,0,sizeof(uint8_t) * ESPNOW_SEND_LEN);
   
    memcpy(send_param->dest_mac, s_example_broadcast_mac, ESP_NOW_ETH_ALEN);

    xTaskCreate(example_espnow_task, "example_espnow_task", 2048, send_param, 4, NULL);

    return ESP_OK;
}

void app_main()
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK( nvs_flash_erase() );
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK( ret );
    esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
    if (err != ESP_OK) {
        printf("Error (%s) opening NVS handle!\n", esp_err_to_name(err));
        esp_restart();
    } else {
        err = nvs_get_i32(my_handle, "reset_nvs", &resetFlashChannel );
    }
    uartRead_.data = NULL;
    uartRead_.len = 0;
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE
    };
    uart_param_config(EX_UART_NUM, &uart_config);

    uart_set_pin(EX_UART_NUM, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    // uart_set_pin(EX_UART_NUM, ECHO_TEST_TXD, ECHO_TEST_RXD, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(EX_UART_NUM, BUF_SIZE * 2, 0, 0, NULL, 0);

    example_wifi_init();
    //esp_wifi_set_max_tx_power(tx_power_value);
    example_espnow_init();
}



