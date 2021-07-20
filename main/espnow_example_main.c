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
//#include "tcpip_adapter.h"
#include "esp_netif.h"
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

#include "esp_ota_ops.h"
#include "esp_http_client.h"
#include "esp_https_ota.h"
#include "version.h"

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
static const char getHeartBeat[] = "get heart";
// static const char meshVersion[] = "mesh-v1.2";
static const char otaStartChar[] = "ota start";
static uint8_t module_restart_flag = 0;

// static const int8_t tx_power_value = 52;
static xQueueHandle s_example_espnow_queue_send;
static xQueueHandle s_example_espnow_queue_recv;
static TimerHandle_t  Swtmr1_Handle = NULL;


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
#define BUF_SIZE (1024*4)
#define RD_BUF_SIZE (BUF_SIZE)
// #define SEND_BUF_HEAD sizeof(example_espnow_data_t)
#define SEND_BUF_HEAD 10
////////////////////////////////////////////////////////////////////

///////////////////////////////////////////////////////////////////
uint8_t otaStartData = 0;
static char ota_write_data[BUF_SIZE+1] = { 0 };
//////////////////////////////////////////////////////////////////

void heartBeat_Callback(void* parameter)
{
  uint8_t hearCmdBuf[] = {0xaa,0xaa,0x00, 0xf1, 0xe2, 0x00, 0x00, 0x00,0x4b,0xb6,0x55,0x55};
  uart_write_bytes(EX_UART_NUM, (const char *)(hearCmdBuf), sizeof(hearCmdBuf));
}

static void example_espnow_task_ota(void *pvParameter)
{
    for (;;)
    {
        while (otaStartData == 0)
        {
            vTaskDelay(1000 / portTICK_RATE_MS);
        }

        ESP_ERROR_CHECK( esp_now_unregister_send_cb() );
        ESP_ERROR_CHECK( esp_now_unregister_recv_cb() );

        esp_err_t err;
        esp_ota_handle_t update_handle = 0;
        const esp_partition_t *update_partition = NULL;
        ESP_LOGI(TAG, "Starting OTA example...");
        const esp_partition_t *configured = esp_ota_get_boot_partition();
        const esp_partition_t *running = esp_ota_get_running_partition();
        if (configured != running)
        {
            ESP_LOGW(TAG, "Configured OTA boot partition at offset 0x%08x, but running from offset 0x%08x",
                     configured->address, running->address);
            ESP_LOGW(TAG, "(This can happen if either the OTA boot data or preferred boot image become corrupted somehow.)");
        }
        ESP_LOGI(TAG, "Running partition type %d subtype %d (offset 0x%08x)", running->type, running->subtype, running->address);
        update_partition = esp_ota_get_next_update_partition(NULL);
        ESP_LOGI(TAG, "Writing to partition subtype %d at offset 0x%x", update_partition->subtype, update_partition->address);
        assert(update_partition != NULL);

        ESP_LOGI(TAG, "esp_ota_begin start");
        
        err = esp_ota_begin(update_partition, OTA_SIZE_UNKNOWN, &update_handle);
        ESP_LOGI(TAG, "esp_ota_begin end");

        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "esp_ota_begin failed, error=%d", err);
            esp_restart();
        }
        bool flag = true;
        uint32_t binary_file_length = 0;


        while (flag)
        {
            int buff_len = uart_read_bytes(EX_UART_NUM, (uint8_t*)ota_write_data, BUF_SIZE, 50/portTICK_RATE_MS); //UART_NUM_1 EX_UART_NUM READ_DATA_DELAY

            if (buff_len < 0)
            {
                ESP_LOGE(TAG, "Error: receive data error! errno=%d", errno);
                esp_restart();
            }
            else if ( buff_len > 0 && !(ota_write_data[0] == 'e' && ota_write_data[1] == 'n' && ota_write_data[2] == 'd') )
            {
                err = esp_ota_write(update_handle, (const void *)ota_write_data, buff_len);
                vTaskDelay(1 / portTICK_RATE_MS);
                if (err != ESP_OK)
                {
                    ESP_LOGE(TAG, "Error: esp_ota_write failed! err=0x%x", err);
                    esp_restart();
                }
                binary_file_length += buff_len;
      
                ESP_LOGE(TAG, "OTA Writed %d, once length: %d", binary_file_length,buff_len);

            }
            else if (buff_len == 3 && ota_write_data[0] == 'e' && ota_write_data[1] == 'n' && ota_write_data[2] == 'd')
            {
                flag = false;
                printf("ota get data end, device will restart\n");
            }
        }
        ESP_LOGI(TAG, "Total Write binary data length : %d", binary_file_length);
        if (esp_ota_end(update_handle) != ESP_OK)
        {
            ESP_LOGE(TAG, "esp_ota_end failed!");
            esp_restart();
        }
        err = esp_ota_set_boot_partition(update_partition);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "esp_ota_set_boot_partition failed! err=0x%x", err);
            esp_restart();
        }
        ESP_LOGI(TAG, "Prepare to restart system!");
        esp_restart();
        return;
    }
}

/* WiFi should start before using ESPNOW */
static void example_wifi_init(void)
{
    //tcpip_adapter_init();
    esp_netif_init();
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
    if (xQueueSend(s_example_espnow_queue_send, &evt, XQUEUESEND_TIMEOUT) != pdTRUE) {// portMAX_DELAY 2000/portTICK_RATE_MS
        ESP_LOGW(TAG, "Send send queue fail");
    }
}

static void example_espnow_recv_cb(const uint8_t *mac_addr, const uint8_t *data, int len)
{
    example_espnow_event_t evt;
    example_espnow_event_recv_cb_t *recv_cb = &evt.info.recv_cb;

    if (mac_addr == NULL || data == NULL || len <= 0) {
        ESP_LOGE(TAG, "Receive cb arg error");
        //return;
    }

    evt.id = EXAMPLE_ESPNOW_RECV_CB;
    memcpy(recv_cb->mac_addr, mac_addr, ESP_NOW_ETH_ALEN);
    recv_cb->data = malloc(len);
    if (recv_cb->data == NULL) {
        ESP_LOGE(TAG, "Malloc receive data fail");
        //return;
    }   
    memcpy(recv_cb->data, data, len);
    recv_cb->data_len = len;
    if (xQueueSend(s_example_espnow_queue_recv, &evt, XQUEUESEND_TIMEOUT) != pdTRUE) {//portMAX_DELAY 2000/portTICK_RATE_MS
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
        // ESP_LOGE(TAG, "Receive ESPNOW data too short, len:%d", data_len);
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

static void example_espnow_task_recv(void *pvParameter)
{
    example_espnow_event_t evt;
    uint8_t recv_state = 0;
    int ret;

    example_espnow_event_recv_cb_t *recv_cb = NULL;
    while (1)
    {
        xQueueReceive(s_example_espnow_queue_recv, &evt, portMAX_DELAY);
        if (evt.id == EXAMPLE_ESPNOW_RECV_CB)
        {
            recv_cb = &evt.info.recv_cb;
            ret = example_espnow_data_parse(recv_cb->data, recv_cb->data_len, &recv_state);

            if (ret == EXAMPLE_ESPNOW_DATA_BROADCAST)
            {
                if ((recv_cb->data_len >= 11) && (recv_state == 1))
                {
                    uart_write_bytes(EX_UART_NUM, (const char *)(&recv_cb->data[SEND_BUF_HEAD]), recv_cb->data_len - SEND_BUF_HEAD); //UART_NUM_1 EX_UART_NUM
                    uart_wait_tx_done(EX_UART_NUM, 5/portTICK_RATE_MS);
                }
            }
            free(recv_cb->data);
        }
        if(otaStartData == 1) {
            vTaskDelay(5000000 / portTICK_RATE_MS);
        }
    }
}

static void example_espnow_task_send(void *pvParameter)
{
    example_espnow_event_t evt;

    uint8_t *configBuftmp;
    char *getConfig_Char;

    vTaskDelay(10 / portTICK_RATE_MS);

    example_espnow_send_param_t *send_param = (example_espnow_send_param_t *)pvParameter;

    send_param->state = 0;
    example_espnow_data_prepare(send_param);

    esp_err_t tmpSendFristFlag = 0;
    uint32_t tmpSendErrorNs = 0;

    do
    {
        tmpSendFristFlag = esp_now_send(send_param->dest_mac, send_param->buffer, send_param->len);
        if (tmpSendFristFlag != ESP_OK)
        {
            tmpSendErrorNs++;
            vTaskDelay(send_param->delay / portTICK_RATE_MS);
        }
        else
        {
            tmpSendErrorNs = 0;
        }
        if (tmpSendErrorNs >= 10)
        {
            ESP_LOGE(TAG, "send data first fail many times");
            esp_restart();
        }
    } while (tmpSendFristFlag != ESP_OK);

    tmpSendErrorNs = 0;

    uint8_t *dtmp = (uint8_t *)malloc(RD_BUF_SIZE);
    if (dtmp == NULL)
    {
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
    uint8_t getHeartBeatVe = 0;

    uint8_t otaStartflag = 1;
    uint8_t getCmpHeartBeat = 1;
    while (module_restart_flag == 0)
    {
        xQueueReceive(s_example_espnow_queue_send, &evt, portMAX_DELAY);
        if (evt.id == EXAMPLE_ESPNOW_SEND_CB)
        {
            tmpSendValue = 0;
            bzero(dtmp, RD_BUF_SIZE);
            int uarlen = 0;
            while (uarlen == 0)
            {
                uarlen = uart_read_bytes(EX_UART_NUM, dtmp, BUF_SIZE, 5 / portTICK_RATE_MS); //UART_NUM_1 EX_UART_NUM READ_DATA_DELAY
                uartRead_.len = uarlen;
                if (uarlen > (ESPNOW_SEND_LEN - SEND_BUF_HEAD))
                {
                    uartRead_.len = ESPNOW_SEND_LEN - SEND_BUF_HEAD;
                    break;
                }
                else if (uarlen == 0)
                {
                    vTaskDelay(5 / portTICK_RATE_MS);
                }
            }

            getChannelVe = 0;
            getVersionVe = 0;
            setChannelVe = 0;
            getHeartBeatVe = 0;
            if ((uartRead_.len > 0) && (uartRead_.len <= (ESPNOW_SEND_LEN - SEND_BUF_HEAD)))
            {
                cmpValue = memcmp(configBuf, (char *)uartRead_.data, strlen(configBuf));
                getCmpConfigValue = memcmp(getConfigBuf, (char *)uartRead_.data, strlen(getConfigBuf));
                getCmpMeshValue = memcmp(getMeshVersion, (char *)uartRead_.data, strlen(getMeshVersion));
                otaStartflag = memcmp(otaStartChar, (char *)uartRead_.data, strlen(otaStartChar));
                getCmpHeartBeat = memcmp(getHeartBeat, (char *)uartRead_.data, strlen(getHeartBeat)) ;
                if(otaStartflag == 0){
                    otaStartData = 1;
                     vTaskDelay(5000000 / portTICK_RATE_MS);
                }
                if(getCmpHeartBeat == 0){
                    getHeartBeatVe = 1;
                    if (Swtmr1_Handle == NULL)
                    {
                        Swtmr1_Handle = xTimerCreate(
                            (const char *)"AutoReloadTimer",
                            pdMS_TO_TICKS(1000),
                            (UBaseType_t)pdTRUE,
                            (void *)1,
                            heartBeat_Callback);

                        if (Swtmr1_Handle == NULL)
                        {
                            printf("xTimerCreate() is NULL\n");
                            esp_restart();
                        }
                        xTimerStart(Swtmr1_Handle, 10);
                    }
                }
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
                    uart_write_bytes(EX_UART_NUM, (const char *)(GIT_COMMIT), strlen(GIT_COMMIT)); //UART_NUM_1 EX_UART_NUM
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
                if (getChannelVe == 1 || getVersionVe == 1 || setChannelVe == 1 || getHeartBeatVe == 1)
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

            while (tmpSendErrorNs <= 5)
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
        }
    }
    ESP_LOGE(TAG, "xQueueReceive s_example_espnow_queue_send end");
    esp_now_deinit();
    vQueueDelete(s_example_espnow_queue_send);
    ESP_LOGE(TAG, "xQueueReceive task delete");
    esp_restart();
    vTaskDelete(NULL);
}

static esp_err_t example_espnow_init(void)
{
    example_espnow_send_param_t *send_param;

    s_example_espnow_queue_send = xQueueCreate(10, sizeof(example_espnow_event_t));//10
    if (s_example_espnow_queue_send == NULL) {
        ESP_LOGE(TAG, "Create mutex fail");
        esp_restart();
    }

     s_example_espnow_queue_recv = xQueueCreate(20, sizeof(example_espnow_event_t));//20
    if (s_example_espnow_queue_recv == NULL) {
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

   xTaskCreate(example_espnow_task_send, "example_espnow_task_send", 2048, send_param, 0, NULL);
   xTaskCreate(example_espnow_task_recv, "example_espnow_task_recv", 2048, NULL, 4, NULL);
   xTaskCreate(example_espnow_task_ota, "example_espnow_task_ota", 8192, NULL, 0, NULL);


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
        .baud_rate = 115200*8,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE
    };
    uart_param_config(EX_UART_NUM, &uart_config);

    uart_set_pin(EX_UART_NUM, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    // uart_set_pin(EX_UART_NUM, ECHO_TEST_TXD, ECHO_TEST_RXD, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(EX_UART_NUM, BUF_SIZE, 0, 0, NULL, 0);

    example_wifi_init();
    //esp_wifi_set_max_tx_power(tx_power_value);
    example_espnow_init();
}
