#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "callbell.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_now.h"
#include "uart_transport.h"

static nvs_mac_list_t g_mac_list;
bool connected_gateway = false;
static const char *TAG = "callbell";
static uint8_t broadcast_mac[ESP_NOW_ETH_ALEN] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

extern void print_bytes(char *prefix, uint8_t *data, uint8_t len);
extern nvs_handle_t my_handle;

/* mac_list: tag len mac_list[0] mac_list[1] ... */
#define CALLBELL_MAC_LIST_INDEX (sizeof(callbell_trans_pkt_t) - sizeof(tlv_mac_register_t))

void nvs_print_mac_list(void)
{
    int i = 0;
    ESP_LOGI(TAG, "print current mac list in num (%d)", g_mac_list.num);
    for (i = 0; i < g_mac_list.num; i++) {
        printf("[dev-%d]dev_type:%d dev_mac : "MACSTR"\n", i, g_mac_list.macs[i].dev_type, MAC2STR(g_mac_list.macs[i].mac));
    }
}

static esp_err_t nvs_get_mac_list(nvs_mac_list_t *list)
{
    esp_err_t err;
    size_t required_size = sizeof(nvs_mac_list_t);
    ESP_LOGI(TAG, "nvs_get_blob mac_list");
    err = nvs_get_blob(my_handle, "mac_list", list, &required_size);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_get_blob mac_list err:%d", err);
        return err;
    }
    return ESP_OK;
}

static esp_err_t nvs_set_mac_list(nvs_mac_list_t *list)
{
    esp_err_t err;
    ESP_LOGI(TAG, "nvs_set_blob mac_list");
    err = nvs_set_blob(my_handle, "mac_list", list, sizeof(nvs_mac_list_t));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_set_blob mac_list err:%d", err);
        return err;
    }
    
    return ESP_OK;
}

esp_err_t nvs_clear_mac_list(void)
{
    esp_err_t err;
    ESP_LOGI(TAG, "clear mac_list");
    memset(&g_mac_list, 0, sizeof(nvs_mac_list_t));
    err = nvs_set_blob(my_handle, "mac_list", &g_mac_list, sizeof(nvs_mac_list_t));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_set_blob mac_list err:%d", err);
        return err;
    }
    ESP_LOGW(TAG, "nvs clear mac_list success.");
    
    return ESP_OK;
}

static esp_err_t callbell_update_peer(nvs_mac_list_t *list, esp_now_peer_info_t *peer)
{
    if((!list) || (!peer))
        return ESP_FAIL;

    int i = 0;
    uint8_t *mac_addr;
    ESP_LOGI(TAG, "update espnow peer.");
    for (i = 0; i < list->num; i++) {
        mac_addr = list->macs[i].mac;
        if (esp_now_is_peer_exist(mac_addr))
            ESP_LOGW(TAG, "dev "MACSTR" already exist in peer.", MAC2STR(mac_addr));
        else {
            memcpy(peer->peer_addr, mac_addr, ESP_NOW_ETH_ALEN);
            ESP_ERROR_CHECK( esp_now_add_peer(peer) );
        }
    }
    return ESP_OK;

}

/* Prepare ESPNOW callbell data to be send. */
static int callbell_espnow_data_prepare(doorbell_espnow_send_param_t *send_param)
{
    callbell_trans_pkt_t buf;
    int32_t buf_len;
    int ret;

    buf.seq = 0;
    buf.cmd_type = CMD_TYPE_TRANS_BELL;
    buf.cmd = CMD_TRANS_QUREY;
    buf.status = CALLBELL_STATUS_DEFAULT;
    buf.length = sizeof(callbell_data_register_t);
    buf.data.header.seq = 0;
    buf.data.header.dev = CALLBELL_DEV_ID;
    buf.data.header.topic = CALLBELL_TOPIC_REGISTER;
    buf.data.header.type = CALLBELL_CMD_TYPE_PROP;
    buf.data.header.cmd = CALLBELL_CMD_READ;
    buf.data.header.status = CALLBELL_STATUS_DEFAULT;
    buf.data.header.length = sizeof(tlv_mac_register_t);

    buf.data.mac_register.tag = TLV_DATA_TAG_U8;
    buf.data.mac_register.len = sizeof(dev_mac_t);
    buf.data.mac_register.dev_mac.dev_type = CALLBELL_DEV_TYPE_SCHEDULE;
    memcpy(&buf.data.mac_register.dev_mac.mac, send_param->src_mac, ESP_NOW_ETH_ALEN);

    /* set max_len of data */
    buf_len = CONFIG_ESPNOW_SEND_ROBOT_LEN;
    ret = generateFrame((uint8_t *)&buf, sizeof(callbell_trans_pkt_t), send_param->buf_callbell, &buf_len);
    if (ret)
        ESP_LOGE(TAG, "generate callbell data err: %d", ret);
    else {
        ESP_LOGI(TAG, "generated callbell data in len %d", buf_len);
        print_bytes("register:", send_param->buf_callbell, buf_len);
        send_param->len_callbell = buf_len;
    }
    return ret;
}

int callbell_espnow_data_parse(uint8_t *data, int len)
{
    ESP_LOGD(TAG, "start parse callbell data");
    //print_mac_list();
    //print_bytes("data:", data, len);
    if (len < sizeof(callbell_trans_pkt_t))
        return -1;
    ESP_LOGI(TAG, "check data len");
    if ((data[CALLBELL_DEV_ID_INDEX]!=CALLBELL_DEV_ID) || (data[CALLBELL_TOPIC_INDEX]!=CALLBELL_TOPIC_REGISTER))
        return -1;

    int32_t ret = 0;
    uint32_t dataOutLen = 0;
    uint8_t dataOut[256] = {0};
    int i = 0;
    ESP_LOGD(TAG, "getDataFromFrame");
    ret = getDataFromFrame(data, len, dataOut, &dataOutLen);
    if (ret)
        return -2;

    ESP_LOGD(TAG, "check data len after getDataFromFrame");
    if (dataOutLen < sizeof(callbell_trans_pkt_t))
        return -2;

    ESP_LOGD(TAG, "check data type after getDataFromFrame");
    callbell_trans_pkt_t *pkt = (callbell_trans_pkt_t *)dataOut;
    if ((pkt->data.header.type != CALLBELL_CMD_TYPE_PROP) || (pkt->data.header.cmd != CALLBELL_CMD_REPLY))
        return -3;

    ESP_LOGD(TAG, "check mac list from data");
    tlv_mac_list_t *list = (tlv_mac_list_t *)(dataOut + CALLBELL_MAC_LIST_INDEX);
    int valid_dev = 0;
    int dev_num = (list->len) / sizeof(dev_mac_t);
    for (i = 0; i < dev_num; i++) {
        if (list->macs[i].dev_type == CALLBELL_DEV_TYPE_SCHEDULE)
            continue;
        else if ( (!connected_gateway) && list->macs[i].dev_type == CALLBELL_DEV_TYPE_GATEWAY) {
            ESP_LOGI(TAG, "received data from gateway.");
            connected_gateway = true;
        }
        memcpy(g_mac_list.macs + valid_dev, list->macs + i, sizeof(dev_mac_t));
        valid_dev++;
    }

    ESP_LOGI(TAG, "get valid dev number: [%d/%d]", valid_dev, dev_num);
    g_mac_list.num = valid_dev;
    nvs_set_mac_list(&g_mac_list);
    nvs_print_mac_list();
    callbell_update_peer(&g_mac_list, espnow_peer);

    return 0;
}

void callbell_register(doorbell_espnow_send_param_t *send_param, send_type_t type)
{
    esp_now_peer_num_t peer_num;
    esp_now_get_peer_num(&peer_num);
    if(type == TYPE_MULTICAST && peer_num.total_num <=1){
        //no callbell or netgate found, not send callbell bag, no need to register
        return;
    }

    if (esp_now_send((type==TYPE_BROADCAST)?broadcast_mac:NULL, send_param->buf_callbell, send_param->len_callbell) != ESP_OK) {
        ESP_LOGE(TAG, "callbell_register error");
    }
}

static void callbell_task(void * pvParameter)
{
    doorbell_espnow_send_param_t *send_param = (doorbell_espnow_send_param_t *)pvParameter;

    while ((!connected_gateway) && (!flag_wifi_ota)) {
        ESP_LOGI(TAG, "register callbell");
        print_bytes("register:", send_param->buf_callbell, send_param->len_callbell);
        callbell_register(send_param, TYPE_BROADCAST);
        vTaskDelay(CALLBELL_REGISTER_INTERVAL_MS / portTICK_RATE_MS);
    }
    ESP_LOGW(TAG, "callbell_task exit.");
    vTaskDelete(NULL);
}

void callbell_init(doorbell_espnow_send_param_t *send_param) 
{
    callbell_espnow_data_prepare(send_param);
    nvs_get_mac_list(&g_mac_list);
    callbell_update_peer(&g_mac_list, espnow_peer);
    xTaskCreate(callbell_task, "callbell_task", 4096, send_param, 4, NULL);
}

