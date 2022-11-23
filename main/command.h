#ifndef COMMAND_H
#define COMMAND_H

#define CMD_PLAY            (0)
#define CMD_PAUSE           (1)
#define CMD_NEXT_SONG       (2)
#define CMD_PREV_SONG       (3)
#define CMD_VOLUME_UP       (4)
#define CMD_VOLUME_DOWN     (5)
#define CMD_STANDBY         (6)
#define CMD_RESET           (7)
#define CMD_STOP            (8)
#define CMD_SET_VOLUME      (9)
#define CMD_SET_EQ          (10)
#define CMD_SET_LOOP        (11)
#define CMD_SET_SONGID      (12)
#define CMD_CHECK_STATUS    (13)
#define CMD_SET_LED_STATUS  (14)
#define CMD_SET_LED_EFFECT  (15)
#define CMD_BELL_ID         (16)
#define CMD_BELL_CHANNEL    (17)

#if CONFIG_ESPNOW_ENABLE_POWER_TEST
#define CMD_SET_PWR_CTRL    (18)
#define CMD_ENTER_SLEEP     (19)
#define CMD_TEST_SEND       (20)
#define CMD_TEST_RECV       (21)
#define CMD_TEST_STOP       (22)
#endif

#if CONFIG_ESPNOW_ENABLE_SLEEP_MODE
#define CMD_WAKEUP_BELL     (23)
#endif

#define CMD_GET_VERSION     (80)
#define CMD_GET_CHANNEL     (81)
#define CMD_GET_HEART       (82)
#define CMD_SET_CHANNEL     (83)
#define CMD_REBOOT          (84)
#define CMD_TOGGLE_FORWARD  (85)
#define CMD_OTA_START       (86)
#define CMD_WIFI_OTA        (87)
#define CMD_FORWARD         (100)

#define CMD_REPLY_ACK       (0x00)
#define CMD_REPLY_CHANNEL   (0x02)

#endif
