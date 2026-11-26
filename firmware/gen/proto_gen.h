// 생성 파일 — 손으로 고치지 않는다. `python -m sim.sil.gen`이 다시 만든다(tests/test_sil_gen.py가 대조).
#pragma once
#include <stdint.h>
// 폰 ↔ 보드 프로토콜(protocol/ble.yaml·gestures.yaml)
#define PROTO_VERSION 1
#define PROTO_UART_BAUD 1000000u
#define PROTO_SYNC0 0xAA
#define PROTO_SYNC1 0x55
#define PROTO_MAX_FRAME 64
#define PROTO_GESTURE_HASH 0xAB7C
#define MSG_HEARTBEAT 0x01
#define MSG_HEARTBEAT_SIZE 0
#define MSG_SET_MODE 0x10
#define MSG_SET_MODE_SIZE 1
#define MSG_WALK 0x11
#define MSG_WALK_SIZE 6
#define MSG_GAZE 0x12
#define MSG_GAZE_SIZE 5
#define MSG_GESTURE 0x13
#define MSG_GESTURE_SIZE 3
#define MSG_STOP 0x14
#define MSG_STOP_SIZE 1
#define MSG_JOINT_DEBUG 0x1F
#define MSG_JOINT_DEBUG_SIZE 40
#define MSG_STATE 0x20
#define MSG_STATE_SIZE 15
#define MSG_EVENT 0x21
#define MSG_EVENT_SIZE 3
#define MSG_INFO 0x22
#define MSG_INFO_SIZE 6
#define MODE_OFF 0
#define MODE_SIT 1
#define MODE_STAND 2
#define MODE_WALK 3
#define FLAG_FALLEN (1u << 0)
#define FLAG_PHONE (1u << 1)
#define FLAG_BATT_LOW (1u << 2)
#define FLAG_HOT (1u << 3)
#define FLAG_SERVO_ERROR (1u << 4)
#define FLAG_GESTURE (1u << 5)
#define FLAG_WALKING (1u << 6)
#define EVENT_FALLEN 1
#define EVENT_BATT_LOW 2
#define EVENT_BATT_CUT 3
#define EVENT_HOT 4
#define EVENT_SERVO_ERROR 5
#define EVENT_PHONE_OUT 6
#define EVENT_GESTURE_DONE 7
#define EVENT_RECONNECTED 8
#define EVENT_MONITOR_BLOCK 9
#define EVENT_COM_LIMIT 10
#define GESTURE_WAVE 1
#define GESTURE_POINT 2
#define GESTURE_HUG 3
#define GESTURE_BOW 4
#define GESTURE_NOD 5
#define GESTURE_TALK 6
#define GESTURE_RESULT_DONE 0
#define GESTURE_RESULT_REFUSED 1
#define GESTURE_RESULT_ABORTED 2
#define BLE_UUID_SERVICE "7d2a0001-5c1e-4b7a-9f3d-8a6e21c4b500"
#define BLE_UUID_CMD "7d2a0002-5c1e-4b7a-9f3d-8a6e21c4b500"
#define BLE_UUID_STATE "7d2a0003-5c1e-4b7a-9f3d-8a6e21c4b500"
#define BLE_UUID_EVENT "7d2a0004-5c1e-4b7a-9f3d-8a6e21c4b500"
#define BLE_UUID_INFO "7d2a0005-5c1e-4b7a-9f3d-8a6e21c4b500"
#define BLE_MTU 247
#define BLE_NAME_PREFIX "Mobi"
