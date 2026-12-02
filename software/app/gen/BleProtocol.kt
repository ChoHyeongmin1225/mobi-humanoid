// 생성 파일 — 손으로 고치지 않는다. `python -m sim.sil.gen`이 protocol/ble.yaml·gestures.yaml에서 만든다.
package gen

object BleProtocol {
    const val VERSION = 1
    const val MTU = 247
    const val NAME_PREFIX = "Mobi"
    const val GESTURE_HASH = 0xAB7C
    const val UUID_SERVICE = "7d2a0001-5c1e-4b7a-9f3d-8a6e21c4b500"
    const val UUID_CMD = "7d2a0002-5c1e-4b7a-9f3d-8a6e21c4b500"
    const val UUID_STATE = "7d2a0003-5c1e-4b7a-9f3d-8a6e21c4b500"
    const val UUID_EVENT = "7d2a0004-5c1e-4b7a-9f3d-8a6e21c4b500"
    const val UUID_INFO = "7d2a0005-5c1e-4b7a-9f3d-8a6e21c4b500"
    const val MSG_HEARTBEAT = 0x01
    const val MSG_HEARTBEAT_SIZE = 0
    const val MSG_SET_MODE = 0x10
    const val MSG_SET_MODE_SIZE = 1
    const val MSG_WALK = 0x11
    const val MSG_WALK_SIZE = 6
    const val MSG_GAZE = 0x12
    const val MSG_GAZE_SIZE = 5
    const val MSG_GESTURE = 0x13
    const val MSG_GESTURE_SIZE = 3
    const val MSG_STOP = 0x14
    const val MSG_STOP_SIZE = 1
    const val MSG_JOINT_DEBUG = 0x1F
    const val MSG_JOINT_DEBUG_SIZE = 40
    const val MSG_STATE = 0x20
    const val MSG_STATE_SIZE = 15
    const val MSG_EVENT = 0x21
    const val MSG_EVENT_SIZE = 3
    const val MSG_INFO = 0x22
    const val MSG_INFO_SIZE = 6
    const val MODE_OFF = 0
    const val MODE_SIT = 1
    const val MODE_STAND = 2
    const val MODE_WALK = 3
    const val FLAG_FALLEN = 1 shl 0
    const val FLAG_PHONE = 1 shl 1
    const val FLAG_BATT_LOW = 1 shl 2
    const val FLAG_HOT = 1 shl 3
    const val FLAG_SERVO_ERROR = 1 shl 4
    const val FLAG_GESTURE = 1 shl 5
    const val FLAG_WALKING = 1 shl 6
    const val EVENT_FALLEN = 1
    const val EVENT_BATT_LOW = 2
    const val EVENT_BATT_CUT = 3
    const val EVENT_HOT = 4
    const val EVENT_SERVO_ERROR = 5
    const val EVENT_PHONE_OUT = 6
    const val EVENT_GESTURE_DONE = 7
    const val EVENT_RECONNECTED = 8
    const val EVENT_MONITOR_BLOCK = 9
    const val EVENT_COM_LIMIT = 10
    const val GESTURE_WAVE = 1
    const val GESTURE_POINT = 2
    const val GESTURE_HUG = 3
    const val GESTURE_BOW = 4
    const val GESTURE_NOD = 5
    const val GESTURE_TALK = 6
    const val GESTURE_RESULT_DONE = 0        // EVENT GESTURE_DONE arg의 윗바이트
    const val GESTURE_RESULT_REFUSED = 1        // EVENT GESTURE_DONE arg의 윗바이트
    const val GESTURE_RESULT_ABORTED = 2        // EVENT GESTURE_DONE arg의 윗바이트
    const val GESTURE_SPEED_MIN = 50        // GESTURE speed(%) — 보드가 이 범위로 자른다(0 = 100)
    const val GESTURE_SPEED_MAX = 150
}
