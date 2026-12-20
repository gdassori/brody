#ifndef BRODY_STS_H
#define BRODY_STS_H

/* The memory table and the instructions of the STS3215 servo, as the maker's serial protocol has them
 * (third_party/FTServo_Python: sms_sts.py, scservo_def.py). Addresses are of the first byte; the
 * 16-bit registers are little-endian. */

enum {
    BRODY_STS_ID = 5,
    BRODY_STS_BAUD_RATE = 6,
    BRODY_STS_MIN_ANGLE_LIMIT = 9, /* 9 and 10 */
    BRODY_STS_MAX_ANGLE_LIMIT = 11, /* 11 and 12 */
    BRODY_STS_MODE = 33,
    BRODY_STS_TORQUE_ENABLE = 40,
    BRODY_STS_ACCELERATION = 41,
    BRODY_STS_GOAL_POSITION = 42, /* 42 and 43; bit 15 is the sign */
    BRODY_STS_GOAL_TIME = 44, /* 44 and 45 */
    BRODY_STS_GOAL_SPEED = 46, /* 46 and 47 */
    BRODY_STS_LOCK = 55,
    BRODY_STS_PRESENT_POSITION = 56, /* 56 and 57; bit 15 is the sign */
    BRODY_STS_PRESENT_SPEED = 58, /* 58 and 59; bit 15 is the sign */
    BRODY_STS_PRESENT_LOAD = 60, /* 60 and 61; bits 0 to 9 the size, bit 10 the sign */
    BRODY_STS_PRESENT_VOLTAGE = 62, /* in 0.1 V */
    BRODY_STS_PRESENT_TEMPERATURE = 63, /* in degrees C */
    BRODY_STS_MOVING = 66,
    BRODY_STS_PRESENT_CURRENT = 69 /* 69 and 70 */
};

/* The block written by one sync write for a goal: acceleration .. goal speed (41 to 47). */
#define BRODY_STS_GOAL_BLOCK_LEN 7
/* The block read by one sync read for the state: present position .. temperature (56 to 63). */
#define BRODY_STS_STATE_BLOCK_LEN 8

enum {
    BRODY_INST_PING = 0x01,
    BRODY_INST_READ = 0x02,
    BRODY_INST_WRITE = 0x03,
    BRODY_INST_REG_WRITE = 0x04,
    BRODY_INST_ACTION = 0x05,
    BRODY_INST_SYNC_READ = 0x82,
    BRODY_INST_SYNC_WRITE = 0x83
};

#define BRODY_BROADCAST_ID 0xFE

/* Bits of the error byte of a status packet. */
enum {
    BRODY_STS_ERR_VOLTAGE = 0x01,
    BRODY_STS_ERR_SENSOR = 0x02,
    BRODY_STS_ERR_OVERHEAT = 0x04,
    BRODY_STS_ERR_CURRENT = 0x08,
    BRODY_STS_ERR_ANGLE = 0x10,
    BRODY_STS_ERR_OVERLOAD = 0x20
};

#endif
