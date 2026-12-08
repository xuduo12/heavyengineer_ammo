#ifndef STATUS_H
#define STATUS_H
#include "main.h"
#include "led.h"
#include "c2c.h"
#include "cmsis_os.h"
#include "PID.h"
#include "INS.h"
#include "referee.h"
#include "motor.h"
#include "remote_control.h"

typedef enum
{
    AMMO_ZERO = 0,
    AMMO_SHOOTING,
    AMMO_BACK,
} ammo_state_t;
#endif
