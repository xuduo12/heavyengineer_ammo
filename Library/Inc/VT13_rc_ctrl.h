#ifndef VT13_RC_CTRL_H
#define VT13_RC_CTRL_H

//#include "struct_typedef.h"
#include "remote_control.h"
	

typedef struct __attribute__((__packed__))
{
        struct __attribute__((__packed__))
        {
                int16_t ch[4];
                uint8_t mode_sw;
                uint8_t stop;
                uint8_t left_button;//fn;
                uint8_t	right_button;
                int16_t wheel;
                uint8_t shutter;
        } rc;
        struct __attribute__((__packed__))
        {
                int16_t x;
                int16_t y;
                int16_t z;
                uint8_t press_l;
                uint8_t press_r;
                uint8_t middle;
        } mouse;
        struct __attribute__((__packed__))
        {
                uint16_t v;
        } key;
        uint16_t crc16;

} VT13_RC_ctrl_t;

typedef struct
{
    VT13_RC_ctrl_t *VT13_ctrl;
    int16_t speed_x;
    int16_t speed_y;
    int16_t speed_yaw;
    float angle_pitch;
    float angle_yaw;
    uint8_t status_chassis;
    uint8_t status_gimbal;
    uint8_t status_ammo;
    uint8_t reset;
}VT13_data_rc_t;

//void VT13_read_data(VT13_data_rc_t *VT13_data_rc);
extern VT13_RC_ctrl_t VT13_rc_ctrl;
extern const VT13_RC_ctrl_t *get_VT13_remote_control_point(void);

void VT13_read_data(VT13_data_rc_t *VT13_data_rc);
void VT13_to_rc(uint8_t *VT13_buf, VT13_RC_ctrl_t *rc_ctrl);

#endif