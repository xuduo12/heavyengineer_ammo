#include "INS.h"
#include "cmsis_os.h"
#include <math.h>

data_ins_t data_ins = {0};
float yawplace = 0;
static MovingAvgFilter_t *accel_mav_filter[3] = {NULL, NULL, NULL};
static MovingAvgFilter_t *yaw_mav_filter = NULL;
float filtered_accel[3];
static float ins_board_temp = 0;
extern CAN_HandleTypeDef hcan2;

void INS_Board_Init(void)
{
	BMI088_Init();
	vqf_init(&vqf_filter, 0.005f);
}
void INS_Task(void const * argument)
{
	float gyro[3]  = {0, 0, 0};
	float accel[3] = {0, 0, 0};
	float temp     = 0;
	INS_Board_Init();
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(5);
	FilterInitConfig_t mav_cfg = {0};
	mav_cfg.filter_size = 5;
	for (int i = 0; i < 3; i++)
    {
        accel_mav_filter[i] = MovingAvgFilter_Register(&mav_cfg);
        if (accel_mav_filter[i] == NULL) Error_Handler();
    }
	yaw_mav_filter = MovingAvgFilter_Register(&mav_cfg);
	if (yaw_mav_filter == NULL) Error_Handler();
	while(1)
	{
		BMI088_read(gyro, accel, &temp);
		ins_board_temp = temp;
		MovingAvgFilter_Process(accel_mav_filter[0], accel[0], &filtered_accel[0]);
        MovingAvgFilter_Process(accel_mav_filter[1], accel[1], &filtered_accel[1]);
        MovingAvgFilter_Process(accel_mav_filter[2], accel[2], &filtered_accel[2]);
		vqf_update(&vqf_filter, gyro[0], gyro[1], gyro[2], filtered_accel[0], filtered_accel[1], filtered_accel[2]);
		vqf_output(&vqf_filter);
		INS_UpdateDataIns(gyro, filtered_accel);
		yawplace = data_ins.yaw_total;
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
	}
}

static float INS_WrapToPm180(float angle)
{
	angle = fmodf(angle + 180.0f, 360.0f);
	if (angle < 0.0f) angle += 360.0f;
	return angle - 180.0f;
}

void INS_UpdateDataIns(const float gyro[3], const float accel[3])
{
	data_ins.gyro_roll  = gyro[0];
	data_ins.gyro_pitch = gyro[1];
	data_ins.gyro_yaw   = gyro[2];
	data_ins.accel[0] 	= filtered_accel[0];
	data_ins.accel[1] 	= filtered_accel[1];
	data_ins.accel[2] 	= filtered_accel[2];
	data_ins.pitch     	= vqf_filter.pitch;
	data_ins.roll      	= vqf_filter.roll;
	data_ins.yaw       	= vqf_filter.yaw;
	data_ins.q[0]     	= vqf_filter.q[0];
	data_ins.q[1]     	= vqf_filter.q[1];
	data_ins.q[2]     	= vqf_filter.q[2];
	data_ins.q[3]      	= vqf_filter.q[3];
	data_ins.yaw_total 	= vqf_filter.YawTotalAngle;
	data_ins.cur_temp  	= ins_board_temp;
}
