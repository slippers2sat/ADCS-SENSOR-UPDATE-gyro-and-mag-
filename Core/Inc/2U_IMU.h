/*
 * 2U_IMU.h
 *
 *  Created on: Aug 6, 2025
 *      Author: Dell
 */

#ifndef INC_2U_IMU_H_
#define INC_2U_IMU_H_

#include "main.h"
#include "IAM_sensor.h"
#include "ADCS_Debug.h"
#include "RCFilter.h"
#include "Mag_Sensor.h"

extern SPI_HandleTypeDef hspi2;

extern uint8_t SAT_IMU_REG[17];

typedef struct imu_filtered_data {
	//filtered gyroscope data
	float p_rps;
	float q_rps;
	float r_rps;

	//filtered magnotometer
//	float mx_ut;
//	float my_ut;
//	float mz_ut;
//
//	double total_mag;

} imu_filter;

imu_filter IMU_RCFilter();

void IMU_Sensor_Data(IAM20380_t *DEFAULT_IAM20380);
void IMU_REG_Data();
void IMU_Setup(IAM20380_t *DEFAULT_IAM20380);
imu_filter IMU_Get_Data(IAM20380_t *DEFAULT_IAM20380,  MMC5983MA_t *DEFAULT_MMC5983MA);


#endif /* INC_2U_IMU_H_ */
