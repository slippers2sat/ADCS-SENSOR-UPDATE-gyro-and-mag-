/*
 * 2U_IMU.c
 *
 *  Created on: Aug 6, 2025
 *      Author: Dell
 */

#include "2U_IMU.h"

void IMU_Setup(IAM20380_t *DEFAULT_IAM20380) {

	if (IAM_begin(DEFAULT_IAM20380) != 1) {
		myDebug("IAM20380 Initialization Failed..\n");
	} else {
		myDebug("IAM20380 Initialization Complete..\n");

		HAL_Delay(500);
		//	 Calibrate the IMU
//			myDebug("Now, Calibrating IAM20380.\r\n");
//			HAL_Delay(1);
//			MPU_calibrateGyro(DEFAULT_IAM20380, 2000);
//
//			HAL_Delay(500);
//			myDebug("Calibration  Complete!!!\n");
//			myDebug("******************************\r\n");
	}
}

void IMU_REG_Data() {
//must be same as the variable '_buffer' of 'IAM20380_GetData()'
	SAT_IMU_REG[0] = IAM20380_ReadReg(&hspi4, GYRO_XOUT_H);
	SAT_IMU_REG[1] = IAM20380_ReadReg(&hspi4, GYRO_XOUT_L);
	SAT_IMU_REG[2] = IAM20380_ReadReg(&hspi4, GYRO_YOUT_H);
	SAT_IMU_REG[3] = IAM20380_ReadReg(&hspi4, GYRO_YOUT_L);
	SAT_IMU_REG[4] = IAM20380_ReadReg(&hspi4, GYRO_ZOUT_H);
	SAT_IMU_REG[5] = IAM20380_ReadReg(&hspi4, GYRO_ZOUT_L);
	SAT_IMU_REG[6] = MMC5983MA_ReadReg(&hspi4, MMC5983MA_XOUT_0);
	SAT_IMU_REG[7] = MMC5983MA_ReadReg(&hspi4, MMC5983MA_XOUT_1);
	SAT_IMU_REG[8] = MMC5983MA_ReadReg(&hspi4, MMC5983MA_YOUT_0);
	SAT_IMU_REG[9] = MMC5983MA_ReadReg(&hspi4, MMC5983MA_YOUT_1);
	SAT_IMU_REG[10] = MMC5983MA_ReadReg(&hspi4, MMC5983MA_ZOUT_0);
	SAT_IMU_REG[11] = MMC5983MA_ReadReg(&hspi4, MMC5983MA_ZOUT_1);
	SAT_IMU_REG[12] = MMC5983MA_ReadReg(&hspi4, MMC5983MA_XYZOUT_2);
}
void IMU_Sensor_Data(IAM20380_t *DEFAULT_IAM20380) {

// combined of MPU, MAG and all non filtered sensor data

//angular velocity
	IMU_SEN_DATA[0] = DEFAULT_IAM20380->sensorData.gx;
	IMU_SEN_DATA[1] = DEFAULT_IAM20380->sensorData.gy;
	IMU_SEN_DATA[2] = DEFAULT_IAM20380->sensorData.gz;

}

imu_filter IMU_RCFilter() {
	RCFilter lpfAcc[3];
	RCFilter lpfGyr[3];
	RCFilter lpfMag[3];

	imu_filter filt_imu;

	for (int n = 0; n < 3; n++) {
		RCFilter_Init(&lpfAcc[n], 5.0f, 0.01f);
		RCFilter_Init(&lpfGyr[n], 25.0f, 0.01f);
		RCFilter_Init(&lpfMag[n], 1.0f, 0.01f);
	}

///* Filter gyroscope data */
//RCFilter_Update(&lpfGyr[0], IMU_SEN_DATA[3]);	//sensor data gx
//RCFilter_Update(&lpfGyr[1], IMU_SEN_DATA[4]);	//sensor data gy
//RCFilter_Update(&lpfGyr[2], IMU_SEN_DATA[5]);	//sensor data gz
//
///* Filter magmetometer data */
//RCFilter_Update(&lpfMag[0], IMU_SEN_DATA[6]);   // mx
//RCFilter_Update(&lpfMag[1], IMU_SEN_DATA[7]);   // my
//RCFilter_Update(&lpfMag[2], IMU_SEN_DATA[8]);   // mz

////Filtered Gyroscope measurement
//filt_imu.p_rps = lpfGyr[0].out[0];
//filt_imu.q_rps = lpfGyr[1].out[0];
//filt_imu.r_rps = lpfGyr[2].out[0];
////Filtered Magnetometer measurement
//filt_imu.mx_ut = lpfMag[0].out[0];
//filt_imu.my_ut = lpfMag[1].out[0];
//filt_imu.mz_ut = lpfMag[2].out[0];

// if no use of filter

	filt_imu.p_rps = IMU_SEN_DATA[0];
	filt_imu.q_rps = IMU_SEN_DATA[1];
	filt_imu.r_rps = IMU_SEN_DATA[2];

//filt_imu.mx_ut = IMU_SEN_DATA[6];
//filt_imu.my_ut = IMU_SEN_DATA[7];
//filt_imu.mz_ut = IMU_SEN_DATA[8];

//filt_imu.total_mag = sqrt(
//		filt_imu.mx_ut * filt_imu.mx_ut + filt_imu.my_ut * filt_imu.my_ut
//				+ filt_imu.mz_ut * filt_imu.mz_ut);

//	myDebug("\n-----RC filtered, Sensor Data-----\r\n");
//	myDebug("GYRO (rad/s) \r\n");
//	myDebug(" gx = %.2f \tgy = %.2f \tgz = %.2f \r\n", filt_imu.p_rps,
//			filt_imu.q_rps, filt_imu.r_rps);
//myDebug("MAG (uT) \r\n");
//myDebug(
//		" mx = %.2f \tmy = %.2f \tmz = %.2f \r\nTotal Magenotometer = %.2f uT\r\n",
//		filt_imu.mx_ut, filt_imu.my_ut, filt_imu.mz_ut, filt_imu.total_mag);

	return filt_imu;
}

imu_filter IMU_Get_Data(IAM20380_t *DEFAULT_IAM20380,
		MMC5983MA_t *DEFAULT_MMC5983MA) {
	IMU_REG_Data();   //register data
	IAM_calcAttitude(DEFAULT_IAM20380);	//calculate ACC, GRYO sensor data
	IMU_Sensor_Data(DEFAULT_IAM20380); // sensor data of IMU without filter
	HAL_Delay(1000);
	MMC5983MA_Init(&hspi4);
	MMC5983MA_Trigger(&hspi4);
	MMC5983MA_ReadData(DEFAULT_MMC5983MA);
	return (IMU_RCFilter());
}

