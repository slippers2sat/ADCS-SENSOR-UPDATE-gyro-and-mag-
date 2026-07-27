/*
 * Mag_Sensor.h
 *
 *  Created on: Sep 25, 2025
 *      Author: Dell
 */

#ifndef INC_MAG_SENSOR_H_
#define INC_MAG_SENSOR_H_

#include "main.h"
#include "ADCS_Debug.h"
#include "math.h"

extern SPI_HandleTypeDef hspi4;

#define MMC5983MA_XOUT_0 			0x00
#define MMC5983MA_YOUT_0 			0x02
#define MMC5983MA_ZOUT_0 			0x04
#define MMC5983MA_XOUT_1 			0x01
#define MMC5983MA_YOUT_1			0x03
#define MMC5983MA_ZOUT_1 			0x05

#define MMC5983MA_XYZOUT_2			0x06

#define Tout 						0x07
#define MMC5983MA_STATUS			0x08

#define MMC5983MA_CTRL_0			0x09
#define MMC5983MA_CTRL_1			0x0A
#define MMC5983MA_CTRL_2			0x0B
#define MMC5983MA_CTRL_3			0x0C
#define PRODUCT_ID					0X2F
#define MAG_ID						0X30
#define MMC5983MA_SENSITIVITY		((float)0.006103515625f) //±16 Gauss and a resolution of 16-bits
#define MMC5983MA_OFFSET        	0

//Magnetometer Functions

typedef struct MMC5983MA {

	struct Mag_RawData {
		int16_t mx, my, mz;
	} m_raw_data;

	struct Mag_SensorData {
		float mx, my, mz;
		double total_mag;
	} m_sensor_data;

} MMC5983MA_t;

uint8_t mag_id();
uint8_t temp();
void MMC5983MA_ReadData(MMC5983MA_t *pMMC5983MA);
void MMC5983MA_Trigger(SPI_HandleTypeDef *hspi4);

uint8_t MMC5983MA_ReadReg(SPI_HandleTypeDef *hspi4, uint8_t add);
void MMC5983MA_WriteReg(SPI_HandleTypeDef *hspi4, uint8_t add, uint8_t val);
int MMC5983MA_Init(SPI_HandleTypeDef *hspi4);

#endif /* INC_MAG_SENSOR_H_ */
