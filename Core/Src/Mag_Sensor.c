/*
 * Mag_Sensor.c
 *
 *  Created on: Sep 25, 2025
 *      Author: Dell
 */

#include "Mag_sensor.h"
#include <math.h>

/**
 * @brief Read data from Specific Register address of MMC5983MA
 * @param hspi1 pointer to a SPI_HandleTypeDef structure
 * @param add Register address to read from
 */
uint8_t MMC5983MA_ReadReg(SPI_HandleTypeDef *hspi4, uint8_t add) {
	uint8_t val;
	add |= 0x80;  // set MSB for read
	HAL_GPIO_WritePin(CS_MAG_GPIO_Port, CS_MAG_Pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(hspi4, &add, 1, 100);
	HAL_SPI_Receive(hspi4, &val, 1, 100);
	HAL_GPIO_WritePin(CS_MAG_GPIO_Port, CS_MAG_Pin, GPIO_PIN_SET);
	return val;
}

/**
 * @brief Write to Specific Register address of LSM9DS1
 * @param hspi1 pointer to a SPI_HandleTypeDef structure
 * @param add Register address to write to
 * @param val Value to write
 */
void MMC5983MA_WriteReg(SPI_HandleTypeDef *hspi4, uint8_t add, uint8_t val) {
	add &= 0x7F;  // clear MSB for write
	HAL_GPIO_WritePin(CS_MAG_GPIO_Port, CS_MAG_Pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(hspi4, &add, 1, 100);
	HAL_SPI_Transmit(hspi4, &val, 1, 100);
	HAL_GPIO_WritePin(CS_MAG_GPIO_Port, CS_MAG_Pin, GPIO_PIN_SET);
}

/**
 * @brief Initialize LSM9DS1 for 16-bit, 1.25Hz ODR, ±4 Gauss, Continuous mode
 * @param hspi pointer to SPI_HandleTypeDef structure
 * @param ctrl2 Control Register Value for scale selection
 */

int MMC5983MA_Init(SPI_HandleTypeDef *hspi4) {
	uint8_t id = MMC5983MA_ReadReg(hspi4, PRODUCT_ID);
	if (id != MAG_ID) {
		myDebug("Initialization of Mag failed\r\n");
		return 0;  // Wrong sensor
	}

	MMC5983MA_WriteReg(hspi4, MMC5983MA_CTRL_0, 0x08); // SET
	HAL_Delay(1);
	MMC5983MA_WriteReg(hspi4, MMC5983MA_CTRL_0, 0x10); // RESET
	HAL_Delay(100);


	// Set 16-bit, ±8 Gauss, no filter
	MMC5983MA_WriteReg(hspi4, MMC5983MA_CTRL_1, 0x01);
	myDebug("Trigger Magnetometer\r\n");


	return 1;  // OK


}

void MMC5983MA_Trigger(SPI_HandleTypeDef *hspi4) {
	MMC5983MA_WriteReg(hspi4, 0x09, 0x01); // TM_MODE = 1
	HAL_Delay(2);
}

uint8_t mag_id() {
	uint8_t readRegBuffer;
	// read the WHO AM I register
	readRegBuffer = MMC5983MA_ReadReg(&hspi4, PRODUCT_ID);
	return readRegBuffer;
}

uint8_t temp() {
	uint8_t tempout;
	MMC5983MA_Trigger(&hspi4);
	HAL_Delay(2);
	// read the WHO AM I register
	tempout = MMC5983MA_ReadReg(&hspi4, Tout);

	// Convert to Celsius
	float tempC = ((float) tempout / 2.0f) + 25.0f;
	return tempC;
}

/**
 * @brief Read and calibrate magnetometer data
 * @param pLSM9DS1 Pointer to LSM9DS1 data structure
 */
void MMC5983MA_ReadData(MMC5983MA_t *pMMC5983MA) {

//	MMC5983MA_WaitForMag();
	uint8_t Mag_Data[9];
	Mag_Data[0] = MMC5983MA_ReadReg(&hspi4, MMC5983MA_XOUT_0);
	Mag_Data[1] = MMC5983MA_ReadReg(&hspi4, MMC5983MA_XOUT_1);
	Mag_Data[2] = MMC5983MA_ReadReg(&hspi4, MMC5983MA_YOUT_0);
	Mag_Data[3] = MMC5983MA_ReadReg(&hspi4, MMC5983MA_YOUT_1);
	Mag_Data[4] = MMC5983MA_ReadReg(&hspi4, MMC5983MA_ZOUT_0);
	Mag_Data[5] = MMC5983MA_ReadReg(&hspi4, MMC5983MA_ZOUT_1);
	Mag_Data[6] = MMC5983MA_ReadReg(&hspi4, MMC5983MA_XYZOUT_2);

	// Combine bytes into 18-bit signed integers
	pMMC5983MA->m_raw_data.mx = ((uint32_t) Mag_Data[0] << 10)
			| ((uint32_t) Mag_Data[1] << 2)
			| (((uint32_t) Mag_Data[6] >> 6) & 0x03);

	pMMC5983MA->m_raw_data.my = ((uint32_t) Mag_Data[2] << 10)
			| ((uint32_t) Mag_Data[3] << 2)
			| (((uint32_t) Mag_Data[6] >> 4) & 0x03);

	pMMC5983MA->m_raw_data.mz = ((uint32_t) Mag_Data[4] << 10)
			| ((uint32_t) Mag_Data[5] << 2)
			| (((uint32_t) Mag_Data[6] >> 2) & 0x03);
	pMMC5983MA->m_sensor_data.mx = pMMC5983MA->m_raw_data.mx
			* MMC5983MA_SENSITIVITY;
	pMMC5983MA->m_sensor_data.my = pMMC5983MA->m_raw_data.my
			* MMC5983MA_SENSITIVITY;
	pMMC5983MA->m_sensor_data.mz = pMMC5983MA->m_raw_data.mz
			* MMC5983MA_SENSITIVITY;

	// Convert to uT

	pMMC5983MA->m_sensor_data.mx = (float) (pMMC5983MA->m_raw_data.mx
			* MMC5983MA_SENSITIVITY);
	pMMC5983MA->m_sensor_data.my = (float) (pMMC5983MA->m_raw_data.my
			* MMC5983MA_SENSITIVITY);
	pMMC5983MA->m_sensor_data.mz = (float) (pMMC5983MA->m_raw_data.mz
			* MMC5983MA_SENSITIVITY);

	// Calculate total magnetic field
	pMMC5983MA->m_sensor_data.total_mag = sqrt(
			pMMC5983MA->m_sensor_data.mx * pMMC5983MA->m_sensor_data.mx
					+ pMMC5983MA->m_sensor_data.my
							* pMMC5983MA->m_sensor_data.my
					+ pMMC5983MA->m_sensor_data.mz
							* pMMC5983MA->m_sensor_data.mz);

	myDebug("-----Calibrated Sensor Data of Magnetometer-----\r\n");
	myDebug("MAG (uT)\r\n");
	myDebug("  mx = %.2f \t my = %.2f \t mz = %.2f \t Total = %.2f uT\r\n",
			pMMC5983MA->m_sensor_data.mx, pMMC5983MA->m_sensor_data.my,
			pMMC5983MA->m_sensor_data.mz, pMMC5983MA->m_sensor_data.total_mag);
}
