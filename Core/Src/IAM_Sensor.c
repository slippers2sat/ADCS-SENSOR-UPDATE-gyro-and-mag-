/*
 * IAM_Sensor.c
 *
 *  Created on: Aug 6, 2025
 *      Author: Dell
 */

#include "IAM_sensor.h"

//static uint8_t _buffer[14];

/* gets the IAM-20380 WHO_AM_I register value, expected to be 0x70 */
uint8_t whoAmI() {
	uint8_t readRegBuffer;
	// read the WHO AM I register
	readRegisters(WHO_AM_I_IAM_ADDR, 1, &readRegBuffer);
	return readRegBuffer;
}

/* reads registers from IAM20380 given a starting register address, number of bytes, and a pointer to store data */
void readRegisters(uint8_t readAddress, uint8_t numByteToRead,
		uint8_t *r_buffer) {
	IAM_SPI_Read(readAddress, numByteToRead, r_buffer);
}

void IAM_SPI_Read(uint8_t readAddress, uint8_t numByteToRead, uint8_t *r_buffer) {
	IAM_CS(CS_SEL);
	uint8_t tData = readAddress | IAM_READ_CMD;
	HAL_SPI_Transmit(&hspi4, &tData, 1, 100);
	HAL_SPI_Receive(&hspi4, r_buffer, numByteToRead, 100);
	IAM_CS(CS_DES);
}

void IAM_CS(uint8_t state) {
	HAL_GPIO_WritePin(CS_IAM_GPIO_Port, CS_IAM_Pin, state);
}

int IAM_begin(IAM20380_t *pIAM20380) {

	uint8_t addr, val;

	addr = USER_CTRL;    // Register Address
	val = I2C_IF_DIS_BIT;          // Data to write
	writeRegister(addr, 1, val);

	val = SIG_COND_RST_BIT;
	writeRegister(addr, 1, val);

	whoAmI();

	if (whoAmI() == WHO_AM_I_IAM_REG_DEFAULT) {

		myDebug("WHO AM I !!!-> %x \r\n", whoAmI());

		// configuring IAM20380
		addr = PWR_MGMT_1;
		val = 0x00;
		writeRegister(addr, 1, val);

		// Disable I2C (SPI only)
//		addr = USER_CTRL;
//		val = 0x10;
//		writeRegister(addr, 1, val);

		// Configure DLPF value()
		val = 0x11;
		IAM20380_SetDLPFBandwidth(DLPF_BANDWIDTH_20HZ);

		// Set the full scale ranges
		IAM_writeGyroFullScaleRange(pIAM20380,
				pIAM20380->settings.gFullScaleRange);
		return 1;
	} else {
		myDebug("WHO AM I Failed!!!-> %x \r\n", whoAmI());
		return 0;
	}
}

/* writes a byte to IAM20380 register given a register address and data */
void writeRegister(uint8_t writeAddress, uint8_t numByteToWrite, uint8_t data) {
	IAM_SPI_Write(writeAddress, numByteToWrite, &data);
	HAL_Delay(10);
}

void IAM_SPI_Write(uint8_t writeAddress, uint8_t numByteToWrite, uint8_t *data) {
	IAM_CS(CS_SEL);
	SPIx_WriteRead(writeAddress);
	while (numByteToWrite >= 0x01) {
		SPIx_WriteRead(*data);
		numByteToWrite--;
		data++;
	}
	IAM_CS(CS_DES);
}

uint8_t SPIx_WriteRead(uint8_t Byte) {
	uint8_t receivedbyte = 0;
	if (HAL_SPI_TransmitReceive(&hspi4, (uint8_t*) &Byte,
			(uint8_t*) &receivedbyte, 1, 0x1000) != HAL_OK) {
		return -1;
	} else {
		return receivedbyte;
	}
}

/* sets the DLPF bandwidth to values other than default */
void IAM20380_SetDLPFBandwidth(DLPFBandwidth bandwidth) {
	writeRegister(CONFIG, 1, bandwidth);
}

/// @brief Set the gyroscope full scale range
/// @param SPIx Pointer to SPI structure config
/// @param pIAM20380 Pointer to master IAM20380 struct
/// @param gScale Set 0 for ±250°/s, 1 for ±500°/s, 2 for ±1000°/s, and 3 for ±2000°/s
void IAM_writeGyroFullScaleRange(IAM20380_t *pIAM20380, uint8_t gScale) {
	// Variable init
	uint8_t addr = GYRO_CONFIG;
	uint8_t val;

	// Set the value
	switch (gScale) {
	case GFSR_250DPS:
		pIAM20380->sensorData.gScaleFactor = 131.0;
		val = 0x00;
		writeRegister(addr, 1, val);
		break;
	case GFSR_500DPS:
		pIAM20380->sensorData.gScaleFactor = 65.5;
		val = 0x08;
		writeRegister(addr, 1, val);
		break;
	case GFSR_1000DPS:
		pIAM20380->sensorData.gScaleFactor = 32.8;
		val = 0x10;
		writeRegister(addr, 1, val);
		break;
	case GFSR_2000DPS:
		pIAM20380->sensorData.gScaleFactor = 16.4;
		val = 0x18;
		writeRegister(addr, 1, val);
		break;
	default:
		pIAM20380->sensorData.gScaleFactor = 65.5;
		val = 0x08;
		writeRegister(addr, 1, val);
		break;
	}
}

/// @brief Find offsets for each axis of gyroscope
/// @param SPIx Pointer to SPI structure config
/// @param pIAM20380 Pointer to master pIAM20380 struct
/// @param numCalPoints Number of data points to average
void IAM_calibrateGyro(IAM20380_t *pIAM20380, uint16_t numCalPoints) {
	// Init
	int32_t x = 0;
	int32_t y = 0;
	int32_t z = 0;

	// Zero guard
	if (numCalPoints == 0) {
		numCalPoints = 1;
	}

	// Save specified number of points
	for (uint16_t ii = 0; ii < numCalPoints; ii++) {
		IAM20380_GetData(pIAM20380);

		x += pIAM20380->rawData.gx;
		y += pIAM20380->rawData.gy;
		z += pIAM20380->rawData.gz;

		HAL_Delay(3);
	}

	// Average the saved data points to find the gyroscope offset
	pIAM20380->gyroCal.x = (float) x / (float) numCalPoints;
	pIAM20380->gyroCal.y = (float) y / (float) numCalPoints;
	pIAM20380->gyroCal.z = (float) z / (float) numCalPoints;

}

/* read the data, each argument should point to a array for x, y, and z */
void IAM20380_GetData(IAM20380_t *pIAM20380) {
	// grab the data from the IAM20380

	uint8_t _buffer[14];

	_buffer[0] = IAM20380_ReadReg(&hspi4, GYRO_XOUT_H);
	_buffer[1] = IAM20380_ReadReg(&hspi4, GYRO_XOUT_L);
	_buffer[2] = IAM20380_ReadReg(&hspi4, GYRO_YOUT_H);
	_buffer[3] = IAM20380_ReadReg(&hspi4, GYRO_YOUT_L);
	_buffer[4] = IAM20380_ReadReg(&hspi4, GYRO_ZOUT_H);
	_buffer[5] = IAM20380_ReadReg(&hspi4, GYRO_ZOUT_L);

	//readRegisters(ACCEL_OUT, 14, _buffer);

	// combine into 16 bit values

	pIAM20380->rawData.gx = (((int16_t) _buffer[0]) << 8) | _buffer[1];
	pIAM20380->rawData.gy = (((int16_t) _buffer[2]) << 8) | _buffer[3];
	pIAM20380->rawData.gz = (((int16_t) _buffer[4]) << 8) | _buffer[5];

}

/// @brief Calculate the attitude of the sensor in degrees using a complementary filter
/// @param SPIx Pointer to SPI structure config
/// @param pIAM20380 Pointer to master MPU6500 struct
void IAM_calcAttitude(IAM20380_t *pIAM20380) {
	// Read processed data
	IAM_readProcessedData(pIAM20380);
}

/// @brief Calculate the real world sensor values
/// @param SPIx Pointer to SPI structure config
/// @param pIAM20380 Pointer to master IAM20380 struct
void IAM_readProcessedData(IAM20380_t *pIAM20380) {
	// Get raw values from the IMU
	IAM20380_GetData(pIAM20380);

// Compensate for gyro offset
	pIAM20380->sensorData.gx = pIAM20380->rawData.gx;
	pIAM20380->sensorData.gy = pIAM20380->rawData.gy;
	pIAM20380->sensorData.gz = pIAM20380->rawData.gz;

// Compensate for gyro offset
//	pIAM20380->sensorData.gx = pIAM20380->rawData.gx - (-100.070503);
//	pIAM20380->sensorData.gy = pIAM20380->rawData.gy - (74.8779984);
//	pIAM20380->sensorData.gz = pIAM20380->rawData.gz - (-8.39400005);

// Convert gyro values to deg/s
	pIAM20380->sensorData.gx = (pIAM20380->sensorData.gx
			/ pIAM20380->sensorData.gScaleFactor);
	pIAM20380->sensorData.gy = (pIAM20380->sensorData.gy
			/ pIAM20380->sensorData.gScaleFactor);
	pIAM20380->sensorData.gz = (pIAM20380->sensorData.gz
			/ pIAM20380->sensorData.gScaleFactor);
	myDebug("GYRO (deg/s) \r\n");
	myDebug(" gx = %.2f \tgy = %.2f \tgz = %.2f \r\n", pIAM20380->sensorData.gx,
			pIAM20380->sensorData.gy, pIAM20380->sensorData.gz);

// Convert gyro values to rad/s
	pIAM20380->sensorData.gx = (pIAM20380->sensorData.gx
			/ pIAM20380->sensorData.gScaleFactor) * DEG2RAD;
	pIAM20380->sensorData.gy = (pIAM20380->sensorData.gy
			/ pIAM20380->sensorData.gScaleFactor) * DEG2RAD;
	pIAM20380->sensorData.gz = (pIAM20380->sensorData.gz
			/ pIAM20380->sensorData.gScaleFactor) * DEG2RAD;
	// updated on 2025/3/18
//	float temp = 0.0;
//	temp = pIAM20380->sensorData.gx;
//	pIAM20380->sensorData.gx = pIAM20380->sensorData.gz;
//	pIAM20380->sensorData.gy = -(pIAM20380->sensorData.gy);
//	pIAM20380->sensorData.gz = -(temp);

	myDebug("-----Without filter, Sensor Data-----\r\n");
	myDebug("GYRO (rad/s) \r\n");
	myDebug(" gx = %.2f \tgy = %.2f \tgz = %.2f \r\n", pIAM20380->sensorData.gx,
			pIAM20380->sensorData.gy, pIAM20380->sensorData.gz);
}

uint8_t IAM20380_ReadReg(SPI_HandleTypeDef *hspi4, uint8_t add) {
	uint8_t val;
	add |= 0x80;  // set the MSB to indicate a read operation
	IAM_CS(CS_SEL);
	HAL_SPI_Transmit(hspi4, &add, 1, 100);
	HAL_SPI_Receive(hspi4, &val, 1, 100);
	IAM_CS(CS_DES);
	return val;
}

