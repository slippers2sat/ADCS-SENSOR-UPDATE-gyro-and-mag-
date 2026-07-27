/*
 * IAM_Sensor.h
 *
 *  Created on: Aug 6, 2025
 *      Author: Dell
 */

#ifndef INC_IAM_SENSOR_H_
#define INC_IAM_SENSOR_H_

#include "main.h"
#include "ADCS_Debug.h"
#include "math.h"

//extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi4;
extern uint8_t tdata;
extern uint8_t rdata;
extern float IMU_SEN_DATA[9];

#define WHO_AM_I_IAM_ADDR				0x75
#define WHO_AM_I_IAM_REG_DEFAULT		0xB5

#define IAM_READ_CMD					0x80
#define PWR_MGMT_1						0x6B
#define USER_CTRL						0x6A

// Values to write to USER_CTRL register
#define I2C_IF_DIS_BIT 0x10     // 0x10 (Bit 4) to disable I2C
#define SIG_COND_RST_BIT 0x01   // 0x01 (Bit 0) to reset sensor path

#define GYRO_OUT 0x43
#define TEMP_OUT 0x41

#define CONFIG							0x1A
#define GYRO_CONFIG						0x1B

#define GYRO_XOUT_H      0x43
#define GYRO_XOUT_L      0x44
#define GYRO_YOUT_H      0x45
#define GYRO_YOUT_L      0x46
#define GYRO_ZOUT_H      0x47
#define GYRO_ZOUT_L      0x48

typedef struct IAM_20380 {
	struct RawData {
		int16_t gx, gy, gz;
	} rawData;

	struct SensorData {
		float gScaleFactor;
		float gx, gy, gz;
	} sensorData;

	struct GyroCal {
		float x, y, z;
	} gyroCal;

	struct Attitude {
		float tau, dt;
		float r, p, y;
	} attitude;

	struct Settings {
		uint8_t gFullScaleRange;
		GPIO_TypeDef *CS_PORT;
		uint8_t CS_PIN;
	} settings;
} IAM20380_t;

// Full scale ranges
enum gyroscopeFullScaleRange {
	GFSR_250DPS, GFSR_500DPS, GFSR_1000DPS, GFSR_2000DPS
};

typedef enum DLPFBandwidth_ {
	DLPF_BANDWIDTH_250HZ = 0,
	DLPF_BANDWIDTH_184HZ,
	DLPF_BANDWIDTH_92HZ,
	DLPF_BANDWIDTH_41HZ,
	DLPF_BANDWIDTH_20HZ,
	DLPF_BANDWIDTH_10HZ,
	DLPF_BANDWIDTH_5HZ
} DLPFBandwidth;

#define RAD2DEG 57.2957795131
#define DEG2RAD 0.01745329251

uint8_t IAM20380_ReadReg(SPI_HandleTypeDef *hspi4, uint8_t add);

void IAM_readProcessedData(IAM20380_t *pIAM20380);
void IAM_calcAttitude(IAM20380_t *pIAM20380);

void IAM20380_GetData(IAM20380_t *pIAM20380);
void IAM20380_calibrateGyro(IAM20380_t *pIAM20380, uint16_t numCalPoints);

void IAM_writeGyroFullScaleRange(IAM20380_t *pIAM20380, uint8_t gScale);
void IAM20380_SetDLPFBandwidth(DLPFBandwidth bandwidth);
uint8_t SPIx_WriteRead(uint8_t Byte);
void IAM_SPI_Write(uint8_t writeAddress, uint8_t numByteToWrite, uint8_t *data);
void writeRegister(uint8_t writeAddress, uint8_t numByteToWrite, uint8_t data);
int IAM_begin(IAM20380_t *pIAM20380);

void IAM_CS(uint8_t state);
void IAM_SPI_Read(uint8_t readAddress, uint8_t numByteToRead, uint8_t *r_buffer);
void readRegisters(uint8_t readAddress, uint8_t numByteToRead, uint8_t *buffer);
uint8_t whoAmI();

#endif /* INC_IAM_SENSOR_H_ */
