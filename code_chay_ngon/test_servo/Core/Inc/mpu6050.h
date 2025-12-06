#ifndef MPU6050_H
#define MPU6050_H
#include "stm32f1xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "stdarg.h"
#include <string.h>
#include <stdio.h>

extern I2C_HandleTypeDef hi2c1;
extern UART_HandleTypeDef huart1;

#define M_PI		3.14159

#define MPU6050_ADDR 0xD0  // 0x68 << 1 (AD0 = GND)
#define WHO_AM_I_REG       0x75
#define PWR_MGMT_1_REG     0x6B
#define SMPLRT_DIV_REG     0x19
#define CONFIG_REG         0x1A
#define GYRO_CONFIG_REG    0x1B
#define ACCEL_CONFIG_REG   0x1C
#define ACCEL_XOUT_H_REG   0x3B
#define TEMP_OUT_H_REG     0x41
#define GYRO_XOUT_H_REG    0x43

typedef struct {
	// Accelerometer
	int16_t accel_x_raw;
	int16_t accel_y_raw;
	int16_t accel_z_raw;
	float accel_x;
	float accel_y;
	float accel_z;
	
	// Gyroscope
	int16_t gyro_x_raw;
	int16_t gyro_y_raw;
	int16_t gyro_z_raw;
	float gyro_x;
	float gyro_y;
	float gyro_z;
	
	
	// Angles
	float roll;
	float pitch;
	float yaw;
	
	float temperature;
} MPU6050_t;

// Moving Average Filter
#define MA_FILTER_SIZE 10  

typedef struct {
	float roll, pitch, yaw, roll_sample, pitch_sample, yaw_sample;
	float gyro_bias_x, gyro_bias_y, gyro_bias_z;
	float yaw_confidence;        
	int stationary_frames;       
	float last_yaw_rate;
	
	// Moving average buffers
	float roll_buffer[MA_FILTER_SIZE];
	float pitch_buffer[MA_FILTER_SIZE];
	uint8_t buffer_index;
	uint8_t buffer_filled;  // 0-MA_FILTER_SIZE
} Hybrid_IMU_t;

uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c);
void MPU6050_Read_Accel(I2C_HandleTypeDef *hi2c, MPU6050_t *mpu);
void MPU6050_Read_Gyro(I2C_HandleTypeDef *hi2c, MPU6050_t *mpu);
void MPU6050_Read_All(I2C_HandleTypeDef *hi2c, MPU6050_t *mpu);
void MPU6050_Calculate_Angles(MPU6050_t *mpu, float dt);
void Hybrid_IMU_Init(Hybrid_IMU_t *h);
void Hybrid_IMU_Calibrate(I2C_HandleTypeDef *hi2c, MPU6050_t *mpu, Hybrid_IMU_t *h);
void Hybrid_IMU_Update(Hybrid_IMU_t *h, MPU6050_t *mpu, float dt);

#endif
