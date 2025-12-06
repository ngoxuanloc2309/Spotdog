#include "mpu6050.h"
#include <string.h>

#define ACCEL_SCALE 16384.0f  // ±2g
#define GYRO_SCALE 131.0f     // ±250°/s

#define ALPHA 0.9f

static float angle_roll = 0.0f;
static float angle_pitch = 0.0f;
static float angle_yaw = 0.0f;

uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c) {
	uint8_t check;
	uint8_t data;
	
	// (WHO_AM_I = 0x68 cho MPU6050)
	HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, WHO_AM_I_REG, 1, &check, 1, 1000);
	
	if (check == 0x68) {
		data = 0x00;
		HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, PWR_MGMT_1_REG, 1, &data, 1, 1000);
		HAL_Delay(100);
		
		// Sample Rate (1kHz / (1 + SMPLRT_DIV))
		data = 0x07;  // 125Hz
		HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, SMPLRT_DIV_REG, 1, &data, 1, 1000);
		
		// Accelerometer (±2g)
		data = 0x00;
		HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, ACCEL_CONFIG_REG, 1, &data, 1, 1000);
		
		// Gyroscope (±250°/s)
		data = 0x00;
		HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, GYRO_CONFIG_REG, 1, &data, 1, 1000);
		
		// DLPF (Digital Low Pass Filter)
		data = 0x05;  // Bandwidth = 10Hz (th?p hon d? gi?m noise)
		HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, CONFIG_REG, 1, &data, 1, 1000);
		
		return 0;
	}
	return 1;
}


void MPU6050_Read_Accel(I2C_HandleTypeDef *hi2c, MPU6050_t *mpu) {
	uint8_t data[6];
	
	HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, ACCEL_XOUT_H_REG, 1, data, 6, 1000);
	
	mpu->accel_x_raw = (int16_t)(data[0] << 8 | data[1]);
	mpu->accel_y_raw = (int16_t)(data[2] << 8 | data[3]);
	mpu->accel_z_raw = (int16_t)(data[4] << 8 | data[5]);
	
	mpu->accel_x = mpu->accel_x_raw / ACCEL_SCALE;
	mpu->accel_y = mpu->accel_y_raw / ACCEL_SCALE;
	mpu->accel_z = mpu->accel_z_raw / ACCEL_SCALE;
}

void MPU6050_Read_Gyro(I2C_HandleTypeDef *hi2c, MPU6050_t *mpu) {
	uint8_t data[6];
	
	HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, GYRO_XOUT_H_REG, 1, data, 6, 1000);
	
	mpu->gyro_x_raw = (int16_t)(data[0] << 8 | data[1]);
	mpu->gyro_y_raw = (int16_t)(data[2] << 8 | data[3]);
	mpu->gyro_z_raw = (int16_t)(data[4] << 8 | data[5]);
	
	mpu->gyro_x = mpu->gyro_x_raw / GYRO_SCALE;
	mpu->gyro_y = mpu->gyro_y_raw / GYRO_SCALE;
	mpu->gyro_z = mpu->gyro_z_raw / GYRO_SCALE;
}


void MPU6050_Read_All(I2C_HandleTypeDef *hi2c, MPU6050_t *mpu) {
	uint8_t data[14];
	
	//14 byte: Accel(6) + Temp(2) + Gyro(6)
	HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, ACCEL_XOUT_H_REG, 1, data, 14, 1000);
	
	mpu->accel_x_raw = (int16_t)(data[0] << 8 | data[1]);
	mpu->accel_y_raw = (int16_t)(data[2] << 8 | data[3]);
	mpu->accel_z_raw = (int16_t)(data[4] << 8 | data[5]);
	
	int16_t temp_raw = (int16_t)(data[6] << 8 | data[7]);
	mpu->temperature = (temp_raw / 340.0f) + 36.53f;
	
	mpu->gyro_x_raw = (int16_t)(data[8] << 8 | data[9]);
	mpu->gyro_y_raw = (int16_t)(data[10] << 8 | data[11]);
	mpu->gyro_z_raw = (int16_t)(data[12] << 8 | data[13]);

	mpu->accel_x = mpu->accel_x_raw / ACCEL_SCALE;
	mpu->accel_y = mpu->accel_y_raw / ACCEL_SCALE;
	mpu->accel_z = mpu->accel_z_raw / ACCEL_SCALE;
	
	mpu->gyro_x = mpu->gyro_x_raw / GYRO_SCALE;
	mpu->gyro_y = mpu->gyro_y_raw / GYRO_SCALE;
	mpu->gyro_z = mpu->gyro_z_raw / GYRO_SCALE;
	
}

void MPU6050_Calculate_Angles(MPU6050_t *mpu, float dt) {
	float accel_roll = atan2f(mpu->accel_y, sqrtf(mpu->accel_x * mpu->accel_x + 
														mpu->accel_z * mpu->accel_z)) * 180.0f / M_PI;
	float accel_pitch = atan2f(-mpu->accel_x, sqrtf(mpu->accel_y * mpu->accel_y + 
														 mpu->accel_z * mpu->accel_z)) * 180.0f / M_PI;
	
	float gyro_roll = angle_roll + mpu->gyro_x * dt;
	float gyro_pitch = angle_pitch + mpu->gyro_y * dt;
	float gyro_yaw = angle_yaw + mpu->gyro_z * dt;
	
	angle_roll = ALPHA * gyro_roll + (1.0f - ALPHA) * accel_roll;
	angle_pitch = ALPHA * gyro_pitch + (1.0f - ALPHA) * accel_pitch;
	angle_yaw = gyro_yaw;  
	
	mpu->roll = angle_roll;
	mpu->pitch = angle_pitch;
	mpu->yaw = angle_yaw;   
}

void Hybrid_IMU_Init(Hybrid_IMU_t *h) {
	h->roll = 0.0f;
	h->pitch = 0.0f;
	h->yaw = 0.0f;
	h->roll_sample = 0.0f;
	h->pitch_sample = 0.0f;
	h->yaw_sample = 0.0f;
	h->gyro_bias_x = 0.0f;
	h->gyro_bias_y = 0.0f;
	h->gyro_bias_z = 0.0f;
	h->yaw_confidence = 1.0f;
	h->stationary_frames = 0;
	h->last_yaw_rate = 0.0f;
	h->buffer_index = 0;
	h->buffer_filled = 0;
	
	for(int i = 0; i < MA_FILTER_SIZE; i++) {
		h->roll_buffer[i] = 0.0f;
		h->pitch_buffer[i] = 0.0f;
	}
}

void Hybrid_IMU_Calibrate(I2C_HandleTypeDef *hi2c, MPU6050_t *mpu, Hybrid_IMU_t *h) {
	const int WARMUP = 400;   // 400 samples × 5ms = 2 
	const int N = 2000;       // 2000 samples × 5ms = 10
	float sum_x = 0, sum_y = 0, sum_z = 0;
	
	
	for (int i = 0; i < WARMUP; i++) {
		MPU6050_Read_All(hi2c, mpu);
		HAL_Delay(5);
	}
	

	for (int i = 0; i < N; i++) {
		MPU6050_Read_All(hi2c, mpu);
		sum_x += mpu->gyro_x;
		sum_y += mpu->gyro_y;
		sum_z += mpu->gyro_z;
		HAL_Delay(5);

		if (i % 200 == 0) {
		}
	}
	
	h->gyro_bias_x = sum_x / (float)N;
	h->gyro_bias_y = sum_y / (float)N;
	h->gyro_bias_z = sum_z / (float)N;
	
}

void Hybrid_IMU_Update(Hybrid_IMU_t *h, MPU6050_t *mpu, float dt) {
	float accel_roll = atan2f(mpu->accel_y, mpu->accel_z) * 57.29578f;  
	float accel_pitch = atan2f(-mpu->accel_x, 
											sqrtf(mpu->accel_y * mpu->accel_y + 
														mpu->accel_z * mpu->accel_z)) * 57.29578f;

	float gx = mpu->gyro_x - h->gyro_bias_x;
	float gy = mpu->gyro_y - h->gyro_bias_y;
	float gz = mpu->gyro_z - h->gyro_bias_z;

	// Complementary Filter
	float gyro_roll = h->roll_sample + gx * dt;
	float gyro_pitch = h->pitch_sample + gy * dt;
	h->roll_sample = ALPHA * gyro_roll + (1.0f - ALPHA) * accel_roll;
	h->pitch_sample = ALPHA * gyro_pitch + (1.0f - ALPHA) * accel_pitch;

	// === Moving Average Filter ===
	h->roll_buffer[h->buffer_index] = h->roll_sample;
	h->pitch_buffer[h->buffer_index] = h->pitch_sample;

	h->buffer_index = (h->buffer_index + 1) % MA_FILTER_SIZE;

	if (h->buffer_filled < MA_FILTER_SIZE) {
		h->buffer_filled++;
	}

	float sum_roll = 0.0f, sum_pitch = 0.0f;
	for(int i = 0; i < h->buffer_filled; i++){
		sum_roll += h->roll_buffer[i];
		sum_pitch += h->pitch_buffer[i];
	}
	h->roll = sum_roll / (float)h->buffer_filled;
	h->pitch = sum_pitch / (float)h->buffer_filled;

	float total_accel = sqrtf(mpu->accel_x * mpu->accel_x + 
														mpu->accel_y * mpu->accel_y + 
														mpu->accel_z * mpu->accel_z);

	float gyro_mag = sqrtf(gx*gx + gy*gy + gz*gz);

	float stationary = (fabsf(total_accel - 1.0f) < 0.05f) && (gyro_mag < 0.5f);

	if (stationary) {
			h->stationary_frames++;
			
			if (h->stationary_frames > 100) {
					h->gyro_bias_x = 0.995f * h->gyro_bias_x + 0.005f * mpu->gyro_x;
					h->gyro_bias_y = 0.995f * h->gyro_bias_y + 0.005f * mpu->gyro_y;
					h->gyro_bias_z = 0.995f * h->gyro_bias_z + 0.005f * mpu->gyro_z;
					
					h->yaw_confidence *= 0.99f;
					return;
			}
	} else {
			h->stationary_frames = 0;
			h->yaw_confidence = fminf(1.0f, h->yaw_confidence + 0.01f);
	}

	float yaw_rate = gz;

	if (fabsf(yaw_rate) < 0.08f) {
			yaw_rate = 0.0f;
	}

	if (h->yaw_confidence < 0.5f) {
			yaw_rate *= (h->yaw_confidence * 2.0f);
	}

	h->yaw += yaw_rate * dt;

	if (h->stationary_frames > 350 && h->yaw_confidence < 0.1f) {
			h->yaw *= 0.99f;
	}

	while (h->yaw > 180.0f) h->yaw -= 360.0f;
	while (h->yaw < -180.0f) h->yaw += 360.0f;

	h->last_yaw_rate = yaw_rate;
}

