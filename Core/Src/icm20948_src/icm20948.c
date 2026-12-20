/*
* icm20948.c
*
*  Created on: Dec 26, 2020
*      Author: mokhwasomssi
*/


#include "icm20948.h"


static float gyro_scale_factor;
static float accel_scale_factor;
uint16_t nCalib = 500;
// static uint8_t gyro_offset[6] = {0xFF, 0xD8, 0xFF, 0xDC, 0xFF, 0xE7};
// static uint8_t accel_offset[6] = {0xFB, 0x60, 0x0C, 0x0A, 0xF6, 0x5C};

static uint8_t gyro_offset[6] = {0xFF, 0xD3, 0xFF, 0xD5, 0xFF, 0xE7};
static uint8_t accel_offset[6] = {0xFB, 0x94, 0x0B, 0xF6, 0xF6, 0x50};


// Các biến này sẽ dùng để trừ đi khi đọc dữ liệu la bàn trong vòng lặp chính
float mag_bias[3] = {-25.0f, 190.0f, 130.f};  // Hard-iron offset (Lệch tâm)
float mag_scale[3] = {1.0f, 1.0f, 1.0f}; // Soft-iron scale (Hệ số co giãn)
axises gyroRaw;


/* Static Functions */
static void     cs_high();
static void     cs_low();

static void     select_user_bank(userbank ub);

static uint8_t  read_single_icm20948_reg(userbank ub, uint8_t reg);
static void     write_single_icm20948_reg(userbank ub, uint8_t reg, uint8_t val);
static uint8_t* read_multiple_icm20948_reg(userbank ub, uint8_t reg, uint8_t len);
static void     write_multiple_icm20948_reg(userbank ub, uint8_t reg, uint8_t* val, uint8_t len);

static uint8_t  read_single_ak09916_reg(uint8_t reg);
static void     write_single_ak09916_reg(uint8_t reg, uint8_t val);
static uint8_t* read_multiple_ak09916_reg(uint8_t reg, uint8_t len);


/* Main Functions */

void IMU_Init(IMU_Data_t *data)
{
  icm20948_init();
  // ak09916_init();
  PT1_Init(&data->gyroFilterX, GYRO_CUTOFF);
  PT1_Init(&data->gyroFilterY, GYRO_CUTOFF);
  PT1_Init(&data->gyroFilterZ, GYRO_CUTOFF);
  PT1_Init(&data->accelFilterX, ACCEL_CUTOFF);
  PT1_Init(&data->accelFilterY, ACCEL_CUTOFF);
  PT1_Init(&data->accelFilterZ, ACCEL_CUTOFF);
  VQF_Init();
}

void IMU_ReceiveData(IMU_Data_t *data)
{
  icm20948_gyro_read_dps(&data->gyro);
  icm20948_accel_read_g(&data->accel);
  // ak09916_mag_read_uT(&data->mag);
}

void IMU_ReceiveAngleData(IMU_Data_t *data, float dt)
{
  if(data == NULL || !isfinite(dt) || dt <= 0.0f)
    return;

  IMU_ReceiveData(data);
  gyroRaw.x = data->gyro.x;
  gyroRaw.y = data->gyro.y;
  gyroRaw.z = data->gyro.z;
  PT1_Update(&data->gyroFilterX, &data->gyro.x, dt);
  PT1_Update(&data->gyroFilterY, &data->gyro.y, dt);
  PT1_Update(&data->gyroFilterZ, &data->gyro.z, dt);
  PT1_Update(&data->accelFilterX, &data->accel.x, dt);
  PT1_Update(&data->accelFilterY, &data->accel.y, dt);
  PT1_Update(&data->accelFilterZ, &data->accel.z, dt);
  // VQF_UpdateIMU(data->gyro.x * DEG_TO_RAD, -data->gyro.y * DEG_TO_RAD, data->gyro.z * DEG_TO_RAD,
  //               data->accel.x * G_TO_MS2, -data->accel.y * G_TO_MS2, data->accel.z * G_TO_MS2);
  VQF_UpdateIMU(data->gyro.x * DEG_TO_RAD, data->gyro.y * DEG_TO_RAD, data->gyro.z * DEG_TO_RAD, data->accel.x * G_TO_MS2, data->accel.y * G_TO_MS2, data->accel.z * G_TO_MS2);
  VQF_ComputeAngles(&data->pitch, &data->roll, &data->yaw);
}

void icm20948_init()
{
	while(!icm20948_who_am_i());

	icm20948_device_reset();
	icm20948_wakeup();

	icm20948_clock_source(1);
	icm20948_odr_align_enable();
	
	icm20948_spi_slave_enable();
	
	icm20948_gyro_low_pass_filter(0);
	icm20948_accel_low_pass_filter(0);

	icm20948_gyro_sample_rate_divider(0);
	icm20948_accel_sample_rate_divider(0);

	icm20948_gyro_calibration();
	icm20948_accel_calibration();

	printf("gyro_offset[6] = {0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X};\r\n",
	       (unsigned int)gyro_offset[0], (unsigned int)gyro_offset[1],
	       (unsigned int)gyro_offset[2], (unsigned int)gyro_offset[3],
	       (unsigned int)gyro_offset[4], (unsigned int)gyro_offset[5]);
	printf("accel_offset[6] = {0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X};\r\n",
	       (unsigned int)accel_offset[0], (unsigned int)accel_offset[1],
	       (unsigned int)accel_offset[2], (unsigned int)accel_offset[3],
	       (unsigned int)accel_offset[4], (unsigned int)accel_offset[5]);

	icm20948_gyro_full_scale_select(_2000dps);
	icm20948_accel_full_scale_select(_16g);
}

void ak09916_init()
{
	icm20948_i2c_master_reset();
	icm20948_i2c_master_enable();
	icm20948_i2c_master_clk_frq(7);

	while(!ak09916_who_am_i());

	ak09916_soft_reset();
	ak09916_operation_mode_setting(continuous_measurement_100hz);

    // printf("Mag Calibrate\n");
	ak09916_calibration();

	// printf("mag_bias %f %f %f\n", mag_bias[0], mag_bias[1], mag_bias[2]);
	// printf("mag_scale %f %f %f\n", mag_scale[0], mag_scale[1], mag_scale[2]);
//	HAL_Delay(3000);
}

void icm20948_gyro_read(axises* data)
{
	uint8_t* temp = read_multiple_icm20948_reg(ub_0, B0_GYRO_XOUT_H, 6);

	data->x = (int16_t)(temp[0] << 8 | temp[1]);
	data->y = (int16_t)(temp[2] << 8 | temp[3]);
	data->z = (int16_t)(temp[4] << 8 | temp[5]);
}

void icm20948_accel_read(axises* data)
{
	uint8_t* temp = read_multiple_icm20948_reg(ub_0, B0_ACCEL_XOUT_H, 6);

	data->x = (int16_t)(temp[0] << 8 | temp[1]);
	data->y = (int16_t)(temp[2] << 8 | temp[3]);
	data->z = (int16_t)(temp[4] << 8 | temp[5]) + accel_scale_factor;
	// Add scale factor because calibraiton function offset gravity acceleration.
}

bool ak09916_mag_read(axises* data)
{
	uint8_t* temp;
	uint8_t drdy, hofl;	// data ready, overflow

	drdy = read_single_ak09916_reg(MAG_ST1) & 0x01;
	if(!drdy)	return false;

	temp = read_multiple_ak09916_reg(MAG_HXL, 6);

	hofl = read_single_ak09916_reg(MAG_ST2) & 0x08;
	if(hofl)	return false;

	data->x = (int16_t)(temp[1] << 8 | temp[0]);
	data->y = (int16_t)(temp[3] << 8 | temp[2]);
	data->z = (int16_t)(temp[5] << 8 | temp[4]);

	return true;
}

void icm20948_gyro_read_dps(axises* data)
{
	icm20948_gyro_read(data);

	data->x /= gyro_scale_factor;
	data->y /= gyro_scale_factor;
	data->z /= gyro_scale_factor;
}

void icm20948_accel_read_g(axises* data)
{
	icm20948_accel_read(data);

	data->x /= accel_scale_factor;
	data->y /= accel_scale_factor;
	data->z /= accel_scale_factor;
}

bool ak09916_mag_read_uT(axises* data)
{
	axises temp;
	bool new_data = ak09916_mag_read(&temp);
	if(!new_data)	return false;

	// data->x = ((float)temp.x - mag_bias[0]);
	// data->y = ((float)temp.y - mag_bias[1]);
	// data->z = ((float)temp.z - mag_bias[2]);

	data->x = ((float)temp.x - mag_bias[0]) * mag_scale[0];
	data->y = ((float)temp.y - mag_bias[1]) * mag_scale[1];
	data->z = ((float)temp.z - mag_bias[2]) * mag_scale[2];

//	data->x = (float)(temp.x * 0.15);
//	data->y = (float)(temp.y * 0.15);
//	data->z = (float)(temp.z * 0.15);

	return true;
}	


/* Sub Functions */
bool icm20948_who_am_i()
{
	uint8_t icm20948_id = read_single_icm20948_reg(ub_0, B0_WHO_AM_I);

	if(icm20948_id == ICM20948_ID)
		return true;
	else
		return false;
}

bool ak09916_who_am_i()
{
	uint8_t ak09916_id = read_single_ak09916_reg(MAG_WIA2);

	if(ak09916_id == AK09916_ID)
		return true;
	else
		return false;
}

void icm20948_device_reset()
{
	write_single_icm20948_reg(ub_0, B0_PWR_MGMT_1, 0x80 | 0x41);
	HAL_Delay(100);
}

void ak09916_soft_reset()
{
	write_single_ak09916_reg(MAG_CNTL3, 0x01);
	HAL_Delay(100);
}

void icm20948_wakeup()
{
	uint8_t new_val = read_single_icm20948_reg(ub_0, B0_PWR_MGMT_1);
	new_val &= 0xBF;

	write_single_icm20948_reg(ub_0, B0_PWR_MGMT_1, new_val);
	HAL_Delay(100);
}

void icm20948_sleep()
{
	uint8_t new_val = read_single_icm20948_reg(ub_0, B0_PWR_MGMT_1);
	new_val |= 0x40;

	write_single_icm20948_reg(ub_0, B0_PWR_MGMT_1, new_val);
	HAL_Delay(100);
}

void icm20948_spi_slave_enable()
{
	uint8_t new_val = read_single_icm20948_reg(ub_0, B0_USER_CTRL);
	new_val |= 0x10;

	write_single_icm20948_reg(ub_0, B0_USER_CTRL, new_val);
}

void icm20948_i2c_master_reset()
{
	uint8_t new_val = read_single_icm20948_reg(ub_0, B0_USER_CTRL);
	new_val |= 0x02;

	write_single_icm20948_reg(ub_0, B0_USER_CTRL, new_val);
}

void icm20948_i2c_master_enable()
{
	uint8_t new_val = read_single_icm20948_reg(ub_0, B0_USER_CTRL);
	new_val |= 0x20;

	write_single_icm20948_reg(ub_0, B0_USER_CTRL, new_val);
	HAL_Delay(100);
}

void icm20948_i2c_master_clk_frq(uint8_t config)
{
	uint8_t new_val = read_single_icm20948_reg(ub_3, B3_I2C_MST_CTRL);
	new_val |= config;

	write_single_icm20948_reg(ub_3, B3_I2C_MST_CTRL, new_val);	
}

void icm20948_clock_source(uint8_t source)
{
	uint8_t new_val = read_single_icm20948_reg(ub_0, B0_PWR_MGMT_1);
	new_val |= source;

	write_single_icm20948_reg(ub_0, B0_PWR_MGMT_1, new_val);
}

void icm20948_odr_align_enable()
{
	write_single_icm20948_reg(ub_2, B2_ODR_ALIGN_EN, 0x01);
}

void icm20948_gyro_low_pass_filter(uint8_t config)
{
	uint8_t new_val = read_single_icm20948_reg(ub_2, B2_GYRO_CONFIG_1);
  // new_val |= config << 3;
	new_val |= (config << 3) | 0x01;

	write_single_icm20948_reg(ub_2, B2_GYRO_CONFIG_1, new_val);
}

void icm20948_accel_low_pass_filter(uint8_t config)
{
	uint8_t new_val = read_single_icm20948_reg(ub_2, B2_ACCEL_CONFIG);
  // new_val |= config << 3;
	new_val |= (config << 3) | 0x01;

	write_single_icm20948_reg(ub_2, B2_ACCEL_CONFIG, new_val);
}

void icm20948_gyro_sample_rate_divider(uint8_t divider)
{
	write_single_icm20948_reg(ub_2, B2_GYRO_SMPLRT_DIV, divider);
}

void icm20948_accel_sample_rate_divider(uint16_t divider)
{
	uint8_t divider_1 = (uint8_t)(divider >> 8);
	uint8_t divider_2 = (uint8_t)(0x0F & divider);

	write_single_icm20948_reg(ub_2, B2_ACCEL_SMPLRT_DIV_1, divider_1);
	write_single_icm20948_reg(ub_2, B2_ACCEL_SMPLRT_DIV_2, divider_2);
}

void ak09916_operation_mode_setting(operation_mode mode)
{
	write_single_ak09916_reg(MAG_CNTL2, mode);
	HAL_Delay(100);
}

void icm20948_gyro_calibration()
{
	// axises temp;
	// int32_t gyro_bias[3] = {0};
	// // uint8_t gyro_offset[6] = {0};

	// for(int i = 0; i < nCalib; i++)
	// {
	// 	icm20948_gyro_read(&temp);
	// 	gyro_bias[0] += temp.x;
	// 	gyro_bias[1] += temp.y;
	// 	gyro_bias[2] += temp.z;
	// 	HAL_Delay(5);
	// }

	// gyro_bias[0] /= nCalib;
	// gyro_bias[1] /= nCalib;
	// gyro_bias[2] /= nCalib;

	// // Construct the gyro biases for push to the hardware gyro bias registers,
	// // which are reset to zero upon device startup.
	// // Divide by 4 to get 32.9 LSB per deg/s to conform to expected bias input format.
	// // Biases are additive, so change sign on calculated average gyro biases
	// gyro_offset[0] = (-gyro_bias[0] / 4  >> 8) & 0xFF; 
	// gyro_offset[1] = (-gyro_bias[0] / 4)       & 0xFF; 
	// gyro_offset[2] = (-gyro_bias[1] / 4  >> 8) & 0xFF;
	// gyro_offset[3] = (-gyro_bias[1] / 4)       & 0xFF;
	// gyro_offset[4] = (-gyro_bias[2] / 4  >> 8) & 0xFF;
	// gyro_offset[5] = (-gyro_bias[2] / 4)       & 0xFF;
	
	write_multiple_icm20948_reg(ub_2, B2_XG_OFFS_USRH, gyro_offset, 6);
}

void icm20948_accel_calibration()
{
	// axises temp;
	// uint8_t* temp2;
	// uint8_t* temp3;
	// uint8_t* temp4;
	
	// int32_t accel_bias[3] = {0};
	// int32_t accel_bias_reg[3] = {0};
	// // uint8_t accel_offset[6] = {0};

	// for(int i = 0; i < nCalib; i++)
	// {
	// 	icm20948_accel_read(&temp);
	// 	accel_bias[0] += temp.x;
	// 	accel_bias[1] += temp.y;
	// 	accel_bias[2] += temp.z;
	// 	HAL_Delay(5);
	// }

	// accel_bias[0] /= nCalib;
	// accel_bias[1] /= nCalib;
	// accel_bias[2] /= nCalib;

	// uint8_t mask_bit[3] = {0, 0, 0};

	// temp2 = read_multiple_icm20948_reg(ub_1, B1_XA_OFFS_H, 2);
	// accel_bias_reg[0] = (int32_t)(temp2[0] << 8 | temp2[1]);
	// mask_bit[0] = temp2[1] & 0x01;

	// temp3 = read_multiple_icm20948_reg(ub_1, B1_YA_OFFS_H, 2);
	// accel_bias_reg[1] = (int32_t)(temp3[0] << 8 | temp3[1]);
	// mask_bit[1] = temp3[1] & 0x01;

	// temp4 = read_multiple_icm20948_reg(ub_1, B1_ZA_OFFS_H, 2);
	// accel_bias_reg[2] = (int32_t)(temp4[0] << 8 | temp4[1]);
	// mask_bit[2] = temp4[1] & 0x01;

	// accel_bias_reg[0] -= (accel_bias[0] / 8);
	// accel_bias_reg[1] -= (accel_bias[1] / 8);
	// accel_bias_reg[2] -= (accel_bias[2] / 8);

	// accel_offset[0] = (accel_bias_reg[0] >> 8) & 0xFF;
  // 	accel_offset[1] = (accel_bias_reg[0])      & 0xFE;
	// accel_offset[1] = accel_offset[1] | mask_bit[0];

	// accel_offset[2] = (accel_bias_reg[1] >> 8) & 0xFF;
  // 	accel_offset[3] = (accel_bias_reg[1])      & 0xFE;
	// accel_offset[3] = accel_offset[3] | mask_bit[1];

	// accel_offset[4] = (accel_bias_reg[2] >> 8) & 0xFF;
	// accel_offset[5] = (accel_bias_reg[2])      & 0xFE;
	// accel_offset[5] = accel_offset[5] | mask_bit[2];
	
	write_multiple_icm20948_reg(ub_1, B1_XA_OFFS_H, &accel_offset[0], 2);
	write_multiple_icm20948_reg(ub_1, B1_YA_OFFS_H, &accel_offset[2], 2);
	write_multiple_icm20948_reg(ub_1, B1_ZA_OFFS_H, &accel_offset[4], 2);
}

void ak09916_calibration()
{
    uint16_t sample_count = 0;
    int32_t mag_max[3] = {-32767, -32767, -32767};
    int32_t mag_min[3] = {32767, 32767, 32767};
    int16_t mag_temp[3] = {0, 0, 0};
    axises temp;

    while (sample_count < 800)
	{
	  bool vu = ak09916_mag_read(&temp);
	  if(vu)
	  {
		mag_temp[0] = temp.x;
		mag_temp[1] = temp.y;
		mag_temp[2] = temp.z;

		for (int i = 0; i < 3; i++) {
		  if (mag_temp[i] > mag_max[i]) mag_max[i] = mag_temp[i];
		  if (mag_temp[i] < mag_min[i]) mag_min[i] = mag_temp[i];
		}

		sample_count++;
	  }
	  HAL_Delay(10);
	}

    mag_bias[0]  = (float)(mag_max[0] + mag_min[0]) / 2.0f;
    mag_bias[1]  = (float)(mag_max[1] + mag_min[1]) / 2.0f;
    mag_bias[2]  = (float)(mag_max[2] + mag_min[2]) / 2.0f;

    float mag_chord[3];
    mag_chord[0] = (float)(mag_max[0] - mag_min[0]) / 2.0f;
    mag_chord[1] = (float)(mag_max[1] - mag_min[1]) / 2.0f;
    mag_chord[2] = (float)(mag_max[2] - mag_min[2]) / 2.0f;

    float avg_rad = (mag_chord[0] + mag_chord[1] + mag_chord[2]) / 3.0f;

    mag_scale[0] = avg_rad / mag_chord[0];
    mag_scale[1] = avg_rad / mag_chord[1];
    mag_scale[2] = avg_rad / mag_chord[2];
}

void icm20948_gyro_full_scale_select(gyro_full_scale full_scale)
{
	uint8_t new_val = read_single_icm20948_reg(ub_2, B2_GYRO_CONFIG_1);
	
	switch(full_scale)
	{
		case _250dps :
			new_val |= 0x00;
			gyro_scale_factor = 131.0;
			break;
		case _500dps :
			new_val |= 0x02;
			gyro_scale_factor = 65.5;
			break;
		case _1000dps :
			new_val |= 0x04;
			gyro_scale_factor = 32.8;
			break;
		case _2000dps :
			new_val |= 0x06;
			gyro_scale_factor = 16.4;
			break;
	}

	write_single_icm20948_reg(ub_2, B2_GYRO_CONFIG_1, new_val);
}

void icm20948_accel_full_scale_select(accel_full_scale full_scale)
{
	uint8_t new_val = read_single_icm20948_reg(ub_2, B2_ACCEL_CONFIG);
	
	switch(full_scale)
	{
		case _2g :
			new_val |= 0x00;
			accel_scale_factor = 16384;
			break;
		case _4g :
			new_val |= 0x02;
			accel_scale_factor = 8192;
			break;
		case _8g :
			new_val |= 0x04;
			accel_scale_factor = 4096;
			break;
		case _16g :
			new_val |= 0x06;
			accel_scale_factor = 2048;
			break;
	}

	write_single_icm20948_reg(ub_2, B2_ACCEL_CONFIG, new_val);
}


/* Static Functions */
static void cs_high()
{
	HAL_GPIO_WritePin(ICM20948_SPI_CS_PIN_PORT, ICM20948_SPI_CS_PIN_NUMBER, SET);	
}

static void cs_low()
{
	HAL_GPIO_WritePin(ICM20948_SPI_CS_PIN_PORT, ICM20948_SPI_CS_PIN_NUMBER, RESET);
}

static void select_user_bank(userbank ub)
{
	uint8_t write_reg[2];
	write_reg[0] = WRITE | REG_BANK_SEL;
	write_reg[1] = ub;

	cs_low();
	HAL_SPI_Transmit(ICM20948_SPI, write_reg, 2, 10);
	cs_high();
}

static uint8_t read_single_icm20948_reg(userbank ub, uint8_t reg)
{
	uint8_t read_reg = READ | reg;
	uint8_t reg_val;
	select_user_bank(ub);

	cs_low();
	HAL_SPI_Transmit(ICM20948_SPI, &read_reg, 1, 1000);
	HAL_SPI_Receive(ICM20948_SPI, &reg_val, 1, 1000);
	cs_high();

	return reg_val;
}

static void write_single_icm20948_reg(userbank ub, uint8_t reg, uint8_t val)
{
	uint8_t write_reg[2];
	write_reg[0] = WRITE | reg;
	write_reg[1] = val;

	select_user_bank(ub);

	cs_low();
	HAL_SPI_Transmit(ICM20948_SPI, write_reg, 2, 1000);
	cs_high();
}

static uint8_t* read_multiple_icm20948_reg(userbank ub, uint8_t reg, uint8_t len)
{
	uint8_t read_reg = READ | reg;
	static uint8_t reg_val[6];
	select_user_bank(ub);

	cs_low();
	HAL_SPI_Transmit(ICM20948_SPI, &read_reg, 1, 1000);
	HAL_SPI_Receive(ICM20948_SPI, reg_val, len, 1000);
	cs_high();

	return reg_val;
}

static void write_multiple_icm20948_reg(userbank ub, uint8_t reg, uint8_t* val, uint8_t len)
{
	uint8_t write_reg = WRITE | reg;
	select_user_bank(ub);

	cs_low();
	HAL_SPI_Transmit(ICM20948_SPI, &write_reg, 1, 1000);
	HAL_SPI_Transmit(ICM20948_SPI, val, len, 1000);
	cs_high();
}

static uint8_t read_single_ak09916_reg(uint8_t reg)
{
	write_single_icm20948_reg(ub_3, B3_I2C_SLV0_ADDR, READ | MAG_SLAVE_ADDR);
	write_single_icm20948_reg(ub_3, B3_I2C_SLV0_REG, reg);
	write_single_icm20948_reg(ub_3, B3_I2C_SLV0_CTRL, 0x81);

	HAL_Delay(1);
	return read_single_icm20948_reg(ub_0, B0_EXT_SLV_SENS_DATA_00);
}

static void write_single_ak09916_reg(uint8_t reg, uint8_t val)
{
	write_single_icm20948_reg(ub_3, B3_I2C_SLV0_ADDR, WRITE | MAG_SLAVE_ADDR);
	write_single_icm20948_reg(ub_3, B3_I2C_SLV0_REG, reg);
	write_single_icm20948_reg(ub_3, B3_I2C_SLV0_DO, val);
	write_single_icm20948_reg(ub_3, B3_I2C_SLV0_CTRL, 0x81);
}

static uint8_t* read_multiple_ak09916_reg(uint8_t reg, uint8_t len)
{	
	write_single_icm20948_reg(ub_3, B3_I2C_SLV0_ADDR, READ | MAG_SLAVE_ADDR);
	write_single_icm20948_reg(ub_3, B3_I2C_SLV0_REG, reg);
	write_single_icm20948_reg(ub_3, B3_I2C_SLV0_CTRL, 0x80 | len);

	HAL_Delay(1);
	return read_multiple_icm20948_reg(ub_0, B0_EXT_SLV_SENS_DATA_00, len);
}
