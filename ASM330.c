//==================================================================================================
//
//	File Name		ASM330.c
//	CPU Type		ESP32-S3-WROOM-1
//	Builder 		ESP-IDF V5.3.1
//
//	Customer
//	Coding			L.Phu
//	History			Ver.0.01	2025.10.27	L.Phu New
//
//==================================================================================================
//==================================================================================================
//	#pragma section
//==================================================================================================

//==================================================================================================
//	Local Compile Option
//==================================================================================================

//==================================================================================================
//	Header File
//==================================================================================================
// Standard Library
#include <stdio.h>
#include <math.h>
#include <string.h>
// Esp-IDF header

// ASTI Header
#include "Def.h"
#include "ASM330.h"

//==================================================================================================
//	Local define
//==================================================================================================
#if ASM330_DEBUG
	#define ASM330_LOGI(fmt, ...) LOG_I(TAG, fmt, ##__VA_ARGS__)
 	#define ASM330_LOGE(fmt, ...) LOG_E(TAG, fmt, ##__VA_ARGS__)
#else
	#define ASM330_LOGI(fmt, ...) do {} while (0)
	#define ASM330_LOGE(fmt, ...) do {} while (0)
#endif
//==================================================================================================
//	Local define I/O
//==================================================================================================
#define M_PI		            3.14159265358979323846
#define IMU_TIMEOUT						((U4)10)
#define IMU_ID_REG						ASM330LHH_WHO_AM_I				//IMU ID register
#define IMU_ID							ASM330LHH_ID					//IMU ID
#define IMU_RESET_REG					ASM330LHH_CTRL3_C				//IMU reset register
#define U1_IMU_RESET					((U1)1)							//IMU reset value: (1/0: reset/normal)
#define U1_IMU_RESET_TIME				((U1)10)						//(* Cycle time IMU Task) Reset time for configuration sequence
#define U1_NUM_OF_CFG					((U1)8)							//Number of configurations
//==================================================================================================
//	Local Struct Template
//==================================================================================================

//==================================================================================================
//	Local RAM (初期値付きRAMは、使用しない)
//==================================================================================================
static U1 u1_Wait_rst_IMU;												//Wait reset time counter
//==================================================================================================
//	Local ROM
//==================================================================================================
#if (LOG_DEBUG == 1)
static const char* TAG = "ASM330.c";
#endif

// static U1 const cu1_Register_Cfg[U1_NUM_OF_CFG] = {	ASM330LHH_PIN_CTRL,				
// 													ASM330LHH_FIFO_CTRL4,
// 													ASM330LHH_CTRL1_XL,
// 													ASM330LHH_CTRL2_G,
// 													ASM330LHH_CTRL3_C,
// 													ASM330LHH_CTRL4_C,
// 													ASM330LHH_CTRL7_G,
// 													ASM330LHH_CTRL8_XL
// };
// static U1 const cu1_Data_Cfg[U1_NUM_OF_CFG] = {	0x3F,				//SDO pin pull up
// 												0x00,				//FIFO mode disable, bypass mode
// 												0x4E,				//Accelerometer configuration(ODR: 104Hz, Full scale: +-8g, enable LPF2)
// 												0x48,				//Gyroscope configuration(ODR: 104Hz, Full scale: +-1000dps, LPF2 cutoff(default setting ODR): 33Hz)
// 												0x44,				//BDU on
// 												0x00,				//Gyroscope configuration(disable Sleep mode, disable LPF1)
// 												0x00,				//Gyroscope configuration(disable HPF), Accelerometer configuration(dont use user offset)
// 												0x00				//Accelerometer configuration(LPF2 cutoff: ODR/4)
// };
// //==================================================================================================
// //	Local Function Prototype
// //==================================================================================================
// static U1 u1_Read_IMU_register(ST_ASM330LHH_HANDLE st_imu_handle, U1 *pu1_data, U1 au1_register);
// static U1 u1_Write_IMU_register(ST_ASM330LHH_HANDLE st_imu_handle, U1 au1_data, U1 au1_register);
// static U1 u1_Read_Accel_Data(ST_ASM330LHH_HANDLE st_imu_handle, ST_ACCEL_RAW_DATA *apst_Accel_data);
// static U1 u1_Read_Gyro_Data(ST_ASM330LHH_HANDLE st_imu_handle, ST_GYRO_RAW_DATA *apst_Gyro_data);
// static U1 u1_Read_Temp_Data(ST_ASM330LHH_HANDLE st_imu_handle, S2 *ps2_Temp_data);
//==================================================================================================
//	Source Code
//==================================================================================================
////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			ASM330 Init
//	Function:		ASM330_Init()
//	Argument:		- No
//	Return value:	- No
//	Create:			2025.11.04 L.Phu	New
//	Change:			-
//	Remarks:		- 
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void ASM330_Init(void)
{
	u1_Wait_rst_IMU = U1MIN;
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			ASM330 Init
//	Function:		ASM330_Init()
//	Argument:		- No
//	Return value:	- No
//	Create:			2025.11.04 L.Phu	New
//	Change:			-
//	Remarks:		- 
//
////////////////////////////////////////////////////////////////////////////////////////////////////
// void ASM330_Release(ST_ASM330LHH_HANDLE pst_imu_handle)
// {
// 	if (pst_imu_handle == NULL) return;
// 	// Release I2C Bus resources
// 	if (pst_imu_handle->asm330lhh_release != NULL) {
// 		pst_imu_handle->asm330lhh_release(pst_imu_handle);
// 	}
// }

// ////////////////////////////////////////////////////////////////////////////////////////////////////
// //	Name:			Read IMU register
// //	Function:		u1_Read_IMU_register()
// //	Argument:		- ST_ASM330LHH_HANDLE st_imu_handle: Handle to IMU instance
// //					- U1 *au1_data: Pointer to store read data
// //					- U1 au1_register: Register address to read
// //	Return value:	- U1TRUE if successful, U1FALSE otherwise
// //	Create:			2025.11.04 L.Phu	New
// //	Change:			-
// //	Remarks:		- Reads register from the ASM330LHH sensor
// //
// ////////////////////////////////////////////////////////////////////////////////////////////////////
// static U1 u1_Read_IMU_register(ST_ASM330LHH_HANDLE pst_imu_handle, U1 *au1_data, U1 au1_register)
// {
// 	if (pst_imu_handle == NULL) {
// 		ASM330_LOGE("u1_Read_IMU_register error - invalid argument");
// 		return U1FALSE;
// 	}

// 	U1 au1_write_buf = au1_register;

// 	U1 au1_ret = pst_imu_handle->asm330lhh_read(pst_imu_handle,
// 												&au1_write_buf,
// 												1,
// 												au1_data,
// 												1);

// 	if (au1_ret != U1TRUE) {
// 		ASM330_LOGE("Failed to read IMU register 0x%02X", au1_register);
// 		return U1FALSE;
// 	}

// 	return U1TRUE;
// }

// ////////////////////////////////////////////////////////////////////////////////////////////////////
// //	Name:			Write IMU register
// //	Function:		u1_Write_IMU_register()
// //	Argument:		- ST_ASM330LHH_HANDLE st_imu_handle: Handle to IMU instance
// //					- U1 au1_data: Byte to write
// //					- U1 au1_register: Register address to write
// //	Return value:	- U1TRUE if successful, U1FALSE otherwise
// //	Create:			2025.11.04 L.Phu	New
// //	Change:			-
// //	Remarks:		- Writes a single register on the ASM330LHH sensor
// //
// ////////////////////////////////////////////////////////////////////////////////////////////////////
// static U1 u1_Write_IMU_register(ST_ASM330LHH_HANDLE pst_imu_handle, U1 au1_data, U1 au1_register)
// {
// 	if (pst_imu_handle == NULL) {
// 		ASM330_LOGE("u1_Write_IMU_register error - invalid argument");
// 		return U1FALSE;
// 	}

// 	U1 au1_data_send = au1_data;

// 	U1 au1_ret = pst_imu_handle->asm330lhh_write(pst_imu_handle,
// 												au1_register,
// 												&au1_data_send,
// 												1);

// 	if (au1_ret != U1TRUE) {
// 		ASM330_LOGE("Failed to write IMU register 0x%02X", au1_register);
// 		return U1FALSE;
// 	}

// 	return U1TRUE;
// }

// ////////////////////////////////////////////////////////////////////////////////////////////////////
// //	Name:			Read accelerometer data (X,Y,Z)
// //	Function:		u1_Read_Accel_Data()
// //	Argument:		- ST_ASM330LHH_HANDLE st_imu_handle: Handle to IMU instance
// //					- ST_ACCEL_DATA *apst_Accel_data: pointer to store X,Y,Z raw values
// //	Return value:	- U1TRUE if successful, U1FALSE otherwise
// //	Create:			2025.11.04 L.Phu	New
// //	Remarks:		- Reads 6 bytes starting at OUTX_L_A (X L/H, Y L/H, Z L/H)
// //
// ////////////////////////////////////////////////////////////////////////////////////////////////////
// static U1 u1_Read_Accel_Data(ST_ASM330LHH_HANDLE pst_imu_handle, ST_ACCEL_RAW_DATA *apst_Accel_data)
// {
// 	if (pst_imu_handle == NULL || apst_Accel_data == NULL) {
// 		ASM330_LOGE("u1_Read_Accel_Data error - invalid argument");
// 		return U1FALSE;
// 	}

// 	U1 au1_reg = ASM330LHH_OUTX_L_A;
// 	U1 au1_buf[6] = {0};

// 	U1 au1_ret = pst_imu_handle->asm330lhh_read(pst_imu_handle,
// 												&au1_reg,
// 												1,
// 												au1_buf,
// 												sizeof(au1_buf));

// 	if (au1_ret != U1TRUE) {
// 		ASM330_LOGE("u1_Read_Accel_Data: I2C read failed");
// 		return U1FALSE;
// 	}

// 	/* Convert little-endian bytes to signed 16-bit values */
// 	S2 raw_x = (S2)au1_buf[0] | ((S2)au1_buf[1] << 8);
// 	S2 raw_y = (S2)au1_buf[2] | ((S2)au1_buf[3] << 8);
// 	S2 raw_z = (S2)au1_buf[4] | ((S2)au1_buf[5] << 8);

// 	apst_Accel_data->s2_Accel_x = raw_x;
// 	apst_Accel_data->s2_Accel_y = raw_y;
// 	apst_Accel_data->s2_Accel_z = raw_z;

// 	return U1TRUE;
// }

// ////////////////////////////////////////////////////////////////////////////////////////////////////
// //	Name:			Read gyroscope data (X,Y,Z)
// //	Function:		u1_Read_Gyro_Data()
// //	Argument:		- ST_ASM330LHH_HANDLE st_imu_handle: Handle to IMU instance
// //					- ST_GYRO_DATA *apst_Gyro_data: pointer to store X,Y,Z raw values
// //	Return value:	- U1TRUE if successful, U1FALSE otherwise
// //	Create:			2025.11.04 L.Phu	New
// //	Remarks:		- Reads 6 bytes starting at OUTX_L_G (X L/H, Y L/H, Z L/H)
// //
// ////////////////////////////////////////////////////////////////////////////////////////////////////
// static U1 u1_Read_Gyro_Data(ST_ASM330LHH_HANDLE pst_imu_handle, ST_GYRO_RAW_DATA *apst_Gyro_data)
// {
// 	if (pst_imu_handle == NULL || apst_Gyro_data == NULL) {
// 		ASM330_LOGE("u1_Read_Gyro_Data error - invalid argument");
// 		return U1FALSE;
// 	}

// 	U1 au1_reg = ASM330LHH_OUTX_L_G;
// 	U1 au1_buf[6] = {0};

// 	U1 au1_ret = pst_imu_handle->asm330lhh_read(pst_imu_handle,
// 												&au1_reg,
// 												1,
// 												au1_buf,
// 												sizeof(au1_buf));

// 	if (au1_ret != U1TRUE) {
// 		ASM330_LOGE("u1_Read_Gyro_Data: I2C read failed");
// 		return U1FALSE;
// 	}

// 	/* Convert little-endian bytes to signed 16-bit values */
// 	S2 raw_x = (S2)au1_buf[0] | ((S2)au1_buf[1] << 8);
// 	S2 raw_y = (S2)au1_buf[2] | ((S2)au1_buf[3] << 8);
// 	S2 raw_z = (S2)au1_buf[4] | ((S2)au1_buf[5] << 8);

// 	apst_Gyro_data->s2_Gyro_x = raw_x;
// 	apst_Gyro_data->s2_Gyro_y = raw_y;
// 	apst_Gyro_data->s2_Gyro_z = raw_z;

// 	return U1TRUE;
// }

// ////////////////////////////////////////////////////////////////////////////////////////////////////
// //	Name:			Read Temperature data
// //	Function:		u1_Read_Temp_Data()
// //	Argument:		- ST_ASM330LHH_HANDLE st_imu_handle: Handle to IMU instance
// //					- S2 *ps2_Temp_data: pointer to store temperature raw values
// //	Return value:	- U1TRUE if successful, U1FALSE otherwise
// //	Create:			2025.11.04 L.Phu	New
// //	Remarks:		- Reads 2 bytes starting at OUT_TEMP_L
// //
// ////////////////////////////////////////////////////////////////////////////////////////////////////
// static U1 u1_Read_Temp_Data(ST_ASM330LHH_HANDLE pst_imu_handle, S2 *ps2_Temp_data)
// {
// 	if (pst_imu_handle == NULL || ps2_Temp_data == NULL) {
// 		ASM330_LOGE("u1_Read_Temp_Data error - invalid argument");
// 		return U1FALSE;
// 	}

// 	U1 au1_reg = ASM330LHH_OUT_TEMP_L;
// 	U1 au1_buf[2] = {0};

// 	U1 au1_ret = pst_imu_handle->asm330lhh_read(pst_imu_handle,
// 												&au1_reg,
// 												1,
// 												au1_buf,
// 												sizeof(au1_buf));

// 	if (au1_ret != U1TRUE) {
// 		ASM330_LOGE("u1_Read_Temp_Data: I2C read failed");
// 		return U1FALSE;
// 	}

// 	/* Convert little-endian bytes to signed 16-bit values */
// 	S2 raw_temp = (S2)au1_buf[0] | ((S2)au1_buf[1] << 8);

// 	*ps2_Temp_data = raw_temp;

// 	return U1TRUE;
// }

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Convert raw data
//	Function:		Convert_raw_data()
//	Argument:		- ST_ACCEL_DATA *apst_Accel_data: pointer to store X,Y,Z values
//					- ST_GYRO_DATA *apst_Gyro_data: pointer to store X,Y,Z values
//					- S2 *ps2_Temp_data: pointer to store temperature values
//	Return value:	- No
//	Create:			2025.11.04 L.Phu	New
//	Remarks:		- 
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void Convert_raw_data(ST_ACCEL_DATA *apst_Accel_data, ST_ACCEL_RAW_DATA apst_Accel_raw_data, ST_GYRO_DATA *apst_Gyro_data, ST_GYRO_RAW_DATA apst_Gyro_raw_data, S2 *ps2_Temp_data)
{
	*ps2_Temp_data = (S2)((*ps2_Temp_data >> 8) + 25);

	//User change value base on full scale of gyroscope and accelerometer selected.
	apst_Accel_data->f_Accel_x = (apst_Accel_raw_data.s2_Accel_x >> 12) * 9.80665;			//Real data = Raw data * 0.244 (mg) --> Raw data >> 12 (g)
	apst_Accel_data->f_Accel_y = (apst_Accel_raw_data.s2_Accel_y >> 12) * 9.80665;
	apst_Accel_data->f_Accel_z = (apst_Accel_raw_data.s2_Accel_z >> 12) * 9.80665;

	apst_Gyro_data->f_Gyro_x = apst_Gyro_raw_data.s2_Gyro_x * 0.035f;						//Real data = Raw data * 35 (mdps) --> Raw data * 0.035 (dps)
	apst_Gyro_data->f_Gyro_y = apst_Gyro_raw_data.s2_Gyro_y * 0.035f;
	apst_Gyro_data->f_Gyro_z = apst_Gyro_raw_data.s2_Gyro_z * 0.035f;
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Calculate angle
//	Function:		Calculate_angle()
//	Argument:		- ST_ACCEL_DATA *apst_Accel_data: pointer to store X,Y,Z values
//					- ST_ANGLE_DATA *apst_Angle_data: pointer to store roll, pitch angle values
//	Return value:	- No
//	Create:			2025.11.04 L.Phu	New
//	Remarks:		- 
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void Calculate_angle(ST_ACCEL_DATA apst_Accel_data, ST_ANGLE_DATA *apst_Angle_data)
{
    if (apst_Angle_data == NULL){
		ASM330_LOGE("Calculate_angle error - invalid argument.");
		return;
	}
	apst_Angle_data->f_Roll = atan2f((float)apst_Accel_data.f_Accel_y, (float)apst_Accel_data.f_Accel_z) * (180.0f / M_PI);
	apst_Angle_data->f_Pitch = atan2f(-((float)apst_Accel_data.f_Accel_x), 
										sqrtf(((float)apst_Accel_data.f_Accel_y * (float)apst_Accel_data.f_Accel_y) + 
											  ((float)apst_Accel_data.f_Accel_z * (float)apst_Accel_data.f_Accel_z))) * (180.0f / M_PI);
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Check ID IMU
//	Function:		U1_IMU_check_id()
//	Argument:		- ST_ASM330LHH_HANDLE pst_imu_handle: Handle to IMU instance
//	Return value:	- U1TRUE if successful, U1FALSE otherwise
//	Create:			2025.11.07 L.Phu	New
//	Remarks:		- 
//
////////////////////////////////////////////////////////////////////////////////////////////////////
// U1 U1_IMU_check_id(ST_ASM330LHH_HANDLE pst_imu_handle)
// {
//     U1 au1_id_check = 0x00;
// 	if(u1_Read_IMU_register(pst_imu_handle, &au1_id_check, IMU_ID_REG) != U1TRUE){
// 		ASM330_LOGE("IMU notification: Error to check ID (communication fail!)");
// 		return U1FALSE;
// 	}else{
// 		if(au1_id_check != IMU_ID){
// 			ASM330_LOGE("IMU notification: Wrong ID!");
// 			return U1FALSE;
// 		}else{
// 			ASM330_LOGI("IMU notification: Correct ID! %d", au1_id_check);
// 		}
// 	}
// 	return U1TRUE;
// }

// ////////////////////////////////////////////////////////////////////////////////////////////////////
// //	Name:			Reset IMU
// //	Function:		U1_IMU_reset()
// //	Argument:		- ST_ASM330LHH_HANDLE pst_imu_handle: Handle to IMU instance
// //	Return value:	- U1TRUE if successful, U1FALSE otherwise
// //	Create:			2025.11.07 L.Phu	New
// //	Remarks:		- 
// //
// ////////////////////////////////////////////////////////////////////////////////////////////////////
// U1 U1_IMU_reset(ST_ASM330LHH_HANDLE pst_imu_handle)
// {
// 	if(u1_Wait_rst_IMU < U1_IMU_RESET_TIME){							//Check whether it is still in the reset waiting period.
// 		if(u1_Wait_rst_IMU == U1MIN){									//At the first period, reset IMU.
// 			if(u1_Write_IMU_register(pst_imu_handle, U1_IMU_RESET, IMU_RESET_REG) != U1TRUE){
// 				ASM330_LOGE("IMU notification: Error to reset IMU (communication fail!)");
// 				return U1FALSE;
// 			}else{
// 				ASM330_LOGI("IMU notification: Wait until reset...");
// 			}
// 		}
// 		u1_Wait_rst_IMU++;
// 	}else{
// 		//Check whether the IMU has exited reset mode. If not, continue waiting.
// 		U1 au1_check_rst = 0x00;
// 		if(u1_Read_IMU_register(pst_imu_handle, &au1_check_rst, IMU_RESET_REG) != U1TRUE){
// 			ASM330_LOGE("IMU notification: Error to check reset IMU (communication fail!)");
// 			return U1FALSE;
// 		}else{
// 			if(au1_check_rst & 0x01){									//If the IMU is still in reset mode, reset failed.
// 				u1_Wait_rst_IMU = U1MIN;
// 				ASM330_LOGE("IMU notification: Reset failed!");
// 				return U1FALSE;
// 			}else{														//If the IMU is in normal mode, switch to the next configuration.
// 				u1_Wait_rst_IMU = U1MIN;
// 			}
// 		}
// 	}
// 	return U1TRUE;
// }

// ////////////////////////////////////////////////////////////////////////////////////////////////////
// //	Name:			Configure IMU
// //	Function:		U1_IMU_config()
// //	Argument:		- ST_ASM330LHH_HANDLE pst_imu_handle: Handle to IMU instance
// //	Return value:	- U1TRUE if successful, U1FALSE otherwise
// //	Create:			2025.11.07 L.Phu	New
// //	Remarks:		- 
// //
// ////////////////////////////////////////////////////////////////////////////////////////////////////
// U1 U1_IMU_config(ST_ASM330LHH_HANDLE pst_imu_handle)
// {
// 	U1 au1_i;
// 	for(au1_i = U1MIN; au1_i < U1_NUM_OF_CFG; au1_i++){
// 		if(u1_Write_IMU_register(pst_imu_handle, cu1_Data_Cfg[au1_i], cu1_Register_Cfg[au1_i]) != U1TRUE){
// 			ASM330_LOGE("IMU notification: Error to configure IMU (communication fail!)");
// 			return U1FALSE;
// 		}else{
// 			ASM330_LOGI("IMU notification: Configure IMU - Register: 0x%02X, Data: 0x%02X", cu1_Register_Cfg[au1_i], cu1_Data_Cfg[au1_i]);
// 		}
// 	}
// 	return U1TRUE;
// }

// ////////////////////////////////////////////////////////////////////////////////////////////////////
// //	Name:			Read IMU data
// //	Function:		U1_IMU_read_data()
// //	Argument:		- ST_ASM330LHH_HANDLE pst_imu_handle: Handle to IMU instance
// //					- ST_ACCEL_RAW_DATA *apst_Accel_raw_data: pointer to store X,Y,Z raw values
// //					- ST_GYRO_RAW_DATA *apst_Gyro_raw_data: pointer to store X,Y,Z raw values
// //					- S2 *ps2_Temp_data: pointer to store temperature raw values
// //	Return value:	- U1TRUE if successful, U1FALSE otherwise
// //	Create:			2025.11.07 L.Phu	New
// //	Remarks:		- 
// //
// ////////////////////////////////////////////////////////////////////////////////////////////////////
// U1 U1_IMU_read_data(ST_ASM330LHH_HANDLE pst_imu_handle, ST_ACCEL_RAW_DATA *apst_Accel_raw_data, ST_GYRO_RAW_DATA *apst_Gyro_raw_data, S2 *ps2_Temp_data)
// {
// 	if(u1_Read_Accel_Data(pst_imu_handle, apst_Accel_raw_data) != U1TRUE){
// 		ASM330_LOGE("IMU notification: Error to read accelerometer data!");
// 		return U1FALSE;
// 	}
// 	if(u1_Read_Gyro_Data(pst_imu_handle, apst_Gyro_raw_data) != U1TRUE){
// 		ASM330_LOGE("IMU notification: Error to read gyroscope data!");
// 		return U1FALSE;
// 	}
// 	if(u1_Read_Temp_Data(pst_imu_handle, ps2_Temp_data) != U1TRUE){
// 		ASM330_LOGE("IMU notification: Error to read temperature data!");
// 		return U1FALSE;
// 	}
// 	return U1TRUE;
// }