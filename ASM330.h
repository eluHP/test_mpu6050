
//==================================================================================================
//
// 	File Name		ASM330.h
//	Customer
//	Coding			L.Phu
//	History			Ver.0.01	
//	Outline			Driver ASM330 header file
//
//==================================================================================================
//==================================================================================================
//	Local Compile Option
//==================================================================================================
#ifndef ASM330_H
#define ASM330_H
#include "Def.h"

//==================================================================================================
//	Local define
//==================================================================================================

//==================================================================================================
//	Struct Template
//==================================================================================================
/**
 * @brief 	Struct of accelerometer's data. 
 *  
 */
typedef struct
{
    float f_Accel_x;
    float f_Accel_y;
    float f_Accel_z;
}ST_ACCEL_DATA;

/**
 * @brief 	Struct of accelerometer's raw data. 
 *  
 */
typedef struct
{
    S2 s2_Accel_x;
    S2 s2_Accel_y;
    S2 s2_Accel_z;
}ST_ACCEL_RAW_DATA;

/**
 * @brief 	Struct of gyroscope's data. 
 *  
 */
typedef struct
{
    float f_Gyro_x;
    float f_Gyro_y;
    float f_Gyro_z;
}ST_GYRO_DATA;

/**
 * @brief 	Struct of gyroscope's raw data. 
 *  
 */
typedef struct
{
    S2 s2_Gyro_x;
    S2 s2_Gyro_y;
    S2 s2_Gyro_z;
}ST_GYRO_RAW_DATA;

/**
 * @brief 	Struct of angle's data. 
 *  
 */
typedef struct
{
    float f_Roll;
    float f_Pitch;
}ST_ANGLE_DATA;
//==================================================================================================
//	Define
//==================================================================================================

//==================================================================================================
//	Function Prototype
//==================================================================================================
// void ASM330_Init(void);
// void ASM330_Release(ST_ASM330LHH_HANDLE pst_imu_handle);
void Convert_raw_data(ST_ACCEL_DATA *apst_Accel_data, ST_ACCEL_RAW_DATA apst_Accel_raw_data, ST_GYRO_DATA *apst_Gyro_data, ST_GYRO_RAW_DATA apst_Gyro_raw_data, S2 *ps2_Temp_data);
void Calculate_angle(ST_ACCEL_DATA apst_Accel_data, ST_ANGLE_DATA *apst_Angle_data);
// U1 U1_IMU_check_id(ST_ASM330LHH_HANDLE pst_imu_handle);
// U1 U1_IMU_reset(ST_ASM330LHH_HANDLE pst_imu_handle);
// U1 U1_IMU_config(ST_ASM330LHH_HANDLE pst_imu_handle);
// U1 U1_IMU_read_data(ST_ASM330LHH_HANDLE pst_imu_handle, ST_ACCEL_RAW_DATA *apst_Accel_raw_data, ST_GYRO_RAW_DATA *apst_Gyro_raw_data, S2 *ps2_Temp_data);

#endif	/* ASM330_H */
/* ************************************* End of File ******************************************** */