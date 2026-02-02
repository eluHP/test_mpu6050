
//==================================================================================================
//
// 	File Name		IMU_Filter.h
//	Customer
//	Coding			L.Phu
//	History			Ver.0.01	
//	Outline			Driver IMU for filter header file
//
//==================================================================================================
//==================================================================================================
//	Local Compile Option
//==================================================================================================
#ifndef IMU_FILTER_H
#define IMU_FILTER_H
#include "Def.h"
#include "ASM330.h"

//==================================================================================================
//	Local define
//==================================================================================================

//==================================================================================================
//	Struct Template
//==================================================================================================

/**
 * @brief 	This defines ID of message sent to IMU queue  
 */
typedef enum
{
	EM_LATITUDE_ID = 0,
	EM_LONGTITUDE_ID,
}EM_IMU_MSG_ID;
/**
 * @brief 	This defines the structure of a message which is sent to the IMU queue  
 */
typedef struct 
{
	EM_IMU_MSG_ID em_msg_id;
	float f_data;
}ST_IMU_QUEUE_MSG;

/**
 * @brief 	Contains the configuration for process and measurement noise. 
 * 
 * 			These values are usually shared between roll and pitch filters. 
 */
typedef struct {
	float f_Q_angle;    				// Process noise variance for the angle
	float f_Q_bias;     				// Process noise variance for the gyro bias
	float f_R_measure;  				// Measurement noise variance
} ST_KALMAN_PARAM;

/**
 * @brief 	Each axis (roll, pitch) should have its own instance of this struct.
 * 
 * 			Holds the dynamic states (angle, bias, covariance matrix).
 */
typedef struct {
	float f_Angle;     				// Estimated angle
	float f_Bias;      				// Estimated gyro bias
	float f_Rate;      				// Unbiased rate (gyro rate minus estimated bias)
	float f_P[2][2];   				// Error covariance matrix
	const ST_KALMAN_PARAM *param; 	// Pointer to shared parameter set
} ST_KALMAN_FILTER;

/**
 * @brief 	Holds the entire constant parameter of ES EKF.
 * 
 * 			Includes motion model matrix, measurement model matrix, gravity vector, 
 *          accelerometer noise variance, gyroscope noise variance and GNSS measurement noise variance.
 */
typedef struct {
	float f_L[9][6];                //Motion model noise Jacobian
	float f_H[3][9];                //Measurement model Jacobian
	float f_Gravity[3][1];          //Gravity vector
	float f_R[3][3];                //Measurement noise covariance (GNSS)
	float f_Q_var[6][6];			//Measurement variance
} ST_PARAM_ES_EKF;

/**
 * @brief 	Holds the entire ES EKF state.
 * 
 * 			Includes position, velocity, quaternion, covariance matrix and constant parameter of ES EKF.
 */
typedef struct {
	float f_Pos[3][1];				//Position estimate
	float f_Vel[3][1];				//Velocity estimate
	float f_Quat[4][1];				//Quaternion estimate
	float f_P_cov[9][9];			//State Covariance
	float f_F_jacobian[9][9];		//Motion model Jacobian
	const ST_PARAM_ES_EKF st_Param;	//Constant parameter
} ST_ES_EKF;

/**
 * @brief 	Holds the entire GNSS coordinate.
 * 
 * 			Includes latitude, longtitude and altitude parameter of GNSS.
 */
typedef struct
{
	float f_Latitude;				//Latitude
	float f_Longtitude;				//Longtitude
	float f_Altitude;				//Altitude
}ST_COORDINATE;
//==================================================================================================
//	Define
//==================================================================================================

//==================================================================================================
//	Function Prototype
//==================================================================================================
void Coordinate_Init(float af_Latitude, float af_Longtitude);
void IMU_Filter_Init(void);
void Kalman_filter(ST_GYRO_DATA ast_Gyro_data, ST_ANGLE_DATA *apst_Angle_data);
void Prediction_step(ST_ACCEL_DATA ast_Accel_data, ST_GYRO_DATA ast_Gyro_data);
void Measurement_update(ST_COORDINATE ast_Coordinate_data);
void Update_GNSS_data(ST_COORDINATE *apst_Coordinate_data);
#endif	/* IMU_FILTER_H */
/* ************************************* End of File ******************************************** */