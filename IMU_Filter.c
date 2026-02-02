//==================================================================================================
//
//	File Name		IMU_Filter.c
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

#include "Def.h"
#include "IMU_Filter.h"
#include "Matrix.h"
//==================================================================================================
//	Local define
//==================================================================================================
#define M_PI		            3.14159265358979323846
#define EPS						((float)1e-10)									//Epsilon for numerical stability
#define DELTA_T					((float)0.1)                        			//Sampling time
#define IMU_ACC_VAR				((float)0.1)									//Accelerometer variance
#define IMU_GYRO_VAR			((float)0.25)									//Gyroscope variance
#define ERR_ACC_VAR				((float)(IMU_ACC_VAR * DELTA_T * DELTA_T))		//Process noise variance for position
#define ERR_GYRO_VAR			((float)(IMU_GYRO_VAR * DELTA_T * DELTA_T))		//Process noise variance for velocity
#define GNSS_VAR				((float)0.01)									//GNSS measurement variance
#define GRAVITY					((float)9.81)									//Gravity acceleration

#if IMU_FILTER
	#define IMU_FILTER_LOGI(fmt, ...) LOG_I(TAG, fmt, ##__VA_ARGS__)
	#define IMU_FILTER_LOGE(fmt, ...) LOG_E(TAG, fmt, ##__VA_ARGS__)
#else
	#define IMU_FILTER_LOGI(fmt, ...)
	#define IMU_FILTER_LOGE(fmt, ...)
#endif
//==================================================================================================
//	Local define I/O
//==================================================================================================

//==================================================================================================
//	Local Struct Template
//==================================================================================================

//==================================================================================================
//	Local RAM (�����l�t��RAM�́A�g�p���Ȃ�)
//==================================================================================================
static ST_KALMAN_FILTER st_Kf_roll;
static ST_KALMAN_FILTER st_Kf_pitch;
static ST_KALMAN_PARAM st_Kp;
static ST_ES_EKF st_ESEKF_element = {
	.st_Param = {
		.f_Gravity = {{0.0f}, {0.0f}, {-GRAVITY}},
		.f_H = {{1, 0, 0, 0, 0, 0, 0, 0, 0},
				{0, 1, 0, 0, 0, 0, 0, 0, 0},
				{0, 0, 1, 0, 0, 0, 0, 0, 0},},
		.f_L = {{0, 0, 0, 0, 0, 0},
				{0, 0, 0, 0, 0, 0},
				{0, 0, 0, 0, 0, 0},
				{1, 0, 0, 0, 0, 0},
				{0, 1, 0, 0, 0, 0},
				{0, 0, 1, 0, 0, 0},
				{0, 0, 0, 1, 0, 0},
				{0, 0, 0, 0, 1, 0},
				{0, 0, 0, 0, 0, 1},},
		.f_R = {{GNSS_VAR, 0, 0},
				{0, GNSS_VAR, 0},
				{0, 0, GNSS_VAR},},
		.f_Q_var = {{ERR_ACC_VAR, 0, 0, 0, 0, 0},
					{0, ERR_ACC_VAR, 0, 0, 0, 0},
					{0, 0, ERR_ACC_VAR, 0, 0, 0},
					{0, 0, 0, ERR_GYRO_VAR, 0, 0},
					{0, 0, 0, 0, ERR_GYRO_VAR, 0},
					{0, 0, 0, 0, 0, ERR_GYRO_VAR},}
	}
};

static const float fc_eyes[9][9] = {{1, 0, 0, 0, 0, 0, 0, 0, 0},
									{0, 1, 0, 0, 0, 0, 0, 0, 0},
									{0, 0, 1, 0, 0, 0, 0, 0, 0},
									{0, 0, 0, 1, 0, 0, 0, 0, 0},
									{0, 0, 0, 0, 1, 0, 0, 0, 0},
									{0, 0, 0, 0, 0, 1, 0, 0, 0},
									{0, 0, 0, 0, 0, 0, 1, 0, 0},
									{0, 0, 0, 0, 0, 0, 0, 1, 0},
									{0, 0, 0, 0, 0, 0, 0, 0, 1}};

static ST_COORDINATE st_Coor_marker;
//==================================================================================================
//	Local ROM
//==================================================================================================

//==================================================================================================
//	Local Function Prototype
//==================================================================================================
static void Kalman_predict(ST_KALMAN_FILTER *apst_Kf_element, float af_New_rate);
static void Kalman_update(ST_KALMAN_FILTER *apst_Kf_element, float *af_Measured_angle);

static void Linearlize_motion_model(float af_Motion_model[9][9], ST_ACCEL_DATA ast_Accel_data, float af_Cns[3][3]);
static void Compute_P_covariance(void);
static void Compute_Kalman_gain(float af_K_mat[9][3]);
static void Compute_Error_state(float af_Pgnss_mat[3][1], float af_K_mat[9][3], float af_delta_x[9][1]);
static void Compute_Corrected_cov(float af_K_mat[9][3]);
static U1 Convert_position_to_coordinate(ST_COORDINATE *apst_coordinate);
static void Convert_coordinate_to_position(ST_COORDINATE ast_Coordinate, float *apf_Xgnss, float *apf_Ygnss);

static void Position_estimate(ST_ACCEL_DATA ast_Accel_data, float af_Cns[3][3]);
static void Velocity_estimate(ST_ACCEL_DATA ast_Accel_data, float af_Cns[3][3]);
static void Quaternion_estimate(ST_GYRO_DATA ast_Gyro_data);
//==================================================================================================
//	Source Code
//==================================================================================================

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Coordinate_Init
//	Function:		Coordinate_Init()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.10.27 L.Phu	New
//	Change:			-
//	Remarks:		- This function called when the first time received GPS signal to initialize coordinate
//					and parameter related (ES EKF)
////////////////////////////////////////////////////////////////////////////////////////////////////
void Coordinate_Init(float af_Latitude, float af_Longtitude)
{
	st_Coor_marker.f_Latitude = af_Latitude;
	st_Coor_marker.f_Longtitude = af_Longtitude;
	st_Coor_marker.f_Altitude = 0;
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			IMU Filter Initialize
//	Function:		IMU_Filter_Init()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.10.27 L.Phu	New
//	Change:			-
//	Remarks:		- 
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void IMU_Filter_Init()
{
	// Initialize Kalman filter structures 
	st_Kf_roll = (ST_KALMAN_FILTER){0};
	st_Kf_pitch = (ST_KALMAN_FILTER){0};
	st_Kp = (ST_KALMAN_PARAM){.f_Q_angle = 0.01f,
							  .f_Q_bias = 0.0003f,
							  .f_R_measure = 0.003f
	};
	st_Kf_roll.param = &st_Kp;
	st_Kf_pitch.param = &st_Kp;
	
	// Initialize Error State - Extended Kalman Filter structures
	st_ESEKF_element.f_Pos[0][0] = 0;
	st_ESEKF_element.f_Pos[1][0] = 0;
	st_ESEKF_element.f_Pos[2][0] = 0;

	st_ESEKF_element.f_Vel[0][0] = 0;
	st_ESEKF_element.f_Vel[1][0] = 0;
	st_ESEKF_element.f_Vel[2][0] = 0;

	st_ESEKF_element.f_Quat[0][0] = 1;
	st_ESEKF_element.f_Quat[1][0] = 0;
	st_ESEKF_element.f_Quat[2][0] = 0;
	st_ESEKF_element.f_Quat[3][0] = 0;

	memcpy(st_ESEKF_element.f_F_jacobian, fc_eyes, sizeof(fc_eyes));

	memset(st_ESEKF_element.f_P_cov, 0, sizeof(st_ESEKF_element.f_P_cov));
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Kalman predict
//	Function:		Kalman_predict()
//	Argument:		- None
//	Return value:	- None
//	Create:			2025.10.27 L.Phu	New
//	Change:			-
//	Remarks:		- 
//
////////////////////////////////////////////////////////////////////////////////////////////////////
static void Kalman_predict(ST_KALMAN_FILTER *apst_Kf_element, float af_New_rate)
{
	const ST_KALMAN_PARAM *apst_Param = apst_Kf_element->param;

	// Subtract bias from the measured rate
	apst_Kf_element->f_Rate = af_New_rate - apst_Kf_element->f_Bias;

	// Predict the angle estimate
	apst_Kf_element->f_Angle += DELTA_T * apst_Kf_element->f_Rate;

	// Update the covariance matrix P
	apst_Kf_element->f_P[0][0] += DELTA_T * ((DELTA_T * apst_Kf_element->f_P[1][1]) - apst_Kf_element->f_P[0][1] - apst_Kf_element->f_P[1][0] + apst_Param->f_Q_angle);
	apst_Kf_element->f_P[0][1] -= DELTA_T * apst_Kf_element->f_P[1][1];
	apst_Kf_element->f_P[1][0] -= DELTA_T * apst_Kf_element->f_P[1][1];
	apst_Kf_element->f_P[1][1] += apst_Param->f_Q_bias * DELTA_T;
}
////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Kalman update
//	Function:		Kalman_update()
//	Argument:		- None
//	Return value:	- None
//	Create:			2025.10.27 L.Phu	New
//	Change:			-
//	Remarks:		- 
//
////////////////////////////////////////////////////////////////////////////////////////////////////
static void Kalman_update(ST_KALMAN_FILTER *apst_Kf_element, float *af_Measured_angle)
{
	const ST_KALMAN_PARAM *apst_Param = apst_Kf_element->param;

	// Compute the innovation (measurement residual)
	float af_y = *af_Measured_angle - apst_Kf_element->f_Angle;

	// Compute the innovation covariance
	float af_S = apst_Kf_element->f_P[0][0] + apst_Param->f_R_measure;

	// Compute the Kalman gain
	float af_K0 = apst_Kf_element->f_P[0][0] / af_S;
	float af_K1 = apst_Kf_element->f_P[1][0] / af_S;

	// Update the estimates
	apst_Kf_element->f_Angle += af_K0 * af_y;
	apst_Kf_element->f_Bias  += af_K1 * af_y;

	// Update the covariance matrix
	float P00_temp = apst_Kf_element->f_P[0][0];
	float P01_temp = apst_Kf_element->f_P[0][1];

	apst_Kf_element->f_P[0][0] -= af_K0 * P00_temp;
	apst_Kf_element->f_P[0][1] -= af_K0 * P01_temp;
	apst_Kf_element->f_P[1][0] -= af_K1 * P00_temp;
	apst_Kf_element->f_P[1][1] -= af_K1 * P01_temp;
}
////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Kalman filter
//	Function:		Kalman_filter()
//	Argument:		- 
//	Return value:	- Angle data (pitch, roll) after filtered
//	Create:			2025.10.27 L.Phu	New
//	Change:			-
//	Remarks:		- 
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void Kalman_filter(ST_GYRO_DATA ast_Gyro_data, ST_ANGLE_DATA *apst_Angle_data)
{
	// Process roll
	Kalman_predict(&st_Kf_roll, ast_Gyro_data.f_Gyro_x);
	Kalman_update(&st_Kf_roll, &apst_Angle_data->f_Roll);

	// Process pitch
	Kalman_predict(&st_Kf_pitch, ast_Gyro_data.f_Gyro_y);
	Kalman_update(&st_Kf_pitch, &apst_Angle_data->f_Pitch);
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Linearlize motion model
//	Function:		Linearlize_motion_model()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		Linearlize the motion model using Jacobian
////////////////////////////////////////////////////////////////////////////////////////////////////
static void Linearlize_motion_model(float af_Motion_model[9][9], ST_ACCEL_DATA ast_Accel_data, float af_Cns[3][3]){
	//Motion model matrix
	//[[I(3x3) I(3x3)*delta_t 0(3x3)],							//Row 1	--> 1 2 3
	// [0(3x3) I(3x3) -skew_symmetric(C_ns * accel)*delta_t],	//Row 2
	// [0(3x3) 0(3x3) I(3x3)]									//Row 3

	af_Motion_model[0][3] = DELTA_T;
	af_Motion_model[1][4] = DELTA_T;
	af_Motion_model[2][5] = DELTA_T;

	//Transfer acceleration to matrix
	float af_Accel_mat[3][1];
	af_Accel_mat[0][0] = ast_Accel_data.f_Accel_x;
	af_Accel_mat[1][0] = ast_Accel_data.f_Accel_y;
	af_Accel_mat[2][0] = ast_Accel_data.f_Accel_z;

	//Calculation skew_symmetric(C_ns * accel)
	float af_Sub_mult[3][1];
	Mult_matrix_matrix((float *)af_Cns, (float *)af_Accel_mat, (float *)af_Sub_mult, 3, 3, 1);
	float af_Skew_mat[3][3];
	Skew_symmetric_matrix(af_Sub_mult, af_Skew_mat);

	//Skew matrix * -delta_t
	float af_Sub_mat[3][3];
	Mult_matrix_param((float *)af_Skew_mat, -DELTA_T, (float *)af_Sub_mat, 3, 3);

	//Assign Skew matrix to motion model matrix
	U1 au1_i, au1_j;
	for(au1_i = U1MIN; au1_i < 3; au1_i++){
		for(au1_j = U1MIN; au1_j < 3; au1_j++){
			af_Motion_model[au1_i + 3][au1_j + 6] = af_Sub_mat[au1_i][au1_j];
		}
	}
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Compute P covariance matrix
//	Function:		Compute_P_covariance()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		Computing the covariance by the propagate uncertainty
////////////////////////////////////////////////////////////////////////////////////////////////////
static void Compute_P_covariance(void){
	//P_cov = F.P_cov_prev.F(t) + L.Q.L(t) (which t is transpose matrix)
	float af_P_cov_prev[9][9];
	memcpy(af_P_cov_prev, st_ESEKF_element.f_P_cov, sizeof(af_P_cov_prev));

	//af_term1_sub = F.P_cov_prev
	float af_term1_sub[9][9];
	Mult_matrix_matrix((float *)st_ESEKF_element.f_F_jacobian, (float *)af_P_cov_prev, (float *)af_term1_sub, 9, 9, 9);

	//Transpose F matrix
	float af_F_jacobian_T[9][9];
	Transpose_matrix((float *)st_ESEKF_element.f_F_jacobian, (float *)af_F_jacobian_T, 9, 9);

	//af_term1_mat = af_term1_sub * F_Transpose
	float af_term1_mat[9][9];
	Mult_matrix_matrix((float *)af_term1_sub, (float *)af_F_jacobian_T, (float *)af_term1_mat, 9, 9, 9);

	//af_term2_sub = L.Q
	float af_term2_sub[9][6];
	Mult_matrix_matrix((float *)st_ESEKF_element.st_Param.f_L, (float *)st_ESEKF_element.st_Param.f_Q_var, (float *)af_term2_sub, 9, 6, 6);

	//Transpose L matrix
	float af_L_T[6][9];
	Transpose_matrix((float *)st_ESEKF_element.st_Param.f_L, (float *)af_L_T, 6, 9);

	//af_term2_mat = af_term2_sub * L_Transpose
	float af_term2_mat[9][9];
	Mult_matrix_matrix((float *)af_term2_sub, (float *)af_L_T, (float *)af_term2_mat, 9, 6, 9);

	//P_cov = af_term1_mat + af_term2_mat
	Sum_matrix((float *)af_term1_mat, (float *)af_term2_mat, (float *)st_ESEKF_element.f_P_cov, 9, 9);
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Compute Kalman gain
//	Function:		Compute_Kalman_gain()
//	Argument:		-  
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- Computing Kalman gain at Error state Extended Kalman Filter
//
////////////////////////////////////////////////////////////////////////////////////////////////////
static void Compute_Kalman_gain(float af_K_mat[9][3]){

	//Kalman gain calculation formular
	//K = P_cov * H_T * S (which H_T is measurement model Jacobian transpose matrix, S is innovation covariance matrix)
	//Compute innovation covariance S = inverse(H * P_cov * H_T + R)
	float af_S_mat[3][3];

	//af_term1_inv = H * P_cov
	float af_term1_inv[3][9];
	Mult_matrix_matrix((float *)st_ESEKF_element.st_Param.f_H, (float *)st_ESEKF_element.f_P_cov, (float *)af_term1_inv, 3, 9, 9);

	//Transpose H matrix
	float af_H_T[9][3];
	Transpose_matrix((float *)st_ESEKF_element.st_Param.f_H, (float *)af_H_T, 9, 3);

	//af_term2_inv = af_term1_inv * H_T
	float af_term2_inv[3][3];
	Mult_matrix_matrix((float *)af_term1_inv, (float *)af_H_T, (float *)af_term2_inv, 3, 9, 3);

	//af_S_before_inv = af_term2_inv + R
	float af_S_before_inv[3][3];
	Sum_matrix((float *)af_term2_inv, (float *)st_ESEKF_element.st_Param.f_R, (float *)af_S_before_inv, 3, 3);

	//Inverse S matrix
	Inverse_matrix_3x3(af_S_before_inv, af_S_mat);

	//af_Sub_cal_K = P_cov * H_T
	float af_Sub_cal_K[9][3];
	Mult_matrix_matrix((float *)st_ESEKF_element.f_P_cov, (float *)af_H_T, (float *)af_Sub_cal_K, 9, 9, 3);

	//Calculate Kalman gain
	Mult_matrix_matrix((float *)af_Sub_cal_K, (float *)af_S_mat, (float *)af_K_mat, 9, 3, 3);
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Compute Error state
//	Function:		Compute_Error_state()
//	Argument:		-  
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- Computing Error state for correct predicted state
//
////////////////////////////////////////////////////////////////////////////////////////////////////
static void Compute_Error_state(float af_Pgnss_mat[3][1], float af_K_mat[9][3], float af_delta_x[9][1]){
	//Error state calculation formular
	//af_delta_x = K * (P_gnss - P_est)

	//Calculate -P_est
	float af_Pos_sub[3][1];
	Mult_matrix_param((float *)st_ESEKF_element.f_Pos, -1, (float *)af_Pos_sub, 3, 1);

	//Calculate P_gnss - P_est
	float af_Pos_err[3][1];
	Sum_matrix((float *)af_Pgnss_mat, (float *)af_Pos_sub, (float *)af_Pos_err, 3, 1);

	//Calculate Error state
	Mult_matrix_matrix((float *)af_K_mat, (float *)af_Pos_err, (float *)af_delta_x, 9, 3, 1);
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Compute corrected covariance
//	Function:		Compute_Corrected_cov()
//	Argument:		-  
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- Computing corrected covariance state
//
////////////////////////////////////////////////////////////////////////////////////////////////////
static void Compute_Corrected_cov(float af_K_mat[9][3]){
	//Calculation formular: P_cov = (I - K.H)P_cov

	//af_term1_sub = K.H
	float af_term1_sub[9][9];
	Mult_matrix_matrix((float *)af_K_mat, (float *)st_ESEKF_element.st_Param.f_H, (float *)af_term1_sub, 9, 3, 9);

	//af_term2_sub = -af_term1_sub
	float af_term2_sub[9][9];
	Mult_matrix_param((float *)af_term1_sub, -1, (float *)af_term2_sub, 9, 9);

	//af_term3_sub = I + af_term2_sub
	float af_term3_sub[9][9];
	Sum_matrix((float *)fc_eyes, (float *)af_term2_sub, (float *)af_term3_sub, 9, 9);
	
	//Compute covariance: P_cov = af_term3_sub.P_cov
	float af_P_bf_correct[9][9];
	memcpy(af_P_bf_correct, st_ESEKF_element.f_P_cov, sizeof(af_P_bf_correct));
	Mult_matrix_matrix((float *)af_term3_sub, (float *)af_P_bf_correct, (float *)st_ESEKF_element.f_P_cov, 9, 9, 9);
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Convert position estimate to coordinate
//	Function:		Covert_position_to_coordinate()
//	Argument:		-  
//	Return value:	- U1TRUE if vehicle is move, U1FALSE if it is stationary
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- Covert position estimate to coordinate
//
////////////////////////////////////////////////////////////////////////////////////////////////////
static U1 Convert_position_to_coordinate(ST_COORDINATE *apst_Coordinate){
	if(fabsf(st_ESEKF_element.f_Pos[0][0]) < EPS && fabsf(st_ESEKF_element.f_Pos[1][0]) < EPS){
		IMU_FILTER_LOGI("The vehicle is stationary, maintaining its coordinates!");
		return U1FALSE;
	}
	float f_Earth_radius = 6378137.0; 												//Earth radius in meters
	float f_Bearing_angle;															//Bearing angle of vehicle
	float f_Distance;																//Distance travelled
	float f_Angular_dis;															//Angular distance
	float af_Latitude_prev_rad = st_Coor_marker.f_Latitude * M_PI / 180;				//Latitude degree to radian
	float af_Longtitude_prev_rad = st_Coor_marker.f_Longtitude * M_PI / 180;			//Longtitude degree to radian
	//Check Quadrant
	if((st_ESEKF_element.f_Pos[0][0] >= 0 && st_ESEKF_element.f_Pos[1][0] >= 0) ||
	   (st_ESEKF_element.f_Pos[0][0] <= 0 && st_ESEKF_element.f_Pos[1][0] <= 0)){
		//Quadrant I or III
		if(st_ESEKF_element.f_Pos[0][0] >= 0 ){
			//Quadrant I
			f_Bearing_angle = 0;
		}else{
			//Quadrant III
			f_Bearing_angle = M_PI;
		}
		//Calculate bearing angle
		f_Bearing_angle += atan2f(fabsf(st_ESEKF_element.f_Pos[0][0]), fabsf(st_ESEKF_element.f_Pos[1][0]));
	}else{
		//Quadrant II or IV
		if(st_ESEKF_element.f_Pos[0][0] >= 0 ){
			//Quadrant II
			f_Bearing_angle = M_PI / 2;
		}else{
			//Quadrant IV
			f_Bearing_angle = 3 * M_PI / 2;
		}
		//Calculate bearing angle
		f_Bearing_angle += atan2f(fabsf(st_ESEKF_element.f_Pos[1][0]), fabsf(st_ESEKF_element.f_Pos[0][0]));
	}
	//Calculate Distance
	f_Distance = sqrtf(st_ESEKF_element.f_Pos[0][0] * st_ESEKF_element.f_Pos[0][0] + st_ESEKF_element.f_Pos[1][0] * st_ESEKF_element.f_Pos[1][0]);
	//Convert to coordinate
	f_Angular_dis = f_Distance/f_Earth_radius;
	// Compute new latitude (radians) first, because longitude formula needs sin(lat2)
	const float af_Latitude_new_rad = asinf(
		sinf(af_Latitude_prev_rad) * cosf(f_Angular_dis) +
		cosf(af_Latitude_prev_rad) * sinf(f_Angular_dis) * cosf(f_Bearing_angle)
	);

	apst_Coordinate->f_Latitude = af_Latitude_new_rad * (180.0f / M_PI);
	apst_Coordinate->f_Longtitude = (af_Longtitude_prev_rad + atan2f(
		sinf(f_Bearing_angle) * sinf(f_Angular_dis) * cosf(af_Latitude_prev_rad),
		cosf(f_Angular_dis) - sinf(af_Latitude_prev_rad) * sinf(af_Latitude_new_rad)
	)) * (180.0f / M_PI);

	return U1TRUE;
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Convert coordinate to position estimate
//	Function:		Covert_coordinate_to_position()
//	Argument:		-  
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- Convert coordinate GNSS to position estimate
//
////////////////////////////////////////////////////////////////////////////////////////////////////
static void Convert_coordinate_to_position(ST_COORDINATE ast_Coordinate, float *apf_Xgnss, float *apf_Ygnss){
	float af_Earth_radius = 6378137.0; 												//Earth radius in meters
	float af_Latitude_prev_rad = st_Coor_marker.f_Latitude * M_PI / 180.0f;			//Latitude degree to radian
	float af_Longtitude_prev_rad = st_Coor_marker.f_Longtitude * M_PI / 180.0f;		//Longtitude degree to radian
	float af_Latitude_curr_rad = ast_Coordinate.f_Latitude * M_PI / 180.0f;			//Latitude degree to radian
	float af_Longtitude_curr_rad = ast_Coordinate.f_Longtitude * M_PI / 180.0f;		//Longtitude degree to radian

	float af_a = sin((af_Latitude_curr_rad - af_Latitude_prev_rad)/2) * sin((af_Latitude_curr_rad - af_Latitude_prev_rad)/2) + 
					cos(af_Latitude_prev_rad) * cos(af_Latitude_curr_rad) * sin((af_Longtitude_curr_rad - af_Longtitude_prev_rad)/2) * 
						sin((af_Longtitude_curr_rad - af_Longtitude_prev_rad)/2);
	float af_c = 2 * atan2f(sqrtf(af_a), sqrtf(1 - af_a));
	float af_distance = af_Earth_radius * af_c;

	float af_bearing = atan2f(sin(af_Longtitude_curr_rad - af_Longtitude_prev_rad) * cos(af_Latitude_curr_rad), 
								cos(af_Latitude_prev_rad) * sin(af_Latitude_curr_rad) - sin(af_Latitude_prev_rad) * cos(af_Latitude_curr_rad) * 
									cos(af_Longtitude_curr_rad - af_Longtitude_prev_rad));
	// To prevent negative angle
	if (af_bearing < 0){
		af_bearing += 2*M_PI;
	}
	//Calculate position estimate from coordinate
	*apf_Xgnss = af_distance * sin(af_bearing);
	*apf_Ygnss = af_distance * cos(af_bearing);
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Position estimate
//	Function:		Position_estimate()
//	Argument:		-  
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- Estimate the position of the device based on acceleration data from the IMU
//
////////////////////////////////////////////////////////////////////////////////////////////////////
static void Position_estimate(ST_ACCEL_DATA ast_Accel_data, float af_Cns[3][3]){
	float af_Pos_prev[3][1];
	memcpy(af_Pos_prev, st_ESEKF_element.f_Pos, sizeof(af_Pos_prev));
	//Position estimate algorithm
	//P_est = P_est + V_est * dt + 1/2(dt**2)(f_Cns * accel + g) = P_est + P_vest + P_aest

	//Calculate P_vest
	float f_P_vest[3][1];
	Mult_matrix_param((float *)st_ESEKF_element.f_Vel, DELTA_T, (float *)f_P_vest, 3, 1);

	//Calculate P_aest
	//Transfer acceleration to matrix
	float f_Accel_mat[3][1];
	f_Accel_mat[0][0] = ast_Accel_data.f_Accel_x;
	f_Accel_mat[1][0] = ast_Accel_data.f_Accel_y;
	f_Accel_mat[2][0] = ast_Accel_data.f_Accel_z;

	//Acceleration rotation	(F_Cns * f)
	float f_RotA[3][1];
	Mult_matrix_matrix((float *)af_Cns, (float *)f_Accel_mat, (float *)f_RotA, 3, 3, 1);
	
	//Neglect gravity acceleration (f_RotA + g)
	float f_A[3][1];
	Sum_matrix((float *)f_RotA, (float *)st_ESEKF_element.st_Param.f_Gravity, (float *)f_A, 3, 1);

	//Calculate P_aest
	float f_P_aest[3][1];
	float f_Sub = 0.5 * DELTA_T * DELTA_T;
	Mult_matrix_param((float *)f_A, f_Sub, (float *)f_P_aest, 3, 1);

	//Position estimate
	float f_Sub_pest[3][1];
	Sum_matrix((float *)f_P_vest, (float *)f_P_aest, (float *)f_Sub_pest, 3, 1);
	Sum_matrix((float *)af_Pos_prev, (float *)f_Sub_pest, (float *)st_ESEKF_element.f_Pos, 3, 1);
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Velocity estimate
//	Function:		Velocity_estimate()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- Estimate the velocity of the device based on acceleration data from the IMU 
//
////////////////////////////////////////////////////////////////////////////////////////////////////
static void Velocity_estimate(ST_ACCEL_DATA ast_Accel_data, float af_Cns[3][3]){
	float af_Vel_prev[3][1];
	memcpy(af_Vel_prev, st_ESEKF_element.f_Vel, sizeof(af_Vel_prev));
	//Velocity estimate algorithm
	//V_est = V_est + (f_Cns * accel + g) * dt = V_est + V_aest

	//Calculate V_aest
	//Transfer acceleration to matrix
	float f_Accel_mat[3][1];
	f_Accel_mat[0][0] = ast_Accel_data.f_Accel_x;
	f_Accel_mat[1][0] = ast_Accel_data.f_Accel_y;
	f_Accel_mat[2][0] = ast_Accel_data.f_Accel_z;

	//Acceleration rotation	(F_Cns * f)
	float f_RotA[3][1];
	Mult_matrix_matrix((float *)af_Cns, (float *)f_Accel_mat, (float *)f_RotA, 3, 3, 1);
	
	//Neglect gravity acceleration (f_RotA + g)
	float f_A[3][1];
	Sum_matrix((float *)f_RotA, (float *)st_ESEKF_element.st_Param.f_Gravity, (float *)f_A, 3, 1);

	//Calculate f_A * dt
	float f_V_aest[3][1];
	Mult_matrix_param((float *)f_A, DELTA_T, (float *)f_V_aest, 3, 1);

	//Velocity estimate
	Sum_matrix((float *)af_Vel_prev, (float *)f_V_aest, (float *)st_ESEKF_element.f_Vel, 3, 1);
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Quaternion estimate
//	Function:		Quaternion_estimate()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- Estimate the quaternion of the device based on gyroscope data from the IMU 
//
////////////////////////////////////////////////////////////////////////////////////////////////////
static void Quaternion_estimate(ST_GYRO_DATA ast_Gyro_data){
	float af_Quat_prev[4][1];
	memcpy(af_Quat_prev, st_ESEKF_element.f_Quat, sizeof(af_Quat_prev));
	//Initialize quaternion calculate by axis angle
	float af_Quat_axs[4][1];
	//Calculate Axis angle
	float af_Axis_angle[3];
	af_Axis_angle[0] = ast_Gyro_data.f_Gyro_x * DELTA_T;
	af_Axis_angle[1] = ast_Gyro_data.f_Gyro_y * DELTA_T;
	af_Axis_angle[2] = ast_Gyro_data.f_Gyro_z * DELTA_T;
	//Convert axis angle to quaternion
	Axis_angle_to_Quat(af_Quat_axs, af_Axis_angle);
	//Use multiple right to calculate (q * q_est(past))
	Quat_mult(af_Quat_axs, af_Quat_prev, st_ESEKF_element.f_Quat, U1OFF);
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Prediction step
//	Function:		Prediction_step()
//	Argument:		-  
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- Through ES EKF, predict the position, velocity and quaternion of the device based on data from the IMU
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void Prediction_step(ST_ACCEL_DATA ast_Accel_data, ST_GYRO_DATA ast_Gyro_data){
	//Convert quaternion element to matrix
	float af_Cns[3][3];
	Quat_to_matrix(st_ESEKF_element.f_Quat, af_Cns);

	//Position estimate
	Position_estimate(ast_Accel_data, af_Cns);

	//Velocity estimate
	Velocity_estimate(ast_Accel_data, af_Cns);

	//Quaternion estimate
	Quaternion_estimate(ast_Gyro_data);

	//Linearlize the motion model and compute Jacobians
	Linearlize_motion_model(st_ESEKF_element.f_F_jacobian, ast_Accel_data, af_Cns);

	//Propagate uncertainty to calculate P covariance
	Compute_P_covariance();
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Measurement update
//	Function:		Measurement_update()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- When receive data from GNSS, this function called
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void Measurement_update(ST_COORDINATE ast_Coordinate_data){
	//Convert coordinate to position
	float af_Xgnss, af_Ygnss, af_Zgnss = 0.0f;
	Convert_coordinate_to_position(ast_Coordinate_data, &af_Xgnss, &af_Ygnss);
	//Initialize position matrix from GNSS data
	float af_Pgnss_mat[3][1];
	af_Pgnss_mat[0][0] = af_Xgnss;
	af_Pgnss_mat[1][0] = af_Ygnss;
	af_Pgnss_mat[2][0] = af_Zgnss;

	//Compute Kalman gain
	float af_K_mat[9][3];
	Compute_Kalman_gain(af_K_mat);

	//Compute Error state
	float af_delta_x[9][1];
	Compute_Error_state(af_Pgnss_mat, af_K_mat, af_delta_x);

	//Correct position state
	st_ESEKF_element.f_Pos[0][0] = st_ESEKF_element.f_Pos[0][0] + af_delta_x[0][0];
	st_ESEKF_element.f_Pos[1][0] = st_ESEKF_element.f_Pos[1][0] + af_delta_x[1][0];
	st_ESEKF_element.f_Pos[2][0] = st_ESEKF_element.f_Pos[2][0] + af_delta_x[2][0];

	//Correct velocity state
	st_ESEKF_element.f_Vel[0][0] = st_ESEKF_element.f_Vel[0][0] + af_delta_x[3][0];
	st_ESEKF_element.f_Vel[1][0] = st_ESEKF_element.f_Vel[1][0] + af_delta_x[4][0];
	st_ESEKF_element.f_Vel[2][0] = st_ESEKF_element.f_Vel[2][0] + af_delta_x[5][0];

	//Correct quaternion state
	float af_Quat_err[3];
	af_Quat_err[0] = af_delta_x[6][0];
	af_Quat_err[1] = af_delta_x[7][0];
	af_Quat_err[2] = af_delta_x[8][0];
	Euler_to_Quat(st_ESEKF_element.f_Quat, af_Quat_err);

	//Compute correted covariance
	Compute_Corrected_cov(af_K_mat);
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Update GNSS data
//	Function:		Update_GNSS_data()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- This function called when send GNSS data
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void Update_GNSS_data(ST_COORDINATE *apst_Coordinate_data){
	//Check whether the vehicle is moving or not
	if(Convert_position_to_coordinate(apst_Coordinate_data) != U1FALSE){
		IMU_FILTER_LOGI("Coordinate of vehicle: Latitude (%.6f), Longtitude (%.6f)", apst_Coordinate_data->f_Latitude, apst_Coordinate_data->f_Longtitude);	
	}
	//Consider resetting the position to avoid overflow when using the float data type.
}