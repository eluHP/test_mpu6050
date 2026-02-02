//==================================================================================================
//
//	File Name		Matrix.c
//	CPU Type		ESP32-S3-WROOM-1
//	Builder 		ESP-IDF V5.3.1
//
//	Customer
//	Coding			L.Phu
//	History			Ver.0.01	2025.11.27	L.Phu New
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

//==================================================================================================
//	Local define
//==================================================================================================
#define EPS						((float)1e-6)
//==================================================================================================
//	Local define I/O
//==================================================================================================

//==================================================================================================
//	Local Struct Template
//==================================================================================================

//==================================================================================================
//	Local RAM (�����l�t��RAM�́A�g�p���Ȃ�)
//==================================================================================================

//==================================================================================================
//	Local ROM
//==================================================================================================

//==================================================================================================
//	Local Function Prototype
//==================================================================================================

//==================================================================================================
//	Source Code
//==================================================================================================

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Multiple matrix with matrix
//	Function:		Mult_matrix_matrix()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- Multiple matrix with matrix predetermined range of result matrix
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void Mult_matrix_matrix(float *apf_MatrixA, float *apf_MatrixB, float *apf_Result_matrix, U1 au1_rowA, U1 au1_colA, U1 au1_colB)
{
	// apf_MatrixA: rowAxcolA
	// apf_MatrixB: colAxcolB
	// apf_Result_matrix: rowAxcolB
	U1 au1_i, au1_j, au1_k;
	for (au1_i = U1MIN; au1_i < au1_rowA; au1_i++) {
		for (au1_j = U1MIN; au1_j < au1_colB; au1_j++) {
			float af_sum = 0;
			for (au1_k = U1MIN; au1_k < au1_colA; au1_k++) {
				af_sum += apf_MatrixA[au1_i*au1_colA + au1_k] * apf_MatrixB[au1_k*au1_colB + au1_j];
			}
			apf_Result_matrix[au1_i*au1_colB + au1_j] = af_sum;
		}
	}
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Multiple matrix with parameter element
//	Function:		Mult_matrix_param()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- Multiple matrix with parameter element predetermined range of result matrix
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void Mult_matrix_param(float *apf_Matrix_in, float af_param, float *apf_Matrix_out, U1 au1_row, U1 au1_col)
{
	U1 au1_i, au1_j;
	for (au1_i = U1MIN; au1_i < au1_row; au1_i++)
	{
		for (au1_j = U1MIN; au1_j < au1_col; au1_j++)
		{
			U1 au1_index = au1_i * au1_col + au1_j;
			apf_Matrix_out[au1_index] = apf_Matrix_in[au1_index] * af_param;
		}
	}
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Sum matrix
//	Function:		Sum_matrix()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- Sum matrix with matrix predetermined range of result matrix
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void Sum_matrix(float *apf_MatrixA, float *apf_MatrixB, float *apf_Result_matrix, U1 au1_row, U1 au1_col)
{
	U1 au1_i;
	U1 au1_j;
	for (au1_i = U1MIN; au1_i < au1_row; au1_i++)
	{
		for (au1_j = U1MIN; au1_j < au1_col; au1_j++)
		{
			U2 au1_index = au1_i * au1_col + au1_j;
			apf_Result_matrix[au1_index] = apf_MatrixA[au1_index] + apf_MatrixB[au1_index];
		}
	}
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Transpose matrix
//	Function:		Transpose_matrix()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- 
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void Transpose_matrix(float *apf_Matrix_in, float *apf_Matrix_out, U1 au1_row, U1 au1_col)
{
	U1 au1_i, au1_j;
	for (au1_i = U1MIN; au1_i < au1_row; au1_i++) {
		for (au1_j = U1MIN; au1_j < au1_col; au1_j++) {
			apf_Matrix_out[au1_j*au1_row + au1_i] = apf_Matrix_in[au1_i*au1_col + au1_j];
		}
	}
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Skew symmetric matrix
//	Function:		Skew_symmetric_matrix()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- 
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void Skew_symmetric_matrix(float af_Vec[3][1], float af_Skew_Mat[3][3])
{
	af_Skew_Mat[0][0] = 0.0f;           af_Skew_Mat[0][1] = -af_Vec[2][0];  af_Skew_Mat[0][2] = af_Vec[1][0];
	af_Skew_Mat[1][0] = af_Vec[2][0];   af_Skew_Mat[1][1] = 0.0f;           af_Skew_Mat[1][2] = -af_Vec[0][0];
	af_Skew_Mat[2][0] = -af_Vec[1][0];  af_Skew_Mat[2][1] = af_Vec[0][0];   af_Skew_Mat[2][2] = 0.0f;
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Inverse matrix 3x3
//	Function:		Inverse_matrix_3x3()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- 
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void Inverse_matrix_3x3(float af_Matrix_in[3][3], float af_Matrix_out[3][3]){
	float af_Det = af_Matrix_in[0][0] * (af_Matrix_in[1][1] * af_Matrix_in[2][2] - af_Matrix_in[1][2] * af_Matrix_in[2][1]) -
				   af_Matrix_in[0][1] * (af_Matrix_in[1][0] * af_Matrix_in[2][2] - af_Matrix_in[1][2] * af_Matrix_in[2][0]) +
				   af_Matrix_in[0][2] * (af_Matrix_in[1][0] * af_Matrix_in[2][1] - af_Matrix_in[1][1] * af_Matrix_in[2][0]);

	// Guard against singular / near-singular matrices to avoid NaNs/Infs
	if (fabsf(af_Det) < EPS) {
		memset(af_Matrix_out, 0, sizeof(float) * 3 * 3);
		return;
	}

	float af_Inv_Det = 1.0f / af_Det;

	af_Matrix_out[0][0] =  (af_Matrix_in[1][1] * af_Matrix_in[2][2] - af_Matrix_in[1][2] * af_Matrix_in[2][1]) * af_Inv_Det;
	af_Matrix_out[0][1] = -(af_Matrix_in[0][1] * af_Matrix_in[2][2] - af_Matrix_in[0][2] * af_Matrix_in[2][1]) * af_Inv_Det;
	af_Matrix_out[0][2] =  (af_Matrix_in[0][1] * af_Matrix_in[1][2] - af_Matrix_in[0][2] * af_Matrix_in[1][1]) * af_Inv_Det;

	af_Matrix_out[1][0] = -(af_Matrix_in[1][0] * af_Matrix_in[2][2] - af_Matrix_in[1][2] * af_Matrix_in[2][0]) * af_Inv_Det;
	af_Matrix_out[1][1] =  (af_Matrix_in[0][0] * af_Matrix_in[2][2] - af_Matrix_in[0][2] * af_Matrix_in[2][0]) * af_Inv_Det;
	af_Matrix_out[1][2] = -(af_Matrix_in[0][0] * af_Matrix_in[1][2] - af_Matrix_in[0][2] * af_Matrix_in[1][0]) * af_Inv_Det;
	
	af_Matrix_out[2][0] =  (af_Matrix_in[1][0] * af_Matrix_in[2][1] - af_Matrix_in[1][1] * af_Matrix_in[2][0]) * af_Inv_Det;
	af_Matrix_out[2][1] = -(af_Matrix_in[0][0] * af_Matrix_in[2][1] - af_Matrix_in[0][1] * af_Matrix_in[2][0]) * af_Inv_Det;
	af_Matrix_out[2][2] =  (af_Matrix_in[0][0] * af_Matrix_in[1][1] - af_Matrix_in[0][1] * af_Matrix_in[1][0]) * af_Inv_Det;
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Normalize vector
//	Function:		Normalize_vector()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- 
//
////////////////////////////////////////////////////////////////////////////////////////////////////
float Normalize_vector(float af_Vec[3])
{
	float af_Norm = sqrtf(af_Vec[0] * af_Vec[0] + af_Vec[1] * af_Vec[1] + af_Vec[2] * af_Vec[2]);
	return af_Norm;
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Quaternion to matrix
//	Function:		Quat_to_matrix()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- Convert quaternion to matrix
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void Quat_to_matrix(float af_Quat[4][1], float af_Matrix[3][3])
{
	float af_w = af_Quat[0][0];
	float af_x = af_Quat[1][0];
	float af_y = af_Quat[2][0];
	float af_z = af_Quat[3][0];
	
	af_Matrix[0][0] = af_w * af_w + af_x * af_x - af_y * af_y - af_z * af_z;
	af_Matrix[0][1] = 2 * (af_x * af_y - af_w * af_z);
	af_Matrix[0][2] = 2 * (af_x * af_z + af_w * af_y);

	af_Matrix[1][0] = 2 * (af_x * af_y + af_w * af_z);
	af_Matrix[1][1] = af_w * af_w - af_x * af_x + af_y * af_y - af_z * af_z;
	af_Matrix[1][2] = 2 * (af_y * af_z - af_w * af_x);

	af_Matrix[2][0] = 2 * (af_x * af_z - af_w * af_y);
	af_Matrix[2][1] = 2 * (af_y * af_z + af_w * af_x);
	af_Matrix[2][2] = af_w * af_w - af_x * af_x - af_y * af_y + af_z * af_z;
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Axis angle to Quaternion
//	Function:		Axis_angle_to_Quat()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- Convert axis angle to quaternion
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void Axis_angle_to_Quat(float af_Quat[4][1], float af_Axis_angle[3]){
	float af_Norm = Normalize_vector(af_Axis_angle);
	af_Quat[0][0] = cos(af_Norm / 2);
	if(af_Norm < EPS){
		af_Quat[1][0] = 0;
		af_Quat[2][0] = 0;
		af_Quat[3][0] = 0;
	}else{
		float af_Imag = sin(af_Norm / 2) / af_Norm;
		af_Quat[1][0] = af_Axis_angle[0] * af_Imag;
		af_Quat[2][0] = af_Axis_angle[1] * af_Imag;
		af_Quat[3][0] = af_Axis_angle[2] * af_Imag;
	}
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Euler angle to Quaternion
//	Function:		Euler_to_Quat()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		- Convert Euler angle to quaternion
//
////////////////////////////////////////////////////////////////////////////////////////////////////
void Euler_to_Quat(float af_Quat[4][1], float af_Matrix[3]){
	float af_cy = cos(af_Matrix[2] / 2);
	float af_sy = sin(af_Matrix[2] / 2);
	float af_cr = cos(af_Matrix[0] / 2);
	float af_sr = sin(af_Matrix[0] / 2);
	float af_cp = cos(af_Matrix[1] / 2);
	float af_sp = sin(af_Matrix[1] / 2);

	af_Quat[0][0] = af_cr * af_cp * af_cy + af_sr * af_sp * af_sy;
	af_Quat[1][0] = af_sr * af_cp * af_cy - af_cr * af_sp * af_sy;
	af_Quat[2][0] = af_cr * af_sp * af_cy + af_sr * af_cp * af_sy;
	af_Quat[3][0] = af_cr * af_cp * af_sy - af_sr * af_sp * af_cy;
}

////////////////////////////////////////////////////////////////////////////////////////////////////
//	Name:			Quaternion multiple
//	Function:		Quat_mult()
//	Argument:		- 
//	Return value:	- None
//	Create:			2025.11.26 L.Phu	New
//	Change:			-
//	Remarks:		Quaternion multiplication operation - in this case, perform multiplication
//        			on the right or on the left, that is, Q_A*Q_B or Q_B*Q_A dependent on au1_Left_flag
//					(If U1ON is use left multiple, U1OFF is use right multiple).
////////////////////////////////////////////////////////////////////////////////////////////////////
void Quat_mult(float af_QA[4][1], float af_QB[4][1], float af_Q_Out[4][1], U1 au1_Left_flag){
	float af_sum_term[4][4];
	af_sum_term[0][0] = 0;
	af_sum_term[0][1] = -af_QA[1][0];
	af_sum_term[0][2] = -af_QA[2][0];
	af_sum_term[0][3] = -af_QA[3][0];

	af_sum_term[1][0] = af_QA[1][0];
	af_sum_term[2][0] = af_QA[2][0];
	af_sum_term[3][0] = af_QA[3][0];

	if(au1_Left_flag == U1ON){
		af_sum_term[1][1] = 0.0f;        	af_sum_term[1][2] = -af_QA[3][0];  	af_sum_term[1][3] = af_QA[2][0];
		af_sum_term[2][1] = af_QA[3][0];   	af_sum_term[2][2] = 0.0f;       	af_sum_term[2][3] = -af_QA[1][0];
		af_sum_term[3][1] = -af_QA[2][0];  	af_sum_term[3][2] = af_QA[1][0];  	af_sum_term[3][3] = 0.0f;
	}else{
		af_sum_term[1][1] = 0.0f;        	af_sum_term[1][2] = af_QA[3][0];  	af_sum_term[1][3] = -af_QA[2][0];
		af_sum_term[2][1] = -af_QA[3][0];  	af_sum_term[2][2] = 0.0f;       	af_sum_term[2][3] = af_QA[1][0];
		af_sum_term[3][1] = af_QA[2][0];  	af_sum_term[3][2] = -af_QA[1][0];  	af_sum_term[3][3] = 0.0f;
	}
	float af_sigma[4][4] = {{af_QA[0][0], 0, 0, 0},
							{0, af_QA[0][0], 0, 0},
							{0, 0, af_QA[0][0], 0},
							{0, 0, 0, af_QA[0][0]}};
	
	float af_submat[4][4];
	Sum_matrix((float *)af_sigma, (float *)af_sum_term, (float *)af_submat, 4, 4);
	Mult_matrix_matrix((float *)af_submat, (float *)af_QB, (float *)af_Q_Out, 4, 4, 1);
}