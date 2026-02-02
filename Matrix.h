
//==================================================================================================
//
// 	File Name		Matrix.h
//	Customer
//	Coding			L.Phu
//	History			Ver.0.01	
//	Outline			Matrix library
//
//==================================================================================================
//==================================================================================================
//	Local Compile Option
//==================================================================================================
#ifndef MATRIX_H
#define MATRIX_H
#include "Def.h"

//==================================================================================================
//	Local define
//==================================================================================================

//==================================================================================================
//	Struct Template
//==================================================================================================

//==================================================================================================
//	Define
//==================================================================================================

//==================================================================================================
//	Function Prototype
//==================================================================================================
void Mult_matrix_matrix(float *apf_MatrixA, float *apf_MatrixB, float *apf_Result_matrix, U1 au1_rowA, U1 au1_colA, U1 au1_colB);
void Mult_matrix_param(float *apf_Matrix_in, float af_param, float *apf_Matrix_out, U1 au1_row, U1 au1_col);
void Sum_matrix(float *apf_MatrixA, float *apf_MatrixB, float *apf_Result_matrix, U1 au1_row, U1 au1_col);
void Transpose_matrix(float *apf_Matrix_in, float *apf_Matrix_out, U1 au1_row, U1 au1_col);
void Skew_symmetric_matrix(float af_Vec[3][1], float af_Skew_Mat[3][3]);
void Inverse_matrix_3x3(float af_Matrix_in[3][3], float af_Matrix_out[3][3]);
float Normalize_vector(float af_Vec[3]);
void Quat_to_matrix(float af_Quat[4][1], float af_Matrix[3][3]);
void Axis_angle_to_Quat(float af_Quat[4][1], float af_Axis_angle[3]);
void Euler_to_Quat(float af_Quat[4][1], float af_Matrix[3]);
void Quat_mult(float af_QA[4][1], float af_QB[4][1], float af_Q_Out[4][1], U1 au1_Left_flag);
#endif	/* MATRIX_H */
/* ************************************* End of File ******************************************** */