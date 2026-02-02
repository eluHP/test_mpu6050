#include <stdio.h>
#include <math.h>
#include "Def.h"
#include "ASM330.h"
#include "IMU_Filter.h"

#define U2_GNSS_UPDATE_INTERVAL		((U2)50)						//GNSS update interval in IMU task cycle (50 x 100ms = 5s)

static ST_ANGLE_DATA st_Angle_data;
static ST_COORDINATE st_Coordinate;											//Coordinate estimate
static U1 u1_GNSS_1st_flg;													//Receive 1st GNSS data flag
static U2 u2_GNSS_update_timer;												//GNSS update data timer (send)

void IMU_param_Init()
{
    u1_GNSS_1st_flg = U1FALSE;												//GPS first data signal flag
    u2_GNSS_update_timer = U2MIN;											//Initialize GNSS update timer
	//Initialize coordinate estimate
	st_Coordinate.f_Latitude = 0.0f;										
	st_Coordinate.f_Longtitude = 0.0f;
	st_Coordinate.f_Altitude = 0.0f; 
}

void IMUTask_Init(){

	IMU_param_Init();

	IMU_Filter_Init();
}

void Coordinate_estimate(ST_ACCEL_DATA ast_Accel_data, ST_GYRO_DATA ast_Gyro_data, ST_COORDINATE ast_Coordinate_GNSS)
{
	if(u1_GNSS_1st_flg == U1FALSE){								//If this is 1st GPS data, Initialize 
		Coordinate_Init(ast_Coordinate_GNSS.f_Latitude, ast_Coordinate_GNSS.f_Longtitude);
		u1_GNSS_1st_flg = U1TRUE;
		u2_GNSS_update_timer = U2MIN;								//Reset GNSS update timer
	}
	
	if(u1_GNSS_1st_flg == U1TRUE){										//Check whether received 1st GPS data yet
		//Predict position
		Prediction_step(ast_Accel_data, ast_Gyro_data);

		//Check whether there is sufficient time to update the GNSS data
		if(u2_GNSS_update_timer >= U2_GNSS_UPDATE_INTERVAL){
			//Update GNSS data and correct position
			Update_GNSS_data(&st_Coordinate);
			Measurement_update(ast_Coordinate_GNSS);
					
			u2_GNSS_update_timer = U2MIN;								//Reset GNSS update timer
		}else{
			u2_GNSS_update_timer++;
		}
	}
}

void main(){
    ST_ACCEL_DATA st_Accel_data;		//Accelerometer data input
    ST_GYRO_DATA st_Gyro_data;			//Gyroscope data input
    ST_COORDINATE st_Coordinate_GNSS;	//GNSS coordinate data input
    
    IMUTask_Init();
    while(1){
        //TODO: Read st_Accel_data, st_Gyro_data, st_Coordinate_GNSS from sensors/GNSS
        //st_Accel_data, st_Gyro_data, st_Coordinate_GNSS is data input from sensors
        
        Calculate_angle(st_Accel_data, &st_Angle_data);
        Kalman_filter(st_Gyro_data, &st_Angle_data);
        Coordinate_estimate(st_Accel_data, st_Gyro_data, st_Coordinate_GNSS);
    }
}