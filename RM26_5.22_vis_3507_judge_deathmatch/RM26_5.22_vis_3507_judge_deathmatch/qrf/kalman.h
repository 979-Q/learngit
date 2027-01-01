#ifndef __KALMAN_H
#define __KALMAN_H


typedef struct
{
	float filterValue;
	float kalmanGain;
	float A;
	float B;
	float Q;
	float P;
	float H;
	float R;
	float u;
	float detect_value;
}Kalman;

extern Kalman kalman_Bow;

void Kalman_Set(Kalman* info);
void Kalman_Update(Kalman* Kalman, float detect_value);




#endif
