#ifndef __FirstOrderKalman_h__
#define __FirstOrderKalman_h__

#include <stdio.h>

//定义卡尔曼滤波结构体
typedef struct 
{
    float q;        // 过程噪声协方差
    float r;        // 测量噪声协方差
    float x;        // 估计值
    float p;        // 估计误差协方差
    float k;        // 卡尔曼增益
} First_KalmanFilter;

void First_Kalman_setup();
void First_Kalman_Init(First_KalmanFilter* kf, float q, float r, float initial_p, float initial_x);
float First_Kalman_Update(First_KalmanFilter* kf, float measurement);

// extern First_KalmanFilter Filter6050;
#endif