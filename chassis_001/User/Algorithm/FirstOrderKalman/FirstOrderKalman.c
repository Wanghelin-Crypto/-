#include "FirstOrderKalman.h"

void First_Kalman_setup(){
	// First_Kalman_Init(&Filter6050,0.002,0.5,1,1);
}


// 初始化卡尔曼滤波器
void First_Kalman_Init(First_KalmanFilter* kf, float q, float r, float initial_p, float initial_x) {
    kf->q = q;
    kf->r = r;
    kf->p = initial_p;
    kf->x = initial_x;
}

// 卡尔曼滤波更新
float First_Kalman_Update(First_KalmanFilter* kf, float measurement) {
    /* 预测阶段 */
    kf->p += kf->q;

    /* 更新阶段 */
    // 计算卡尔曼增益
    kf->k = kf->p / (kf->p + kf->r);
    
    // 更新估计值
    kf->x += kf->k * (measurement - kf->x);
    
    // 更新估计误差协方差
    kf->p *= (1 - kf->k);

    return kf->x;
}

/////*********************** 使用示例 ******************************/
////int main() {
////    // 初始化滤波器参数
////    KalmanFilter kf;
////    Kalman_Init(&kf, 0.01, 0.1, 0, 0);  // 参数需要根据实际系统调整

////    // 模拟测量数据（真实值为10.0，加入噪声）
////    float measurements[] = {9.8, 10.1, 10.2, 9.7, 10.0, 10.3, 9.9};
////    int num_samples = sizeof(measurements)/sizeof(measurements[0]);

////    for(int i = 0; i < num_samples; i++) {
////        float filtered = Kalman_Update(&kf, measurements[i]);
////        printf("Measurement: %.2f, Filtered: %.2f\n", measurements[i], filtered);
////    }

////    return 0;
////}