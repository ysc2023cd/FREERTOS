#include "imu.h"
#include <cmath>

// 构造函数
IMU::IMU(const float& dt, const float& kg, const float& g_thres,
         const float R_imu[3][3], const float gyro_bias[3])
    : mahony_(dt, kg, g_thres)
{
    linear_dt = dt;
    linear_kg = kg;

    // 保存安装矩阵
    for(int i = 0; i < 3; i++)
        for(int j = 0; j < 3; j++)
            R_imu_[i][j] = R_imu[i][j];

    // 保存陀螺零飘
    gyro_bias_[0] = gyro_bias[0];
    gyro_bias_[1] = gyro_bias[1];
    gyro_bias_[2] = gyro_bias[2];
}


// IMU 初始化
void IMU::init(EulerAngle_t euler_deg_init, uint8_t acc_range, uint8_t gyro_range)
{
    acc_r  = acc_range;
    gyro_r = gyro_range;
    bmi088_accel_write_single_reg(0x41, acc_r);
    bmi088_gyro_write_single_reg(0x0F, gyro_r);

    // 初始化姿态
    euler_deg_ = euler_deg_init;
    euler_rad_.pitch = euler_deg_.pitch * M_PI/180.0f;
    euler_rad_.yaw = euler_deg_.yaw * M_PI/180.0f;
    euler_rad_.roll = euler_deg_.roll * M_PI/180.0f;

    float cy = cosf(euler_deg_.yaw   * M_PI/180.0f * 0.5f);
    float sy = sinf(euler_deg_.yaw   * M_PI/180.0f * 0.5f);
    float cp = cosf(euler_deg_.pitch * M_PI/180.0f * 0.5f);
    float sp = sinf(euler_deg_.pitch * M_PI/180.0f * 0.5f);
    float cr = cosf(euler_deg_.roll  * M_PI/180.0f * 0.5f);
    float sr = sinf(euler_deg_.roll  * M_PI/180.0f * 0.5f);

    // Z-Y-X 欧拉角转四元数
    q_[0] = cr*cp*cy + sr*sp*sy;
    q_[1] = sr*cp*cy - cr*sp*sy;
    q_[2] = cr*sp*cy + sr*cp*sy;
    q_[3] = cr*cp*sy - sr*sp*cy;
}


// 读取 BMI088 原始数据并换算成物理量
void IMU::readSensor()
{
    uint8_t acc_raw[6];
    uint8_t gyro_raw[6];
    uint8_t temp_raw[2];

    bmi088_accel_read_reg(0x12, acc_raw, 6);
    bmi088_gyro_read_reg(0x02, gyro_raw, 6);
    bmi088_gyro_read_reg(0x22, temp_raw, 2);

    // -------- 读取并保存 raw --------
    for (int i = 0; i < 3; i++) {
        int16_t acc_tmp  = (int16_t)((acc_raw[2*i+1]  << 8) | acc_raw[2*i]);
        int16_t gyro_tmp = (int16_t)((gyro_raw[2*i+1] << 8) | gyro_raw[2*i]);

        raw_data_.accel[i] = (float)acc_tmp;
        raw_data_.gyro[i]  = (float)gyro_tmp;
    }

    // -------- 读取温度 raw --------
    int16_t temp_adc = (int16_t)((temp_raw[1] << 3) | (temp_raw[0] >> 5));
    if (temp_adc > 1023) temp_adc -= 2048;
    raw_data_.temp[0] = (float)temp_adc;

    // -------- raw → 物理值 --------
    for (int i = 0; i < 3; i++) {
        accel_sensor_[i] = raw_data_.accel[i] / 32768 * pow(2,acc_r+1) * 1.5f * 9.80665f;        // m/s²

        gyro_sensor_dps_[i] = raw_data_.gyro[i] / 16.384f / pow(2,gyro_r);     // deg/s
        gyro_sensor_[i]     = gyro_sensor_dps_[i] * M_PI / 180.0f; // rad/s

        // 陀螺零飘补偿
        gyro_sensor_[i] -= gyro_bias_[i];
    }

    // 温度转换 °C
    raw_data_.temp[0] = temp_adc * 0.125f + 23.0f;

    // -------- 坐标旋转到世界系 --------
    for(int i = 0; i < 3; i++) {
        accel_world_[i] =
                R_imu_[i][0] * accel_sensor_[0] +
                R_imu_[i][1] * accel_sensor_[1] +
                R_imu_[i][2] * accel_sensor_[2];

        gyro_world_[i] =
                R_imu_[i][0] * gyro_sensor_[0] +
                R_imu_[i][1] * gyro_sensor_[1] +
                R_imu_[i][2] * gyro_sensor_[2];

        gyro_world_dps_[i] = gyro_world_[i] * 180.0f / M_PI;
    }
}


//线性滤波姿态更新
void IMU::update_lineaer()
{
    float alpha = linear_kg;
    float dt    = linear_dt;

    float acc_roll  = atan2f(accel_world_[1], accel_world_[2]);

    float acc_pitch = atan2f(
            -accel_world_[0],
            sqrtf(accel_world_[1]*accel_world_[1] + accel_world_[2]*accel_world_[2])
    );

    float gyro_roll_dt  = euler_rad_.roll  + gyro_world_[0] * dt
                          + gyro_world_[1] * dt * sinf(euler_rad_.roll) * tanf(euler_rad_.pitch)
                          + gyro_world_[2] * dt * cosf(euler_rad_.roll) * tanf(euler_rad_.pitch);

    float gyro_pitch_dt = euler_rad_.pitch + gyro_world_[1] * dt * cosf(euler_rad_.roll)
                          - gyro_world_[2] * dt * sinf(euler_rad_.roll);

    float gyro_yaw_dt   = euler_rad_.yaw   +
                          gyro_world_[1] * dt * sinf(euler_rad_.roll) / cosf(euler_rad_.pitch) +
                          gyro_world_[2] * dt * cosf(euler_rad_.roll) / cosf(euler_rad_.pitch);

    euler_rad_.roll  = alpha * gyro_roll_dt  + (1.0f - alpha) * acc_roll;
    euler_rad_.pitch = alpha * gyro_pitch_dt + (1.0f - alpha) * acc_pitch;
    euler_rad_.yaw   = gyro_yaw_dt;

    euler_deg_.roll  = euler_rad_.roll  * 180.0f / M_PI;
    euler_deg_.pitch = euler_rad_.pitch * 180.0f / M_PI;
    euler_deg_.yaw   = euler_rad_.yaw   * 180.0f / M_PI;
}


// 姿态更新（调用 Mahony）
void IMU::update_mahony()
{

    // 计算欧拉角
    float q0 = q_[0], q1 = q_[1], q2 = q_[2], q3 = q_[3];

    float ysqr = q2 * q2;

    // roll (x)
    float t0 = +2.0f * (q0*q1 + q2*q3);
    float t1 = +1.0f - 2.0f * (q1*q1 + ysqr);
    euler_rad_.roll = atan2f(t0, t1);

    // pitch (y)
    float t2 = +2.0f * (q0*q2 - q3*q1);
    t2 = t2 > 1.0f ? 1.0f : t2;
    t2 = t2 < -1.0f ? -1.0f : t2;
    euler_rad_.pitch = asinf(t2);

    // yaw (z)
    float t3 = +2.0f * (q0*q3 + q1*q2);
    float t4 = +1.0f - 2.0f * (ysqr + q3*q3);
    euler_rad_.yaw = atan2f(t3, t4);

    // 弧度 → 角度
    euler_deg_.roll  = euler_rad_.roll  * 180.0f / M_PI;
    euler_deg_.pitch = euler_rad_.pitch * 180.0f / M_PI;
    euler_deg_.yaw   = euler_rad_.yaw   * 180.0f / M_PI;
}
