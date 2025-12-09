#include "pid.h"

void PID::reset() {
    output_ = 0.0f;

    ref_ = 0.0f;
    fdb_ = 0.0f;
    err_ = 0.0f;
    err_sum_ = 0.0f;      // 清除积分累计
    last_err_ = 0.0f;     // 上一次误差归零
    pout_ = 0.0f;
    iout_ = 0.0f;
    dout_ = 0.0f;
    last_dout_ = 0.0f;
}

float PID::calc(float ref, float fdb) {
    err_ = ref - fdb;

    pout_ = kp_ * err_;

    err_sum_ += err_;

    iout_ = ki_ * err_sum_;
    if (iout_ > i_max_)  iout_ = i_max_;
    if (iout_ < -i_max_) iout_ = -i_max_;


    dout_ = kd_ * d_filter_k_ *(err_ - last_err_) + ( 1 - d_filter_k_ )*last_dout_;//一阶线性滤波

    last_dout_ = dout_;

    output_ = pout_ + iout_ + dout_;

    if (output_>out_max_) output_ = out_max_;
    else if (output_ < -out_max_) output_ =  -out_max_;

    return output_ ;
}