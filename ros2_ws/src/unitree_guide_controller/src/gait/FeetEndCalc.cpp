//
// Created by biao on 24-9-18.
//

#include "unitree_guide_controller/gait/FeetEndCalc.h"

#include <cmath>

#include <unitree_guide_controller/control/CtrlComponent.h>
#include <unitree_guide_controller/control/Estimator.h>

FeetEndCalc::FeetEndCalc(CtrlComponent &ctrl_component)
    : ctrl_component_(ctrl_component),
      robot_model_(ctrl_component.robot_model_),
      estimator_(ctrl_component.estimator_) {
    k_x_ = 0.005;
    k_y_ = 0.005;
    k_yaw_ = 0.005;
}

void FeetEndCalc::init() {
    t_stance_ = ctrl_component_.wave_generator_->get_t_stance();
    t_swing_ = ctrl_component_.wave_generator_->get_t_swing();

    Vec34 feet_pos_body = estimator_->getRotation().transpose() * estimator_->getFeetPos2Body();
    // Vec34 feet_pos_body = robot_model_.feet_pos_normal_stand_;
    for (int i(0); i < 4; ++i) {
        feet_radius_(i) =
                sqrt(pow(feet_pos_body(0, i), 2) + pow(feet_pos_body(1, i), 2));
        feet_init_angle_(i) = atan2(feet_pos_body(1, i), feet_pos_body(0, i));
    }
}

Vec3 FeetEndCalc::calcFootPos(const int index, Vec2 vxy_goal_global, const double d_yaw_global, const double phase) {
    const Vec3 body_vel_global = estimator_->getVelocity();
    Vec3 next_step;

    // 前馈项必须用**指令速度**，不能用实测速度：起步瞬间实测速度≈0，
    // 若拿它当主体，落脚点就停在原地，步幅为零 -> 狗原地踏步 -> 实测速度
    // 继续≈0，形成死锁。实测现象：指令 0.30 m/s，trot 持续 16 s，
    // v_mean=-0.024、v_std=0.173、|roll|max=0.918，位置几乎不动。
    // 旧插件（gz_plugin）能跑 1.0 m/s 是因为它往 IMU 的加速度槽位塞了世界系
    // 线速度、EKF 积出虚假的非零速度，恰好把这个死锁掩盖了。
    // 实测速度只保留为下面那个小增益的误差修正项。
    const double reach = (1 - phase) * t_swing_ + t_stance_ / 2;
    next_step(0) = vxy_goal_global(0) * reach +
                   k_x_ * (body_vel_global(0) - vxy_goal_global(0));
    next_step(1) = vxy_goal_global(1) * reach +
                   k_y_ * (body_vel_global(1) - vxy_goal_global(1));
    next_step(2) = 0;

    // 被挡住时（顶到墙、打滑、刚起步）前馈会一直往外推，腿越伸越远最后撑翻。
    // 给单步前移量一个硬上限，超了按比例缩回。
    constexpr double kMaxStep = 0.10;   // m
    const double step_norm = std::hypot(next_step(0), next_step(1));
    if (step_norm > kMaxStep)
    {
        const double s = kMaxStep / step_norm;
        next_step(0) *= s;
        next_step(1) *= s;
    }

    const double yaw = estimator_->getYaw();
    const double d_yaw = estimator_->getDYaw();
    // 同理：转向也要按指令角速度前馈，否则「原地不转 -> 偏航修正为 0」。
    const double next_yaw = d_yaw_global * reach +
                            k_yaw_ * (d_yaw_global - d_yaw);

    next_step(0) +=
            feet_radius_(index) * cos(yaw + feet_init_angle_(index) + next_yaw);
    next_step(1) +=
            feet_radius_(index) * sin(yaw + feet_init_angle_(index) + next_yaw);

    Vec3 foot_pos = estimator_->getPosition() + next_step;
    foot_pos(2) = 0.0;

    return foot_pos;
}
