//
// Go2GaitPlugin -- 把 click_navigation 的 unitree_guide_controller 控制核心
// （FSM + 步态生成 + QP 平衡控制）直接跑在 Gazebo 内部，不依赖 ros2_control。
//
// 输入：/b2/cmd_vel (gz.msgs.Twist，由 ros_gz_bridge 从 ROS 转发)
// 输出：12 个关节的 JointForceCmd，力矩公式与仓库的 gz_quadruped_hardware 一致：
//       tau = tau_ff + kp*(q_des - q) + kd*(qd_des - qd)
//
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/msgs/twist.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

#include <rclcpp/rclcpp.hpp>

#include "controller_common/CtrlInterfaces.h"
#include "controller_common/FSM/StateFixedDown.h"
#include "controller_common/FSM/StatePassive.h"
#include "unitree_guide_controller/FSM/StateFixedStand.h"
#include "unitree_guide_controller/FSM/StateFreeStand.h"
#include "unitree_guide_controller/FSM/StateTrotting.h"
#include "unitree_guide_controller/control/BalanceCtrl.h"
#include "unitree_guide_controller/control/CtrlComponent.h"
#include "unitree_guide_controller/control/Estimator.h"
#include "unitree_guide_controller/gait/WaveGenerator.h"
#include "unitree_guide_controller/common/mathTools.h"
#include "unitree_guide_controller/robot/QuadrupedRobot.h"

namespace go2_gait_gz
{
///
/// 把 model:// 形式的资源 URI 解成本机绝对路径。
///
/// WHY 不写死绝对路径：这个插件原来把 URDF 默认值写成
/// /home/<某人>/uav_dog_plume/models/go2_legged/go2.urdf。那台机器上能跑，
/// 别人 clone 下来以后插件读不到 URDF，会**静默**退化成不控制的狗 ——
/// 现象是"狗站着不动也不报错"，极难排查。改用 model:// 后与 model.sdf 里
/// mesh 的写法完全一致，解析源同为 GZ_SIM_RESOURCE_PATH。
///
/// 绝对路径仍然原样放行，方便在终端里手工指一个文件做对照实验。
///
static std::string ResolveUri(const std::string &_uri)
{
  const std::string kPrefix = "model://";
  if (_uri.rfind(kPrefix, 0) != 0)
    return _uri;                       // 已经是绝对路径 / 相对路径，原样放行

  const std::string rel = _uri.substr(kPrefix.size());
  const char *env = std::getenv("GZ_SIM_RESOURCE_PATH");
  if (!env || !*env)
    return "";

  // GZ_SIM_RESOURCE_PATH 是冒号分隔的目录表，与 shell 的 PATH 同构。
  // 直接拼目录而不走 SystemPaths::FindFileURI：gz-common5 里没有再提供
  // 单例（Instance() 是旧 ignition 的接口），而这里只需要"在哪些目录里找"
  // 这一件事，显式遍历比依赖库内部的搜索序更可预测。
  std::stringstream ss(env);
  std::string dir;
  while (std::getline(ss, dir, ':'))
  {
    if (dir.empty())
      continue;
    const std::string cand = dir + "/" + rel;
    if (std::ifstream(cand).good())
      return cand;
  }
  return "";
}

class Go2GaitPlugin final
    : public gz::sim::System,
      public gz::sim::ISystemConfigure,
      public gz::sim::ISystemPreUpdate
{
public:
  Go2GaitPlugin() = default;
  ~Go2GaitPlugin() override = default;

  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager & /*_eventMgr*/) override
  {
    model_ = gz::sim::Model(_entity);
    if (!model_.Valid(_ecm)) {
      gzerr << "[go2_gait] plugin must be attached to a model" << std::endl;
      return;
    }

    // 默认值与 model.sdf 保持一致，都走 model://
    std::string urdfUri = "model://go2_legged/go2.urdf";
    std::string cmdTopic = "/b2/cmd_vel";
    if (_sdf->HasElement("urdf")) {
      urdfUri = _sdf->Get<std::string>("urdf");
    }
    const std::string urdfPath = ResolveUri(urdfUri);
    if (urdfPath.empty() || !std::ifstream(urdfPath).good()) {
      // 宁可显式失败也不静默退化：读不到 URDF 时这条狗不会动，
      // 没有这条日志就只能看到"狗站着不响应指令"。
      gzerr << "[go2_gait] 找不到 URDF: " << urdfUri
            << "（解析结果 '" << urdfPath << "'；请确认 GZ_SIM_RESOURCE_PATH 含 models/ 目录）"
            << std::endl;
      return;
    }
    if (_sdf->HasElement("command_topic")) {
      cmdTopic = _sdf->Get<std::string>("command_topic");
    }

    // ---- 1. 关节句柄（顺序必须与仓库 gazebo.yaml 一致）----
    static const std::vector<std::string> kJoints = {
        "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
        "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
        "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
        "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint"};
    static const std::vector<std::string> kFeet = {
        "FR_foot", "FL_foot", "RR_foot", "RL_foot"};

    joints_.resize(kJoints.size());
    for (std::size_t i = 0; i < kJoints.size(); ++i) {
      const auto e = model_.JointByName(_ecm, kJoints[i]);
      if (e == gz::sim::kNullEntity) {
        gzerr << "[go2_gait] missing joint " << kJoints[i] << std::endl;
        return;
      }
      joints_[i] = gz::sim::Joint(e);
      if (!_ecm.Component<gz::sim::components::JointPosition>(e)) {
        _ecm.CreateComponent(e, gz::sim::components::JointPosition({0.0}));
      }
      if (!_ecm.Component<gz::sim::components::JointVelocity>(e)) {
        _ecm.CreateComponent(e, gz::sim::components::JointVelocity({0.0}));
      }
      if (!_ecm.Component<gz::sim::components::JointForceCmd>(e)) {
        _ecm.CreateComponent(e, gz::sim::components::JointForceCmd({0.0}));
      }
    }

    const auto baseEntity = model_.CanonicalLink(_ecm);
    if (baseEntity == gz::sim::kNullEntity) {
      gzerr << "[go2_gait] model has no canonical link" << std::endl;
      return;
    }
    baseLink_ = gz::sim::Link(baseEntity);

    // ---- 2. ros2_control 接口的替身存储 ----
    cmdTorque_.assign(12, 0.0);
    cmdPosition_.assign(12, 0.0);
    cmdVelocity_.assign(12, 0.0);
    cmdKp_.assign(12, 0.0);
    cmdKd_.assign(12, 0.0);
    statePosition_.assign(12, 0.0);
    stateVelocity_.assign(12, 0.0);
    stateEffort_.assign(12, 0.0);
    imuState_.assign(10, 0.0);
    footForce_.assign(4, 0.0);

    for (int i = 0; i < 12; ++i) {
      torqueIfaces_.emplace_back(&cmdTorque_[i]);
      positionIfaces_.emplace_back(&cmdPosition_[i]);
      velocityIfaces_.emplace_back(&cmdVelocity_[i]);
      kpIfaces_.emplace_back(&cmdKp_[i]);
      kdIfaces_.emplace_back(&cmdKd_[i]);
      posStateIfaces_.emplace_back(&statePosition_[i]);
      velStateIfaces_.emplace_back(&stateVelocity_[i]);
      effStateIfaces_.emplace_back(&stateEffort_[i]);

      ctrl_.joint_torque_command_interface_.emplace_back(std::ref(torqueIfaces_.back()));
      ctrl_.joint_position_command_interface_.emplace_back(std::ref(positionIfaces_.back()));
      ctrl_.joint_velocity_command_interface_.emplace_back(std::ref(velocityIfaces_.back()));
      ctrl_.joint_kp_command_interface_.emplace_back(std::ref(kpIfaces_.back()));
      ctrl_.joint_kd_command_interface_.emplace_back(std::ref(kdIfaces_.back()));
      ctrl_.joint_position_state_interface_.emplace_back(std::ref(posStateIfaces_.back()));
      ctrl_.joint_velocity_state_interface_.emplace_back(std::ref(velStateIfaces_.back()));
      ctrl_.joint_effort_state_interface_.emplace_back(std::ref(effStateIfaces_.back()));
    }
    for (int i = 0; i < 10; ++i) {
      imuIfaces_.emplace_back(&imuState_[i]);
      ctrl_.imu_state_interface_.emplace_back(std::ref(imuIfaces_.back()));
    }
    for (int i = 0; i < 4; ++i) {
      footIfaces_.emplace_back(&footForce_[i]);
      ctrl_.foot_force_state_interface_.emplace_back(std::ref(footIfaces_.back()));
    }

    ctrl_.frequency_ = 250;  // world max_step_size = 0.004 s
    tuneTrot();

    // ---- 3. 机器人模型 + 估计器 + 平衡控制器 + 步态时钟 ----
    std::ifstream urdfFile(urdfPath);
    if (!urdfFile) {
      gzerr << "[go2_gait] cannot read URDF: " << urdfPath << std::endl;
      return;
    }
    std::stringstream buffer;
    buffer << urdfFile.rdbuf();
    const std::string urdf = buffer.str();

    try {
      robot_ = std::make_shared<QuadrupedRobot>(ctrl_, urdf, kFeet, "base");
      ctrlComponent_.robot_model_ = robot_;
      ctrlComponent_.balance_ctrl_ = std::make_shared<BalanceCtrl>(robot_);
      ctrlComponent_.wave_generator_ = std::make_shared<WaveGenerator>(
          ctrl_.trot_.gait_period, ctrl_.trot_.gait_duty, Vec4(0, 0.5, 0.5, 0));
      estimator_ = std::make_shared<Estimator>(ctrl_, ctrlComponent_);
      ctrlComponent_.estimator_ = estimator_;
    } catch (const std::exception &e) {
      gzerr << "[go2_gait] controller init failed: " << e.what() << std::endl;
      return;
    }

    passive_ = std::make_shared<StatePassive>(ctrl_);
    fixedDown_ = std::make_shared<StateFixedDown>(ctrl_, downPos_, standKp_, standKd_);
    fixedStand_ = std::make_shared<StateFixedStand>(ctrl_, standPos_, standKp_, standKd_);
    freeStand_ = std::make_shared<StateFreeStand>(ctrl_, ctrlComponent_);
    trotting_ = std::make_shared<StateTrotting>(ctrl_, ctrlComponent_);

    // 从固定站姿开始；约 1.8 s 后切小跑。仓库启动时也是先站再 trot。
    current_ = fixedStand_;
    current_->enter();
    startTime_ = -1.0;

    node_.Subscribe(cmdTopic, &Go2GaitPlugin::onCommand, this);

    gzmsg << "[go2_gait] ready: joints=12 urdf=" << urdfPath
          << " cmd=" << cmdTopic
          << " vx_max=" << ctrl_.trot_.vx_max
          << " period=" << ctrl_.trot_.gait_period
          << " duty=" << ctrl_.trot_.gait_duty << std::endl;
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    static int boot = 0;
    if (boot < 3) {
      gzmsg << "[go2_gait] PreUpdate call " << boot
            << " paused=" << _info.paused
            << " robot=" << (robot_ != nullptr) << std::endl;
      ++boot;
    }
    if (!robot_ || _info.paused) {
      return;
    }

    const double simTime = std::chrono::duration<double>(_info.simTime).count();
    if (startTime_ < 0.0) {
      startTime_ = simTime;
      lastTime_ = simTime;
    }
    const double dt = std::max(1e-5, simTime - lastTime_);
    lastTime_ = simTime;

    // ---- 状态回填 ----
    for (int i = 0; i < 12; ++i) {
      const auto e = joints_[i].Entity();
      if (const auto *p = _ecm.Component<gz::sim::components::JointPosition>(e)) {
        statePosition_[i] = p->Data().empty() ? 0.0 : p->Data()[0];
      }
      if (const auto *v = _ecm.Component<gz::sim::components::JointVelocity>(e)) {
        stateVelocity_[i] = v->Data().empty() ? 0.0 : v->Data()[0];
      }
      if (const auto *f = _ecm.Component<gz::sim::components::JointForceCmd>(e)) {
        stateEffort_[i] = f->Data().empty() ? 0.0 : f->Data()[0];
      }
    }

    const auto poseOpt = baseLink_.WorldPose(_ecm);
    const auto linVelOpt = baseLink_.WorldLinearVelocity(_ecm);
    const auto angVelOpt = baseLink_.WorldAngularVelocity(_ecm);

    gz::math::Vector3d worldAccel{0, 0, 0};
    gz::math::Vector3d worldVel{0, 0, 0};
    if (linVelOpt) {
      worldVel = *linVelOpt;
      if (hasLastVel_) {
        worldAccel = (worldVel - lastWorldVel_) / dt;
        // 一阶低通，抑制关节冲量带来的尖峰
        worldAccel = 0.85 * filteredAccel_ + 0.15 * worldAccel;
      }
      filteredAccel_ = worldAccel;
      lastWorldVel_ = worldVel;
      hasLastVel_ = true;
    }

    gz::math::Quaterniond q;
    gz::math::Vector3d gyroBody{0, 0, 0};
    if (poseOpt) {
      q = poseOpt->Rot();
    }
    if (angVelOpt) {
      const gz::math::Vector3d w = *angVelOpt;
      // R^T * w
      gyroBody = q.Inverse() * w;
    }

    imuState_[0] = q.W();
    imuState_[1] = q.X();
    imuState_[2] = q.Y();
    imuState_[3] = q.Z();
    imuState_[4] = gyroBody.X();
    imuState_[5] = gyroBody.Y();
    imuState_[6] = gyroBody.Z();

    // 加速度计比力：R^T (a_world - g_world)，g_world=(0,0,-9.81)
    gz::math::Vector3d specific(worldAccel.X(), worldAccel.Y(), worldAccel.Z() + 9.81);
    const gz::math::Vector3d accBody = q.Inverse() * specific;
    imuState_[7] = accBody.X();
    imuState_[8] = accBody.Y();
    imuState_[9] = accBody.Z();

    // ---- 足端力（EKF 的足力观测通道）----
    // gz 的 force_torque 传感器只发 Wrench 话题，System 插件在 PreUpdate 里读不到；
    // 上游 gz_quadruped_hardware 是从 ros2_control 的 state interface 拿的。
    // 这里按「相位接触 + 体重均分」构造物理一致的代理值（见下面 try 块里的填充处）。
    // 之前这个数组一直是全 0（Configure 里 assign(4, 0.0) 后再没写过），
    // 等于持续告诉 EKF「四只脚都没受力」，足力观测行恒错、速度估计慢慢偏。

    // ---- 控制核心 ----
    try {
      robot_->update();
      ctrlComponent_.wave_generator_->setTime(simTime);
      ctrlComponent_.wave_generator_->update();
      // 足端力必须在 wave_generator_->update() 之后、estimator_->update() 之前填：
      // contact_ 是本步刚算出来的，estimator 本步就要用它。
      const int n_stance = std::max(
          1, static_cast<int>(ctrlComponent_.wave_generator_->contact_.sum()));
      const double weight = (robot_->mass_ > 0.1 ? robot_->mass_ : 15.0) * 9.81;
      for (int i = 0; i < 4; ++i) {
        footForce_[i] = (ctrlComponent_.wave_generator_->contact_[i] != 0)
                            ? weight / static_cast<double>(n_stance)
                            : 0.0;
      }
      estimator_->update();
    } catch (const std::exception &e) {
      gzerr << "[go2_gait] update failed: " << e.what() << std::endl;
      return;
    } catch (...) {
      gzerr << "[go2_gait] update failed: unknown" << std::endl;
      return;
    }

    const double elapsed = simTime - startTime_;
    applyCommand(elapsed, estimator_->getYaw());

    const rclcpp::Time now(static_cast<int64_t>(simTime * 1e9));
    const rclcpp::Duration period = rclcpp::Duration::from_seconds(dt);

    if (mode_ == FSMMode::NORMAL) {
      current_->run(now, period);
      const FSMStateName next = current_->checkChange();
      if (next != current_->state_name) {
        mode_ = FSMMode::CHANGE;
        nextState_ = getState(next);
      }
    } else if (mode_ == FSMMode::CHANGE) {
      current_->exit();
      current_ = nextState_;
      current_->enter();
      mode_ = FSMMode::NORMAL;
    }

    if ((++debugCounter_ % 250) == 0) {
      gzmsg << "[go2_gait] t=" << simTime
            << " state=" << current_->state_name_string
            << " cmd=" << static_cast<int>(ctrl_.control_inputs_.command)
            << " ly=" << ctrl_.control_inputs_.ly
            << " rx=" << ctrl_.control_inputs_.rx
            << " vx=" << (linVelOpt ? linVelOpt->X() : 0.0)
            << " x=" << (poseOpt ? poseOpt->Pos().X() : 0.0)
            << " y=" << (poseOpt ? poseOpt->Pos().Y() : 0.0)
            << " z=" << (poseOpt ? poseOpt->Pos().Z() : 0.0);
      const Vec3 rpy = rotMatToRPY(estimator_->getRotation());
      gzmsg << " rpy=" << rpy(0) << "," << rpy(1)
            << " estv=" << estimator_->getVelocity().transpose()
            << " contact=" << ctrlComponent_.wave_generator_->contact_.transpose()
            << " phase=" << ctrlComponent_.wave_generator_->phase_.transpose()
            << " tau0=" << cmdTorque_[0] << "," << cmdTorque_[1] << "," << cmdTorque_[2]
            << " q0=" << cmdPosition_[0] << "," << cmdPosition_[1] << "," << cmdPosition_[2]
            << " kp0=" << cmdKp_[0]
            << std::endl;
    }

    // ---- 力矩下发（与 gz_quadruped_hardware::write 完全一致）----
    for (int i = 0; i < 12; ++i) {
      const double tau = cmdTorque_[i] +
          cmdKp_[i] * (cmdPosition_[i] - statePosition_[i]) +
          cmdKd_[i] * (cmdVelocity_[i] - stateVelocity_[i]);
      auto *comp = _ecm.Component<gz::sim::components::JointForceCmd>(joints_[i].Entity());
      if (comp != nullptr) {
        comp->Data()[0] = std::clamp(tau, -120.0, 120.0);
      }
    }
  }

private:
  void tuneTrot()
  {
    // 出发点是仓库自己的 gazebo.yaml（trot_vx_max 0.30 / gait_period 0.70 /
    // gait_duty 0.75 / gait_height 0.05 / tilt_soft 0.20 / tilt_hard 0.45）——
    // 那套在上游是「稳定但只有 0.3 m/s」。用户要求 >1 m/s，等于把速度提到
    // 上游的 4 倍，稳定性余量要从别处补：
    //   · 周期缩短（0.70 -> 0.38）而不是加长步幅：步幅 = v*T*duty，
    //     1.2 m/s 下 0.38*0.62*1.2 = 0.28 m，仍在腿长（~0.30 m）以内；
    //   · 抬腿 0.085：实测 0.06 会拖地（原地 trot 30 s 就绊倒），
    //     0.095 摆动惯性偏大（roll 摆到 ±0.34），0.10 反而 8 s 就翻 —— 就 0.085。
    //   · tilt_soft/hard 比上游放宽（0.24/0.55）：1 m/s 巡航时 roll 本来就在
    //     ±0.3 上下摆，用上游的 0.20/0.45 会一路降速+频繁触发 fail-safe。
    auto &t = ctrl_.trot_;
    t.vx_max = 1.12;
    t.vy_max = 0.25;
    t.yaw_max = 0.90;
    t.lin_accel = 2.20;
    t.entry_ramp = 0.35;
    t.yaw_accel = 6.00;
    t.turn_fade_speed = 0.55;
    t.turn_lean = 0.0;
    t.gait_period = 0.38;
    t.gait_duty = 0.60;
    t.gait_height = 0.085;
    t.yaw_step_ratio = 0.05;
    t.yaw_error_max = 0.45;
    t.turn_guard_tilt = 0.32;
    t.turn_guard_release = 0.16;
    t.turn_budget = 6.30;
    t.tilt_soft = 0.24;
    t.tilt_hard = 0.55;
  }

  void applyCommand(double elapsed, double yawNow)
  {
    // 启动时序：固定站姿稳定后一直发 trot（command=4）。
    // StateTrotting::enter() 会把 command 清 0，所以这里每步都重发。
    if (elapsed > 2.4) {
      ctrl_.control_inputs_.command = 4;
    } else {
      return;
    }

    std::lock_guard<std::mutex> lock(cmdMutex_);
    const double vx = std::clamp(targetVx_, -ctrl_.trot_.vx_max, ctrl_.trot_.vx_max);
    const double vy = std::clamp(targetVy_, -ctrl_.trot_.vy_max, ctrl_.trot_.vy_max);
    const double wz = std::clamp(targetYaw_, -ctrl_.trot_.yaw_max, ctrl_.trot_.yaw_max);

    // ---- 航向保持（这是"能走直线"和"走两步就侧翻"的分界线）----
    // 仓库的 StateTrotting 只做 wz 的积分（trot_.yaw += wz*dt）来决定落脚朝向，
    // **没有任何偏航反馈**。真机上操作员在环，漂了会自己补杆；这里没人补，
    // 实测原地 trot 40 s 就积累出约 0.05 rad/s 的偏航漂移（累计 -1.85 rad），
    // 走直线时表现为持续横漂（1.2 m/s 那轮 y 从 -5.9 漂到 -9.1），最后侧翻。
    //
    // 这里用 IMU 的 yaw 做慢速闭环，只在"没有转弯指令"时生效：
    //   · |wz| > 0.05：把指令积分进航向参考值，不加修正 —— 转弯交给上层
    //     （click_nav 自己也有航向环），两环同向叠加不会打架；
    //   · |wz| <= 0.05：把航向拉回参考值，增益 1.1、限幅 0.22 rad/s，
    //     比 gait 周期（0.38 s）慢一档，不至于和摆动腿共振。
    if (!yawHoldValid_) {
      yawHold_ = yawNow;
      yawHoldValid_ = true;
    }
    if (std::abs(wz) > 0.05) {
      const double ctrlDt = 1.0 / static_cast<double>(std::max(1, ctrl_.frequency_));
      yawHold_ += wz * ctrlDt;                             // 250 Hz -> 4 ms
      yawHold_ = std::atan2(std::sin(yawHold_), std::cos(yawHold_));
      yawCorrection_ = 0.0;
    } else {
      const double err = std::atan2(std::sin(yawHold_ - yawNow),
                                    std::cos(yawHold_ - yawNow));
      yawCorrection_ = std::clamp(1.10 * err, -0.22, 0.22);
    }
    const double wzEff = std::clamp(wz + yawCorrection_,
                                    -ctrl_.trot_.yaw_max, ctrl_.trot_.yaw_max);

    // 与仓库 send_dog 相同的归一化方向：
    //   ly -> vx, lx -> -vy, rx -> -yaw.
    ctrl_.control_inputs_.ly = vx / std::max(1e-3, ctrl_.trot_.vx_max);
    ctrl_.control_inputs_.lx = -vy / std::max(1e-3, ctrl_.trot_.vy_max);
    ctrl_.control_inputs_.rx = -wzEff / std::max(1e-3, ctrl_.trot_.yaw_max);
  }

  std::shared_ptr<FSMState> getState(FSMStateName name)
  {
    switch (name) {
      case FSMStateName::PASSIVE: return passive_;
      case FSMStateName::FIXEDDOWN: return fixedDown_;
      case FSMStateName::FIXEDSTAND: return fixedStand_;
      case FSMStateName::FREESTAND: return freeStand_;
      case FSMStateName::TROTTING: return trotting_;
      default: return current_;
    }
  }

  void onCommand(const gz::msgs::Twist &_msg)
  {
    std::lock_guard<std::mutex> lock(cmdMutex_);
    targetVx_ = _msg.linear().x();
    targetVy_ = _msg.linear().y();
    targetYaw_ = _msg.angular().z();
    lastCmdTime_ = std::chrono::steady_clock::now();
  }

  gz::sim::Model model_{gz::sim::kNullEntity};
  gz::sim::Link baseLink_{gz::sim::kNullEntity};
  std::vector<gz::sim::Joint> joints_;

  CtrlInterfaces ctrl_;
  CtrlComponent ctrlComponent_;
  std::shared_ptr<QuadrupedRobot> robot_;
  std::shared_ptr<Estimator> estimator_;

  std::deque<hardware_interface::LoanedCommandInterface> torqueIfaces_;
  std::deque<hardware_interface::LoanedCommandInterface> positionIfaces_;
  std::deque<hardware_interface::LoanedCommandInterface> velocityIfaces_;
  std::deque<hardware_interface::LoanedCommandInterface> kpIfaces_;
  std::deque<hardware_interface::LoanedCommandInterface> kdIfaces_;
  std::deque<hardware_interface::LoanedStateInterface> posStateIfaces_;
  std::deque<hardware_interface::LoanedStateInterface> velStateIfaces_;
  std::deque<hardware_interface::LoanedStateInterface> effStateIfaces_;
  std::deque<hardware_interface::LoanedStateInterface> imuIfaces_;
  std::deque<hardware_interface::LoanedStateInterface> footIfaces_;

  std::vector<double> cmdTorque_, cmdPosition_, cmdVelocity_, cmdKp_, cmdKd_;
  std::vector<double> statePosition_, stateVelocity_, stateEffort_;
  std::vector<double> imuState_, footForce_;

  std::shared_ptr<FSMState> passive_, fixedDown_, fixedStand_, freeStand_, trotting_;
  std::shared_ptr<FSMState> current_, nextState_;
  FSMMode mode_{FSMMode::NORMAL};

  std::vector<double> standPos_ = {
      0.0, 0.67, -1.3, 0.0, 0.67, -1.3,
      0.0, 0.67, -1.3, 0.0, 0.67, -1.3};
  std::vector<double> downPos_ = {
      0.0, 1.3, -2.4, 0.0, 1.3, -2.4,
      0.0, 1.3, -2.4, 0.0, 1.3, -2.4};
  double standKp_{80.0};
  double standKd_{3.5};

  gz::transport::Node node_;
  std::mutex cmdMutex_;
  double targetVx_{0.0}, targetVy_{0.0}, targetYaw_{0.0};
  // 航向保持：参考值只在有转弯指令时积分，无指令时把 IMU yaw 拉回参考值
  double yawHold_{0.0};
  bool yawHoldValid_{false};
  double yawCorrection_{0.0};
  std::chrono::steady_clock::time_point lastCmdTime_{};

  std::uint64_t debugCounter_{0};
  double startTime_{-1.0};
  double lastTime_{-1.0};
  gz::math::Vector3d lastWorldVel_{0, 0, 0};
  gz::math::Vector3d filteredAccel_{0, 0, 0};
  bool hasLastVel_{false};
};
}  // namespace go2_gait_gz

GZ_ADD_PLUGIN(go2_gait_gz::Go2GaitPlugin,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(go2_gait_gz::Go2GaitPlugin, "go2_gait_gz::Go2GaitPlugin")
