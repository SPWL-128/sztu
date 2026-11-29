/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#ifndef IOINTERFACE_H
#define IOINTERFACE_H

#include "message/LowlevelCmd.h"
#include "message/LowlevelState.h"
#include "interface/CmdPanel.h"
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <vector>
#include <atomic>

class IOInterface{
public:
IOInterface(){}
virtual ~IOInterface(){delete cmdPanel;}
virtual void sendRecv(const LowlevelCmd *cmd, LowlevelState *state) = 0;
virtual bool initializeState(LowlevelState *state){return true;}
virtual bool waitForFrame(double period, double &elapsed){elapsed = period; return true;}
virtual void resetSimulation(){}
void zeroCmdPanel(){cmdPanel->setZero();}
bool keyboardOverrideActive(){return cmdPanel->keyboardOverrideActive();}
void clearKeyboardOverride(){cmdPanel->clearKeyboardOverride();}
void setPassive(){cmdPanel->setPassive();}
void setFixedStand(){cmdPanel->setFixedStand();}
bool isBaseHold(){return cmdPanel != nullptr && cmdPanel->isBaseHold();}
// Only used by the optional AMP dataset recorder, never RL/control observations.
bool groundTruthRecordingEnabled = false;
std::array<double, 3> _base_w_pos = {0.0, 0.0, 0.0};
std::array<double, 4> _base_w_ori = {0.0, 0.0, 0.0, 1.0};
std::array<double, 3> _base_w_linear_vel = {0.0, 0.0, 0.0};
std::array<double, 3> _base_w_angular_vel = {0.0, 0.0, 0.0};
std::array<double, 3> _base_t_pos = {0.0, 0.0, 0.0};
std::array<double, 4> _base_t_ori = {0.0, 0.0, 0.0, 1.0};
std::array<double, 3> _base_t_linear_vel = {0.0, 0.0, 0.0};
std::array<double, 3> _base_t_angular_vel = {0.0, 0.0, 0.0};
std::array<double, 3> _FL_foot_pos = {0.0, 0.0, 0.0};
std::array<double, 3> _FL_foot_vel = {0.0, 0.0, 0.0};
std::array<double, 3> _FR_foot_pos = {0.0, 0.0, 0.0};
std::array<double, 3> _FR_foot_vel = {0.0, 0.0, 0.0};
std::array<double, 3> _RL_foot_pos = {0.0, 0.0, 0.0};
std::array<double, 3> _RL_foot_vel = {0.0, 0.0, 0.0};
std::array<double, 3> _RR_foot_pos = {0.0, 0.0, 0.0};
std::array<double, 3> _RR_foot_vel = {0.0, 0.0, 0.0};
std::vector<float> axes = std::vector<float>(8, 0.0f);
std::vector<int> buttons = std::vector<int>(12, 0);
std::atomic<long long> current_time{0};  // latest /clock, shared with callbacks
long long control_time = 0;  // simulation timestamp sampled by the control thread
protected:
CmdPanel *cmdPanel = nullptr;
};

#endif  //IOINTERFACE_H
