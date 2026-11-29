/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#include <iostream>
#include <cmath>
#include <cstdlib>
#include "FSM/State_FixedStand.h"

State_FixedStand::State_FixedStand(CtrlComponents *ctrlComp)
                :FSMState(ctrlComp, FSMStateName::FIXEDSTAND, "fixed stand"){}

void State_FixedStand::enter(){
    _stableTime = 0;
    _percent = 0;
    for(int i=0; i<4; i++){
        if(_ctrlComp->ctrlPlatform == CtrlPlatform::GAZEBO){
            _lowCmd->setSimStanceGain(i);
        }
        else if(_ctrlComp->ctrlPlatform == CtrlPlatform::REALROBOT){
            _lowCmd->setRealStanceGain(i);
        }
        _lowCmd->setZeroDq(i);
        _lowCmd->setZeroTau(i);
    }
    for(int i=0; i<12; i++){
        // The bring-up leg hold already keeps the SDF pose; do not ramp from a
        // possibly-zero joint feedback snapshot, which would drag the legs
        // from straight to the stance and push the robot across the floor.
        _lowCmd->motorCmd[i].q = _targetPos[i];
        _startPos[i] = _targetPos[i];
#ifdef COMPILE_WITH_REAL_ROBOT
        _startPos_real[i] = _ctrlComp->ioInterFreeDog->low_state.motorState_free_dog[i].q;
#endif
    }
    _ctrlComp->setAllStance();
}

void State_FixedStand::run(){
    _percent += _ctrlComp->dt / (_duration * 0.004);
    _percent = _percent > 1 ? 1 : _percent;
    for(int j=0; j<12; j++){
        _lowCmd->motorCmd[j].q = (1 - _percent)*_startPos[j] + _percent*_targetPos[j];
    }

    // Do not accept a trot command until the stand-up ramp is complete and the
    // robot has actually been upright for a while.  The old code switched on
    // the first /cmd_vel while the legs were still ramping.
    if(_percent >= 1.0f){
        const double estZ = _ctrlComp->estimator->getPosition()(2);
        const double r22 = _lowState->getRotMat()(2, 2);
        if(estZ > 0.28 && r22 > std::cos(5.0 * M_PI / 180.0)){
            _stableTime += _ctrlComp->dt;
        }else{
            _stableTime = 0;
        }
    }else{
        _stableTime = 0;
    }

#ifdef COMPILE_WITH_REAL_ROBOT
    if (real == true){
        for(int j=0; j<12; j++){
            std::vector<double> joint{(1 - _percent)*_startPos_real[j] + \
                _percent*_targetPos[j], 0, 0, real_stand_p[j], real_stand_d[j]};
            _ctrlComp->ioInterFreeDog->setCmd(j,joint);
        }
    }
#endif
}

void State_FixedStand::exit(){
    _percent = 0;
}

FSMStateName State_FixedStand::checkChange(){
    if(_ctrlComp->ioInter->isBaseHold()){
        return FSMStateName::FIXEDSTAND;
    }
    if(_lowState->userCmd == UserCommand::L2_B){
        return FSMStateName::PASSIVE;
    }
    else if(_lowState->userCmd == UserCommand::L2_X){
        return FSMStateName::FREESTAND;
    }
    else if(_lowState->userCmd == UserCommand::START &&
            _percent >= 1.0f && _stableTime > 1.5f){
        return FSMStateName::TROTTING;
    }
    else if(_lowState->userCmd == UserCommand::L1_X){
        return FSMStateName::BALANCETEST;
    }
    else if(_lowState->userCmd == UserCommand::L1_A){
        return FSMStateName::SWINGTEST;
    }
    else if(_lowState->userCmd == UserCommand::L1_Y){
        return FSMStateName::STEPTEST;
    }
#ifdef COMPILE_WITH_MOVE_BASE
    else if(_lowState->userCmd == UserCommand::L2_Y){
        return FSMStateName::MOVE_BASE;
    }
#endif  // COMPILE_WITH_MOVE_BASE
    else if(_lowState->userCmd == UserCommand::RL){
        return FSMStateName::RL;
    }
    else{
        return FSMStateName::FIXEDSTAND;
    }
}
