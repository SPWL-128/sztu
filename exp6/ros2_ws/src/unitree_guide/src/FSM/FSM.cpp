/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#include "FSM/FSM.h"
#include "FSM/State_RL_test.h"
#include "common/mathTools.h"
#include <cstdlib>
#include <iostream>
#include <sstream>
#include <unistd.h>

FSM::FSM(CtrlComponents *ctrlComp)
    :_ctrlComp(ctrlComp){

    _stateList.invalid = nullptr;
    _stateList.passive = new State_Passive(_ctrlComp);
    _stateList.fixedStand = new State_FixedStand(_ctrlComp);
    _stateList.freeStand = new State_FreeStand(_ctrlComp);
    _stateList.trotting = new State_Trotting(_ctrlComp);
    _stateList.balanceTest = new State_BalanceTest(_ctrlComp);
    _stateList.swingTest = new State_SwingTest(_ctrlComp);
    _stateList.stepTest = new State_StepTest(_ctrlComp);
    _stateList.rl = new State_RL(_ctrlComp);
#ifdef COMPILE_WITH_MOVE_BASE
    _stateList.moveBase = new State_move_base(_ctrlComp);
#endif  // COMPILE_WITH_MOVE_BASE
    initialize();
}

FSM::~FSM(){
    _stateList.deletePtr();
}

void FSMStateList::deletePtr(){
    delete invalid;
    delete passive;
    delete fixedStand;
    delete freeStand;
    delete trotting;
    delete balanceTest;
    delete swingTest;
    delete stepTest;
    delete rl;
#ifdef COMPILE_WITH_MOVE_BASE
    delete moveBase;
#endif  // COMPILE_WITH_MOVE_BASE
}

void FSM::initialize(){
    if(!_stateNode && rclcpp::ok()){
        _stateNode = rclcpp::Node::make_shared("unitree_state");
        _statePub = _stateNode->create_publisher<std_msgs::msg::String>(
            "unitree_guide/state", 10);
    }
    // Start in FixedStand so the estimator and joint loop settle.  A nonzero
    // /robotN/cmd_vel raises UserCommand::L2_Y, which State_move_base handles;
    // the next transition enters the non-RL Trotting state.
    if (_ctrlComp->ctrlPlatform == CtrlPlatform::GAZEBO) {
        _currentState = static_cast<FSMState*>(_stateList.fixedStand);
    } else {
        _currentState = static_cast<FSMState*>(_stateList.passive);
    }
    _currentState -> enter();
    _currentState -> run();
    _nextState = _currentState;
    _mode = FSMMode::NORMAL;
    _resetLatch = false;
}

void FSM::run(){
    _startTime = getSystemTime();
    // The RL policy-switch service must answer while FixedStand is active;
    // State_RL::run() only spins when the RL state is active.
    if(_stateList.rl != nullptr){
        _stateList.rl->spinService();
    }
#ifdef COMPILE_WITH_MOVE_BASE
    // The move_base state owns its /cmd_vel subscription; keep it spinning even
    // while FixedStand is active so a nonzero command can request the switch.
    _stateList.moveBase->spinOnce();
#endif
    _ctrlComp->sendRecv();
#ifdef COMPILE_WITH_REAL_ROBOT
    _ctrlComp->ioInterFreeDog->sendRecv();
#endif
    _ctrlComp->runWaveGen();
    _ctrlComp->estimator->run();
    // Skip safety check during PASSIVE (already safe) and FIXEDSTAND (standing up
    // from ground requires tilt > 60 deg — the check would block the standup entirely)
    if(_currentState->_stateName != FSMStateName::PASSIVE &&
       _currentState->_stateName != FSMStateName::FIXEDSTAND){
        if(!checkSafty()){
            _ctrlComp->ioInter->setPassive();
            std::cerr << "[FSM SAFETY] Robot tilt > 60 deg, switching to PASSIVE" << std::endl;
        }
    }

    if(_ctrlComp->lowState->userCmd == UserCommand::RESET_SIM){
        if(!_resetLatch){
            _resetLatch = true;
            std::cout << "[FSM] Reset simulation requested" << std::endl;
            _currentState->exit();
            _ctrlComp->ioInter->resetSimulation();
            usleep(500000);  // wait 500ms for Gazebo to reset
            _currentState = _stateList.passive;
            _currentState->enter();
            _mode = FSMMode::NORMAL;
            std::cout << "[FSM] Reset done, back to PASSIVE" << std::endl;
        }
        return;
    } else {
        _resetLatch = false;
    }

    if(_mode == FSMMode::NORMAL){
        _currentState->run();
        _nextStateName = _currentState->checkChange();
        if(_nextStateName != _currentState->_stateName){
            _mode = FSMMode::CHANGE;
            _nextState = getNextState(_nextStateName);
            std::cout << "Switched from " << _currentState->_stateNameString
                      << " to " << _nextState->_stateNameString << std::endl;
        }
    }
    else if(_mode == FSMMode::CHANGE){
        _currentState->exit();
        _currentState = _nextState;
        _currentState->enter();
        _mode = FSMMode::NORMAL;
        _currentState->run();
    }

    if(_statePub && _ctrlComp->ioInter->control_time > 0){
        const double now = _ctrlComp->ioInter->control_time * 1e-6;
        if(now - _lastStatePubTime >= 0.1){
            _lastStatePubTime = now;
            const Vec3 pos = _ctrlComp->estimator->getPosition();
            const Vec3 vel = _ctrlComp->estimator->getVelocity();
            const Vec3 gyro = _ctrlComp->lowState->getGyro();
            const Vec3 rpy = rotMatToRPY(_ctrlComp->lowState->getRotMat());
            std::ostringstream os;
            os << "{\"fsm\":\"" << _currentState->_stateNameString << "\""
               << ",\"est_z\":" << pos(2)
               << ",\"roll\":" << rpy(0)
               << ",\"pitch\":" << rpy(1)
               << ",\"yaw\":" << rpy(2)
               << ",\"vx\":" << vel(0)
               << ",\"vy\":" << vel(1)
               << ",\"vz\":" << vel(2)
               << ",\"wz\":" << gyro(2)
               << ",\"base_hold\":"
               << (_ctrlComp->ioInter->isBaseHold() ? "true" : "false")
               << ",\"height_guard\":"
               << (_ctrlComp->heightGuard ? "true" : "false") << "}";
            std_msgs::msg::String msg;
            msg.data = os.str();
            _statePub->publish(msg);
        }
    }

    if(_ctrlComp->ctrlPlatform != CtrlPlatform::GAZEBO){
        absoluteWait(_startTime, (long long)(_ctrlComp->dt * 1000000));
    }
}

FSMState* FSM::getNextState(FSMStateName stateName){
    switch (stateName)
    {
    case FSMStateName::INVALID:
        std::cerr << "[FSM] INVALID state requested, falling back to PASSIVE" << std::endl;
        return _stateList.passive;
        break;
    case FSMStateName::PASSIVE:
        return _stateList.passive;
        break;
    case FSMStateName::FIXEDSTAND:
        return _stateList.fixedStand;
        break;
    case FSMStateName::FREESTAND:
        return _stateList.freeStand;
        break;
    case FSMStateName::TROTTING:
        return _stateList.trotting;
        break;
    case FSMStateName::BALANCETEST:
        return _stateList.balanceTest;
        break;
    case FSMStateName::SWINGTEST:
        return _stateList.swingTest;
        break;
    case FSMStateName::STEPTEST:
        return _stateList.stepTest;
        break;
#ifdef COMPILE_WITH_MOVE_BASE
    case FSMStateName::MOVE_BASE:
        return _stateList.moveBase;
        break;
#endif  // COMPILE_WITH_MOVE_BASE
    case FSMStateName::RL:
        return _stateList.rl;
        break;
    default:
        std::cerr << "[FSM] Unknown state requested, falling back to PASSIVE" << std::endl;
        return _stateList.passive;
        break;
    }
}

bool FSM::checkSafty(){
    // The angle with z axis less than 60 degree
    double r22 = _ctrlComp->lowState->getRotMat()(2,2);
    if(r22 < 0.5 ){
        std::cerr << "[FSM DIAG] RotMat(2,2)=" << r22
                  << "  quat=[" << _ctrlComp->lowState->imu.quaternion[0]
                  << ", " << _ctrlComp->lowState->imu.quaternion[1]
                  << ", " << _ctrlComp->lowState->imu.quaternion[2]
                  << ", " << _ctrlComp->lowState->imu.quaternion[3]
                  << "]" << std::endl;
        return false;
    }else{
        return true;
    }
}
