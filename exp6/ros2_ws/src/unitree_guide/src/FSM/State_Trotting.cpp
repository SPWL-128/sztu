/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#include "FSM/State_Trotting.h"
#include <iomanip>
#include <cstdlib>
#include <algorithm>

State_Trotting::State_Trotting(CtrlComponents *ctrlComp)
             :FSMState(ctrlComp, FSMStateName::TROTTING, "trotting"), 
              _est(ctrlComp->estimator), _phase(ctrlComp->phase), 
              _contact(ctrlComp->contact), _robModel(ctrlComp->robotModel), 
              _balCtrl(ctrlComp->balCtrl){
    _gait = new GaitGenerator(ctrlComp);

    _gaitHeight = 0.08;

#ifdef ROBOT_TYPE_Go1
    _Kpp = Vec3(70, 70, 70).asDiagonal();
    _Kdp = Vec3(10, 10, 10).asDiagonal();
    _kpw = 780; 
    _Kdw = Vec3(70, 70, 70).asDiagonal();
    _KpSwing = Vec3(400, 400, 400).asDiagonal();
    _KdSwing = Vec3(10, 10, 10).asDiagonal();
#endif

#ifdef ROBOT_TYPE_A1
    _Kpp = Vec3(20, 20, 100).asDiagonal();
    _Kdp = Vec3(20, 20, 20).asDiagonal();
    _kpw = 400;
    _Kdw = Vec3(50, 50, 50).asDiagonal();
    _KpSwing = Vec3(400, 400, 400).asDiagonal();
    _KdSwing = Vec3(10, 10, 10).asDiagonal();
#endif

    _vxLim = _robModel->getRobVelLimitX();
    _vyLim = _robModel->getRobVelLimitY();
    _wyawLim = _robModel->getRobVelLimitYaw();

    _vxLim << -0.8, 0.8;
    _vyLim << -0.6, 0.6;
    _wyawLim << -1.0, 1.0;

    if (rclcpp::ok()) {
        _debugNode = rclcpp::Node::make_shared("unitree_trotting_debug");
        _cmdDebugPub = _debugNode->create_publisher<geometry_msgs::msg::Twist>(
            "/unitree_guide/cmd_speed", 10);
    }

}

State_Trotting::~State_Trotting(){
    delete _gait;
}

void State_Trotting::enter(){
    _pcd = _est->getPosition();
    // Hold the height reached at the end of FixedStand instead of a hard-coded
    // 0.318 m.  The estimator and the leg kinematics have a small constant
    // offset; using the measured height avoids a step at the trot transition.
    _pcd(2) = std::max(_est->getPosition()(2), 0.28);
    _vCmdBody.setZero();
    _vCmdBodyPrev.setZero();
    _yawCmd = _lowState->getYaw();
    _Rd = rotz(_yawCmd);
    _wCmdGlobal.setZero();
    _dYawCmd = 0;
    _dYawCmdPast = 0;
    _dYawCmdPrev = 0;
    _heightGuardTime = 0.0;
    _ctrlComp->heightGuard = false;

    _ctrlComp->ioInter->zeroCmdPanel();
    _gait->restart();
}

void State_Trotting::exit(){
    _ctrlComp->ioInter->zeroCmdPanel();
    _ctrlComp->setAllSwing();
}

FSMStateName State_Trotting::checkChange(){
    if(_ctrlComp->ioInter->isBaseHold()){
        return FSMStateName::FIXEDSTAND;
    }
    if(_lowState->userCmd == UserCommand::L2_B){
        return FSMStateName::PASSIVE;
    }
    else if(_lowState->userCmd == UserCommand::L2_A){
        return FSMStateName::FIXEDSTAND;
    }
    else if(_lowState->userCmd == UserCommand::L1_X){
        return FSMStateName::TROTTING;
    }
    else{
        return FSMStateName::TROTTING;
    }
}

void State_Trotting::run(){
    _posBody = _est->getPosition();
    _velBody = _est->getVelocity();
    _posFeet2BGlobal = _est->getPosFeet2BGlobal();
    _posFeetGlobal = _est->getFeetPos();
    _velFeetGlobal = _est->getFeetVel();
    _B2G_RotMat = _lowState->getRotMat();
    _G2B_RotMat = _B2G_RotMat.transpose();
    _yaw = _lowState->getYaw();
    _dYaw = _lowState->getDYaw();

    // A sitting robot has no meaningful joint control left; stop the gait and
    // let the FSM enter PASSIVE instead of running the torque loop into the
    // joint limits.  This uses the estimator only, never Gazebo truth.
    if (_posBody(2) < 0.22) {
        _heightGuardTime += _ctrlComp->dt;
    } else {
        _heightGuardTime = 0.0;
    }
    if (_heightGuardTime > 1.0) {
        _heightGuardTime = 0.0;
        _ctrlComp->heightGuard = true;
        std::cerr << "[FSM HEIGHT GUARD] est_z=" << _posBody(2)
                  << " ; switching to PASSIVE" << std::endl;
        _ctrlComp->ioInter->setPassive();
    }

    _userValue = _lowState->userValue;

    getUserCmd();
    calcCmd();

    _gait->setGait(_vCmdGlobal.segment(0,2), _wCmdGlobal(2), _gaitHeight);
    _gait->run(_posFeetGlobalGoal, _velFeetGlobalGoal);

    calcTau();

    // Publish the complete speed path every ten simulation control cycles.
    // The fields are kept in SI
    // units so it is possible to distinguish an input problem from an
    // estimator/control problem without reading console output:
    //   linear.x = keyboard target, linear.y = post-limit target,
    //   linear.z = estimator velocity, angular.x = velocity error.
    if (_cmdDebugPub && (++_cmdDebugCount % 10 == 0)) {
        geometry_msgs::msg::Twist msg;
        msg.linear.x = _vCmdBody(0);
        msg.linear.y = _vCmdGlobal(0);
        msg.linear.z = _velBody(0);
        msg.angular.x = _velError(0);
        msg.angular.z = _dYawCmd;
        _cmdDebugPub->publish(msg);
    }

    calcQQd();

    if(checkStepOrNot()){
        _ctrlComp->setStartWave();
    }else{
        _ctrlComp->setAllStance();
    }

    // The old pure-torque stance gains (Kp=0.8) are the upstream tuning and
    // were stable on the flat floor.  Keep the QP feed-forward at full scale;
    // the arm/sensor payload is handled by matching BalanceCtrl's mass below.
    _lowCmd->setTau(_tau);
    _lowCmd->setQ(vec34ToVec12(_qGoal));
    _lowCmd->setQd(vec34ToVec12(_qdGoal));

    for(int i(0); i<4; ++i){
        if((*_contact)(i) == 0){
            _lowCmd->setSwingGain(i);
        }else{
            _lowCmd->setStableGain(i);
        }
    }

}

bool State_Trotting::checkStepOrNot(){
    if( (fabs(_vCmdBody(0)) > 0.03) ||
        (fabs(_vCmdBody(1)) > 0.03) ||
        (fabs(_posError(0)) > 0.08) ||
        (fabs(_posError(1)) > 0.08) ||
        (fabs(_velError(0)) > 0.05) ||
        (fabs(_velError(1)) > 0.05) ||
        (fabs(_dYawCmd) > 0.12) ){
        return true;
    }else{
        return false;
    }
}

void State_Trotting::setHighCmd(double vx, double vy, double wz){
    _vCmdBody(0) = vx;
    _vCmdBody(1) = vy;
    _vCmdBody(2) = 0; 
    _dYawCmd = wz;
}

void State_Trotting::getUserCmd(){
    /* Movement */
    double vxRaw = invNormalize(_userValue.ly, _vxLim(0), _vxLim(1));
    double vyRaw = -invNormalize(_userValue.lx, _vyLim(0), _vyLim(1));

    /* Turning */
    double dYawRaw = -invNormalize(_userValue.rx, _wyawLim(0), _wyawLim(1));
    dYawRaw = 0.9*_dYawCmdPast + (1-0.9) * dYawRaw;
    _dYawCmdPast = dYawRaw;

    // Ramp the command instead of applying nav3d's 10 Hz step directly.
    const double dt = _ctrlComp->dt;
    _vCmdBody(0) = _vCmdBodyPrev(0) + std::clamp(
        vxRaw - _vCmdBodyPrev(0), -1.0 * dt, 1.0 * dt);
    _vCmdBody(1) = _vCmdBodyPrev(1) + std::clamp(
        vyRaw - _vCmdBodyPrev(1), -0.5 * dt, 0.5 * dt);
    _vCmdBody(2) = 0;
    _dYawCmd = _dYawCmdPrev + std::clamp(
        dYawRaw - _dYawCmdPrev, -1.0 * dt, 1.0 * dt);
    _vCmdBodyPrev = _vCmdBody;
    _dYawCmdPrev = _dYawCmd;
}

void State_Trotting::calcCmd(){
    /* Movement */
    _vCmdGlobal = _B2G_RotMat * _vCmdBody;

    _vCmdGlobal(0) = saturation(_vCmdGlobal(0), Vec2(_velBody(0)-0.2, _velBody(0)+0.2));
    _vCmdGlobal(1) = saturation(_vCmdGlobal(1), Vec2(_velBody(1)-0.2, _velBody(1)+0.2));

    _pcd(0) = saturation(_pcd(0) + _vCmdGlobal(0) * _ctrlComp->dt, Vec2(_posBody(0) - 0.05, _posBody(0) + 0.05));
    _pcd(1) = saturation(_pcd(1) + _vCmdGlobal(1) * _ctrlComp->dt, Vec2(_posBody(1) - 0.05, _posBody(1) + 0.05));

    _vCmdGlobal(2) = 0;

    /* Turning */
    _yawCmd = _yawCmd + _dYawCmd * _ctrlComp->dt;

    _Rd = rotz(_yawCmd);
    _wCmdGlobal(2) = _dYawCmd;
    // std::cout << "_vCmdBody(0): " << _vCmdBody(0) << std::endl;
    // std::cout << "_vCmdBody(1): " << _vCmdBody(1) << std::endl;
    // std::cout << "_dYawCmd: " << _dYawCmd << std::endl;
}

void State_Trotting::calcTau(){
    _posError = _pcd - _posBody;
    _velError = _vCmdGlobal - _velBody;

    _ddPcd = _Kpp * _posError + _Kdp * _velError;
    _dWbd  = _kpw*rotMatToExp(_Rd*_G2B_RotMat) + _Kdw * (_wCmdGlobal - _lowState->getGyroGlobal());

    _ddPcd(0) = saturation(_ddPcd(0), Vec2(-3, 3));
    _ddPcd(1) = saturation(_ddPcd(1), Vec2(-3, 3));
    _ddPcd(2) = saturation(_ddPcd(2), Vec2(-5, 5));

    _dWbd(0) = saturation(_dWbd(0), Vec2(-40, 40));
    _dWbd(1) = saturation(_dWbd(1), Vec2(-40, 40));
    _dWbd(2) = saturation(_dWbd(2), Vec2(-10, 10));

    _forceFeetGlobal = - _balCtrl->calF(_ddPcd, _dWbd, _B2G_RotMat, _posFeet2BGlobal, *_contact);

    for(int i(0); i<4; ++i){
        if((*_contact)(i) == 0){
            _forceFeetGlobal.col(i) = _KpSwing*(_posFeetGlobalGoal.col(i) - _posFeetGlobal.col(i)) + _KdSwing*(_velFeetGlobalGoal.col(i)-_velFeetGlobal.col(i));
        }
    }

    _forceFeetBody = _G2B_RotMat * _forceFeetGlobal;
    _q = vec34ToVec12(_lowState->getQ());
    _tau = _robModel->getTau(_q, _forceFeetBody);
}

void State_Trotting::calcQQd(){

    Vec34 _posFeet2B;
    _posFeet2B = _robModel->getFeet2BPositions(*_lowState,FrameType::BODY);
    
    for(int i(0); i<4; ++i){
        _posFeet2BGoal.col(i) = _G2B_RotMat * (_posFeetGlobalGoal.col(i) - _posBody);
        _velFeet2BGoal.col(i) = _G2B_RotMat * (_velFeetGlobalGoal.col(i) - _velBody); 
        // _velFeet2BGoal.col(i) = _G2B_RotMat * (_velFeetGlobalGoal.col(i) - _velBody - _B2G_RotMat * (skew(_lowState->getGyro()) * _posFeet2B.col(i)) );  //  c.f formula (6.12) 
    }

    // Stance legs follow the gait's foot target, but a fixed nominal leg
    // length is still useful as a sanity clamp: if the body sinks, the target
    // is extended instead of copying the collapsed measured leg.  The low
    // stance Kp (0.8) keeps this as a slow correction, not a stiff position
    // loop that would fight the QP.
    const double nominalLegZ = _robModel->getFeetPosIdeal()(2, 0);
    const double heightError = _pcd(2) - _posBody(2);
    for(int i(0); i<4; ++i){
        if((*_contact)(i) == 1 && heightError > 0.03){
            _posFeet2BGoal(2, i) = std::clamp(
                nominalLegZ - heightError, -0.38, -0.20);
        }
    }
    
    _qGoal = vec12ToVec34(_robModel->getQ(_posFeet2BGoal, FrameType::BODY));
    _qdGoal = vec12ToVec34(_robModel->getQd(_posFeet2B, _velFeet2BGoal, FrameType::BODY));
}
