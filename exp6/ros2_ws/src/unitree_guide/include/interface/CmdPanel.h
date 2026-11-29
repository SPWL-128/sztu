/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#ifndef CMDPANEL_H
#define CMDPANEL_H

#include "message/unitree_joystick.h"
#include "common/enumClass.h"
#include <pthread.h>
#include <mutex>
#include <cmath>
#include <cstdlib>

#ifdef COMPILE_WITH_REAL_ROBOT
    #ifdef ROBOT_TYPE_A1
        #include "unitree_legged_sdk/unitree_legged_sdk.h"
    #endif  // ROBOT_TYPE_A1
    #ifdef ROBOT_TYPE_Go1
        #include "unitree_legged_sdk/unitree_legged_sdk.h"
    #endif  // ROBOT_TYPE_Go1
#endif  // COMPILE_WITH_REAL_ROBOT

struct UserValue{
    float lx;
    float ly;
    float rx;
    float ry;
    float L2;
    UserValue(){
        setZero();
    }
    void setZero(){
        lx = 0;
        ly = 0;
        rx = 0;
        ry = 0;
        L2 = 0;
    }
};

class CmdPanel{
public:
    CmdPanel(){
        const char *rl = std::getenv("EXP6_RL_GAIT");
        rlMode = rl != nullptr && rl[0] != '\0' && rl[0] != '0';
    }
    virtual ~CmdPanel(){}
    bool isRlMode() const {return rlMode;}
    UserCommand getUserCmd(){std::lock_guard<std::mutex> lock(inputMutex); return userCmd;}
    UserValue getUserValue(){std::lock_guard<std::mutex> lock(inputMutex); return userValue;}
    void getUserInput(UserCommand &cmd, UserValue &value){
        std::lock_guard<std::mutex> lock(inputMutex);
        cmd = userCmd;
        value = userValue;
    }
    void setPassive(){std::lock_guard<std::mutex> lock(inputMutex); userCmd = UserCommand::L2_B;}
    void setFixedStand(){std::lock_guard<std::mutex> lock(inputMutex); userCmd = UserCommand::L2_A;}
    void setBaseHold(bool hold){
        std::lock_guard<std::mutex> lock(inputMutex);
        baseHold = hold;
        if (hold) {
            userCmd = UserCommand::L2_A;
            userValue.setZero();
        }
    }
    bool isBaseHold() {
        std::lock_guard<std::mutex> lock(inputMutex);
        return baseHold;
    }
    void setTwist(float vx, float vy, float wz){
        std::lock_guard<std::mutex> lock(inputMutex);
        if (baseHold) {
            userValue.setZero();
            return;
        }
        if (std::abs(vx) + std::abs(vy) + std::abs(wz) > 0.01) {
            userCmd = rlMode ? UserCommand::RL : UserCommand::START;
            userValue.ly = vx / 0.8f;
            userValue.lx = -vy / 0.6f;
            userValue.rx = -wz / 1.0f;
        } else {
            userValue.setZero();
        }
    }
    bool keyboardOverrideActive(){
        std::lock_guard<std::mutex> lock(inputMutex);
        return keyboardOverride;
    }
    void clearKeyboardOverride(){
        std::lock_guard<std::mutex> lock(inputMutex);
        keyboardOverride = false;
        userValue.setZero();
    }
    void setZero(){
        std::lock_guard<std::mutex> lock(inputMutex);
        keyboardOverride = false;
        userValue.setZero();
    }
#ifdef COMPILE_WITH_REAL_ROBOT
    virtual void receiveHandle(UNITREE_LEGGED_SDK::LowState *lowState){};
#endif  // COMPILE_WITH_REAL_ROBOT
protected:
    virtual void* run(void *arg){return NULL;}
    std::mutex inputMutex;
    UserCommand userCmd = UserCommand::NONE;
    UserValue userValue;
    bool rlMode = false;
    bool baseHold = false;
    // In hybrid RL mode, a motion key takes control from /cmd_vel.  SPACE
    // clears this flag and returns control to the program.
    bool keyboardOverride = false;
};

#endif  // CMDPANEL_H
