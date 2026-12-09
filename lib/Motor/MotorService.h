#pragma once

#include "MotorDriver.h"

/************************************************************************************************************
 *
 * SERVICE
 *
 * Thin HomeKit layer: forwards the requested position to the motor task and reports the position back.
 * Nothing here blocks, the motor itself is handled by MOTOR_DRIVER in its own task.
 *
*************************************************************************************************************/
struct MotorDriver_Service : Service::WindowCovering {
    // create an instance of the MOTOR Class for use by the Motor_Status Service
    MOTOR_DRIVER *          motor;

    SpanCharacteristic *    currentPos;
    SpanCharacteristic *    targetPos;

    MotorDriver_Service(
        int inaPin,
        int inbPin,
        int pwmPin,
        int sel0Pin,
        int sel1Pin,
        int senseEnPin,
        int vnhSensePin,
        int vnhSenseStall,
        int vnhSenseFlat,
        int motorLEDPin,
        int astroOpenPin,
        int astroClosePin,
        int defaultSpeed
    ) : Service::WindowCovering() {
        // Positions are stored in NVS so the table knows where it is after a reboot
        currentPos = new Characteristic::CurrentPosition(0, true);
        targetPos = new Characteristic::TargetPosition(0, true);

        motor = new MOTOR_DRIVER(inaPin, inbPin, pwmPin, sel0Pin, sel1Pin, senseEnPin, vnhSensePin, vnhSenseStall, vnhSenseFlat,
                    motorLEDPin, astroOpenPin, astroClosePin, defaultSpeed, currentPos->getVal<int>());
    }

    /**
     * @brief declare the table is at a given position without moving it (HomeKit is updated from loop)
     *
     */
    void setCurrentPosition(int pos) {
        motor->requestPosition(pos);
    }

    /**
     * @brief Update coming from HomeKit to set the table to a new position
     *
     * @return boolean tells HomeKit we took into account the update
     */
    boolean update() override {
        if(targetPos->updated()) {
            const int tarPos = targetPos->getNewVal<int>();
            LOG1("\n############\n# currentPos: %d\ttargetPos: %d\n############\n\n", currentPos->getVal<int>(), tarPos);
            motor->requestTarget(tarPos);
        }
        return(true);
    }

    /**
     * @brief report the position to HomeKit each time the motor task says it changed
     *
     */
    void loop() override {
        if(!motor->takePositionChanged()) return;

        const int pos = lround(motor->currentPos);

        if(currentPos->getVal<int>() != pos) {
            currentPos->setVal(pos);
        }
        // The table stopped: target = current, otherwise HomeKit shows "Opening..." forever.
        // Not while a move is running or about to start, to keep the target HomeKit asked for.
        if(!motor->isBusy() && targetPos->getVal<int>() != pos) {
            targetPos->setVal(pos);
        }
    }
};
