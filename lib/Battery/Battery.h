#pragma once

#include "HomeSpan.h"

#define BATTERY_DEBUG       false

#define LOW_PERCENT         70      // Level where we consider the battery low 
#define LOOP_UPDATE         5000    // Update Homekit every 5s
#define ANALOG_READ_DELAY   1000    // Analog read every sec

class BATTERY {
    int chargerPin;         // pin to use for an analog read of Battery Voltage
    int minReading;         // min expected analog value of Battery Voltage (corresponding to 0% charged)
    int maxReading;         // max expected analog value of Battery Voltage (corresponding to 100% charged)
    float analogReading;    // analog reading of the Battery Voltage

    public:
    int batteryPin;         // pin to use for an analog read of Battery Voltage

    BATTERY(int batteryPin, int chargerPin, int minReading, int maxReading){
        this->batteryPin = batteryPin;
        this->chargerPin = chargerPin;
        this->minReading = minReading;
        this->maxReading = maxReading;
        analogReading = maxReading;

        pinMode(chargerPin, INPUT);

        // start background task to measure analogRead
        xTaskCreateUniversal(batteryUpdate, "batteryTaskHandle", 4096, this, 2, NULL, 1);   
    }

    /**
     * @brief Get the Percent Charged the battery
     * 
     * @return int 
     */
    int getPercentCharged(){
        int percentCharged = 100.0 * (analogReading - minReading) / (maxReading - minReading);

        if(percentCharged > 100)
            percentCharged = 100;
        else if(percentCharged < 0)
            percentCharged = 0;

        return(percentCharged);
    }

    /**
     * @brief Is the charger plugged in the table and charging
     * 
     * @return int HIGH battery is charging, LOW battery is not charging
     */
    int getChargingState() {
        return(digitalRead(this->chargerPin));
    }

    /**
     * @brief Smoothed analog reading of the battery voltage
     * 
     * @return int 
     */
    int getReading() {
        return(analogReading);
    }

    /**
     * @brief Battery is empty (below minReading) and no charger is plugged in: the motor must not run
     * 
     * @return boolean 
     */
    boolean isCritical() {
        return(getPercentCharged() <= 0 && getChargingState() == LOW);
    }

    /**
     * @brief background task to update the battery properties, based on last measure 
     * 
     * @param args pass this Battery class 
     */
    static void batteryUpdate(void *args){
        BATTERY *b = (BATTERY*)args;
        for(;;){
            uint16_t aR = analogRead(b->batteryPin);

            // use exponential smoothing
            b->analogReading *= 0.9;
            b->analogReading += 0.1 * aR;

            if(BATTERY_DEBUG){
                LOG1("BATTERY: %u -- %u\n", (unsigned int)aR, (unsigned int)b->analogReading);
            }
            delay(ANALOG_READ_DELAY);
        }
    }
};

struct Battery_Status : Service::BatteryService {
    // create an instance of the BATTERY Class for use by the Battery Service
    BATTERY *               Battery;
    
    SpanCharacteristic *    percentCharged;
    SpanCharacteristic *    chargingState;
    SpanCharacteristic *    lowBattery;

    Battery_Status(int batteryPin, int chargerPin, int minReading, int maxReading) : Service::BatteryService() {
        Battery = new BATTERY(batteryPin, chargerPin, minReading, maxReading);

        percentCharged = new Characteristic::BatteryLevel(Battery->getPercentCharged());
        chargingState = new Characteristic::ChargingState(Battery->getChargingState());
        lowBattery = new Characteristic::StatusLowBattery(Battery->getPercentCharged() < LOW_PERCENT ? 1 : 0);
    }

    void loop() override {
        // update Charging State immediately if changed
        if(Battery->getChargingState() != chargingState->getVal())
            chargingState->setVal(Battery->getChargingState());

        // update Percent Charged only once every 5 seconds if changed
        if(percentCharged->timeVal() > LOOP_UPDATE && Battery->getPercentCharged() != percentCharged->getVal()) { 
            percentCharged->setVal(Battery->getPercentCharged());
            lowBattery->setVal(Battery->getPercentCharged() < LOW_PERCENT ? 1 : 0);
        }
    }

    void printStatus() {
        LOG1("\n#### Battery #####\n");
        LOG1("# is charging: %d\n", Battery->getChargingState());
        LOG1("# charged: %d%%\n", Battery->getPercentCharged());
        LOG1("# analog: %d\n", analogRead(Battery->batteryPin));
        LOG1("##################\n\n");
    }
};

#define ALERT_PERCENT       90      // Level where the "Not Charging" notification is sent (only if the charger is not plugged in)
#define ALERT_CLEAR_PERCENT 95      // Level where the alert is cleared (or as soon as the charger is plugged in)
#define ALERT_DELAY         30000   // Battery has to stay under ALERT_PERCENT that long (the motor makes the voltage drop for a while)

/**
 * HomeKit does not send a notification for the battery, but it does for sensors.
 * This Contact Sensor "opens" when the battery goes down to ALERT_PERCENT while the charger is not plugged in,
 * so the Home app can send a notification ("Not Charging was opened"): time to plug the charger,
 * long before the table shuts down.
 * Notifications have to be enabled for this sensor in the Home app.
 */
struct Battery_Alert : Service::ContactSensor {
    BATTERY *               Battery;

    SpanCharacteristic *    alertState;     // 0: battery OK or charging (contact closed), 1: battery going down, not charging (contact open)

    boolean                 isLow;
    uint32_t                lowSince;

    Battery_Alert(BATTERY * Battery) : Service::ContactSensor() {
        this->Battery = Battery;
        isLow = false;
        lowSince = 0;

        new Characteristic::ConfiguredName("Not Charging");
        alertState = new Characteristic::ContactSensorState(0);
    }

    void loop() override {
        const int percent = Battery->getPercentCharged();
        const boolean charging = Battery->getChargingState();

        if(alertState->getVal() == 0) {
            if(percent > ALERT_PERCENT || charging) {
                isLow = false;
            }
            else if(!isLow) {
                isLow = true;
                lowSince = millis();
            }
            else if(millis() - lowSince >= ALERT_DELAY) {
                LOG1("BATTERY: %d%% and not charging, sending alert to HomeKit\n", percent);
                alertState->setVal(1);
            }
        }
        else if(charging || percent >= ALERT_CLEAR_PERCENT) {
            LOG1("BATTERY: alert cleared\n");
            alertState->setVal(0);
            isLow = false;
        }
    }
};
