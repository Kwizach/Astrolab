#include <Arduino.h>
#include "HomeSpan.h"
#include "driver/gpio.h"
#include "esp_sleep.h"

#include "Battery.h"
#include "MotorService.h"

// HS_LED
// Red LED on the table that indicates HomeSpan status
#define O_HS_LED                GPIO_NUM_23
// MOTOR_LED
// Green LED on the table that indicates when the motor runs
#define O_MOTOR_LED             GPIO_NUM_22
// HS_BTN
// On/Off button on the table that controls HomeSpan.
// Must be always ON. Press OFF for 3 seconds to start command options.
#define I_HS_BTN                GPIO_NUM_18
// ASTRO_OPEN
// OPEN button on the table, to manually start opening the table.
// NOTE: firmware used to read the two buttons crossed (19 was named OPEN but acted as CLOSE).
// Pins are now assigned so the buttons behave exactly as before: swap 21 and 19 if they are reversed.
#define I_ASTRO_OPEN            GPIO_NUM_21
// ASTRO_CLOSE
// CLOSE button on the table, to manually start closing the table.
#define I_ASTRO_CLOSE           GPIO_NUM_19
// VBATT_ADC
// Control the voltage of the battery. Bulk needs > 7V to provide 5V
// And battery also get damaged under 7V. So VBATT_ANALOG_MIN should be at ~7.5V
// The motor refuses to start below VBATT_ANALOG_MIN (unless the charger is plugged in).
// Below VBATT_ANALOG_MIN the ESP32 also turns everything off and goes to deep sleep, see LOW BATTERY CUTOFF.
// while in deepsleep mode it would be nice to have the red LED blinking, saying the battery is low
#define A_VBATT_ADC             GPIO_NUM_39     // ADC1_3
// Calibration: the battery goes to the ADC through a divider (2.43k / 604 ohm, x0.199), so
//   12V  (battery full)  -> ~2.39V on the pin -> analog ~2800
//   7.5V (battery empty) -> ~1.49V on the pin -> analog ~1700
// The ESP32 ADC is not very accurate (about +/-0.2V on the battery): to adjust, measure the battery
// with a multimeter and compare with "analog" given by the 'b' serial command.
#define VBATT_ANALOG_MIN        1700            // 7.5V
#define VBATT_ANALOG_MAX        2800            // 12V

// LOW BATTERY CUTOFF
// When the battery stays below VBATT_ANALOG_MIN with no charger plugged in: motor driver in standby,
// LEDs off, WiFi off, ESP32 in deep sleep. It wakes up when the charger is plugged in (I_VCHARG),
// and every LOW_BATT_RECHECK_S to measure the battery again (takes a fraction of a second, WiFi stays off).
// Set LOW_BATT_SLEEP_ENABLED to 0 when working on the bench powered by USB without the battery,
// otherwise the board reads 0V and goes to sleep right after boot.
#define LOW_BATT_SLEEP_ENABLED  1
// Battery has to stay low that long (motor not running) before going to sleep
#define LOW_BATT_SLEEP_DELAY_MS 60000
// Once asleep, the battery has to be back above this level to restart without the charger.
// Higher than VBATT_ANALOG_MIN: an empty battery recovers a bit when nothing draws on it.
#define VBATT_ANALOG_WAKE       (VBATT_ANALOG_MIN + 150)
#define LOW_BATT_RECHECK_S      600

// Pin to detect if a charger is plugged in the table.
#define I_VCHARG                GPIO_NUM_4
// Motor driver control pins
#define O_IN_A                  GPIO_NUM_27
#define O_IN_B                  GPIO_NUM_33
#define O_PWMD                  GPIO_NUM_25
#define O_SEL_0                 GPIO_NUM_13
#define O_SEL_1                 GPIO_NUM_32
#define O_SENSE_EN              GPIO_NUM_14
#define A_VNHSENSE              GPIO_NUM_35     // ADC1_CH7
// Stall detection, see VNHSense.h. Measured on the table:
// - the reading is 500 to 1450 while the table moves (1000 to 2150 when the mechanism had more friction),
//   and moves all the time (range 60 to 700 over 500ms)
// - with the motor blocked it follows the PWM (about 35 per PWM point: ~1750 at 50, ~2850 at 80, 3500 or more at 100)
//   and is flat (+/-10)
// Over current limit (serial command: @t <num>): above what is seen while moving, below a blocked motor at 75% or more.
// Under 75% PWM a blocked motor stays below it, the flat current detection takes over.
#define VNHSENSE_STALL          2500
// The motor is blocked if the reading stays within this range for 500ms (serial command: @f <num>, 0 = off)
#define VNHSENSE_FLAT           30

#define MANUFACTURER            "Arrakis"
#define SERIALNUMBER            "ASTRO-V5"
#define MODEL                   "Astrolab_v5"
#define FIRMWAREREVISION        "5.0"
#define INSTALLSSID             "Astrolab_v5-Setup"
// INSTALLPASS and PAIRINGCODE are in include/secrets.h (not committed, copy secrets.h.example)
#include "secrets.h"

// HomeSpan Log Level
// sets the logging level for diagnostic messages, where:
// 0 = top-level HomeSpan status messages, and any LOG0() messages specified in the sketch by the user (default)
// 1 = all HomeSpan status messages, and any LOG1() messages specified in the sketch by the user
// 2 = all HomeSpan status messages plus all HAP communication packets to and from the HomeSpan device, as well as all LOG1() and LOG2() messages specified in the sketch by the user
// -1 = supresses ALL HomeSpan status messages, including all LOG0(), LOG1(), and LOG2() messages specified in the sketch by the user, freeing up the Serial port for other uses
#define HS_LOG_LEVEL            1

// Default manual speed
#define MANUAL_PWM          100

MotorDriver_Service*    motorService;
Battery_Status*         batteryService;

/**
 * @brief User define SpanUserCommand to retrieve battery Status
 * 
 */
void batteryStatus(const char *buf){
    batteryService->printStatus();
}

/**
 * @brief User define SpanUserCommand to retrieve motorDriver Status
 * 
 */
void motorDriverStatus(const char *buf){
    motorService->motor->printStatus();
}

/**
 * @brief User define SpanUserCommand to set current position
 * 
 */
void setTablePosition(const char *buf){
    int pos = atoi(buf+1);      // read the value of <num> specified
    if(pos < 0) {
        pos = 0;
    }
    else if(pos > 100 ) {
        pos = 100;
    }

    motorService->setCurrentPosition(pos);      // motor task applies it, then HomeKit is updated
}

/**
 * @brief User define SpanUserCommand to set default manual speed
 * 
 */
void setDefaultSpeed(const char *buf){
    int speed = atoi(buf+1);      // read the value of <num> specified
    if(speed < 0) {
        speed = 0;
    }
    else if(speed > 100 ) {
        speed = 100;
    }

    motorService->motor->setDefaultSpeed(speed);    // limited to MOTOR_MIN_SPEED..100
    motorService->motor->printStatus();
}

/**
 * @brief User define SpanUserCommand to set the over current stall limit (not saved, back to VNHSENSE_STALL at reboot)
 * 
 */
void setStallLimit(const char *buf){
    motorService->motor->vnhSense->maxReading = constrain(atoi(buf+1), 0, 4095);
    motorService->motor->printStatus();
}

/**
 * @brief User define SpanUserCommand to set the flat current range (not saved, back to VNHSENSE_FLAT at reboot)
 * 
 */
void setFlatRange(const char *buf){
    motorService->motor->vnhSense->flatRange = constrain(atoi(buf+1), 0, 4095);
    motorService->motor->printStatus();
}

/**
 * @brief Tells the motor not to start when the battery is too low
 * 
 */
bool batteryTooLow(void){
    return batteryService->Battery->isCritical();
}

/**
 * @brief Status Update callback function when button is press
 * 
 * @param status 
 */
void statusUpdate(HS_STATUS status){
    LOG1("\n*** HOMESPAN STATUS CHANGE: %s\n",homeSpan.statusString(status));
}

/**
 * @brief Initialize HomeSpan environment.
 * Declare the device Services to HomeKit.
 * 
 */
void initHomeKit(void) {
    homeSpan.setLogLevel(HS_LOG_LEVEL);
    homeSpan.setStatusPin(O_HS_LED);
    // Device Configuration Mode
    // 1. Exit Device Configuration Mode.
    // 2. Reboot the device.
    // 3. Launch HomeSpan’s temporary WiFi network.
    // 4. Unpair the device from Apple HomeKit.
    // 5. Erase stored WiFi Credentials.
    homeSpan.setStatusCallback(statusUpdate);                       // set callback function
    homeSpan.setStatusAutoOff(60);                                  // Turn off the red LED after 60s.
    // https://github.com/HomeSpan/HomeSpan/blob/master/docs/UserGuide.md#device-configuration-mode
    homeSpan.setControlPin(I_HS_BTN, PushButton::TRIGGER_ON_LOW);
    // sets the SSID (network name) of the HomeSpan Setup Access Point
    homeSpan.setApSSID(INSTALLSSID);
    // sets the password of the HomeSpan Setup Access Point 
    homeSpan.setApPassword(INSTALLPASS);
    // sets the Setup Pairing Code
    homeSpan.setPairingCode(PAIRINGCODE);
    // sets the version of a HomeSpan sketch to sVer
    homeSpan.setSketchVersion(FIRMWAREREVISION);

    homeSpan.begin(Category::Other, MODEL);

    new SpanAccessory();                                            // create a new HAP Accessory
        new Service::AccessoryInformation();                        // HAP requires every Accessory to implement an AccessoryInformation Service
            new Characteristic::Identify();                         // Create the required Identify Characteristic
            new Characteristic::Manufacturer(MANUFACTURER);         // Optional - Manufacturer of the Accessory
            new Characteristic::SerialNumber(SERIALNUMBER);         // Optional - Serial Number of the Accessory
            new Characteristic::Model(MODEL);                       // Optional - Model of the Accessory
            new Characteristic::FirmwareRevision(FIRMWAREREVISION); // Firmware of the Accessory
        
        batteryService = new Battery_Status(A_VBATT_ADC, I_VCHARG, VBATT_ANALOG_MIN, VBATT_ANALOG_MAX);

        // new Motor_Status();

        motorService = new MotorDriver_Service(O_IN_A, O_IN_B, O_PWMD, O_SEL_0, O_SEL_1, O_SENSE_EN, 
                    A_VNHSENSE, VNHSENSE_STALL, VNHSENSE_FLAT, O_MOTOR_LED, I_ASTRO_OPEN, I_ASTRO_CLOSE, MANUAL_PWM);
        motorService->motor->isLockedOut = batteryTooLow;

        // "Not Charging" sensor, so the Home app can send a notification when the battery goes down and the charger is not plugged in
        new Battery_Alert(batteryService->Battery);

    new SpanUserCommand('b', "get Battery Status", batteryStatus);
    new SpanUserCommand('s', "get MotorDriver Status", motorDriverStatus);
    new SpanUserCommand('p', "<num> set table current position", setTablePosition);
    new SpanUserCommand('v', "<num> set manual speed", setDefaultSpeed);
    new SpanUserCommand('t', "<num> set stall over current limit", setStallLimit);
    new SpanUserCommand('f', "<num> set stall flat current range (0 = off)", setFlatRange);

    homeSpan.autoPoll();
}

// Pins of the motor driver: kept LOW while in deep sleep so the driver stays in standby
const gpio_num_t motorDriverPins[] = { O_IN_A, O_IN_B, O_PWMD, O_SEL_0, O_SEL_1, O_SENSE_EN };

/**
 * @brief Release the pins that were locked LOW during deep sleep.
 * Must be done at every boot, a locked pin ignores pinMode/digitalWrite.
 * 
 */
void releaseSleepPinHolds(void) {
    gpio_deep_sleep_hold_dis();
    for(gpio_num_t pin : motorDriverPins) {
        gpio_hold_dis(pin);
    }
}

/**
 * @brief Battery is too low: turn everything off and put the ESP32 in deep sleep.
 * Never returns, the ESP32 reboots when it wakes up.
 * 
 */
void enterLowBatterySleep(int reading) {
    Serial.printf("\n*** BATTERY LOW (analog: %d, min: %d): everything OFF, going to deep sleep.\n", reading, VBATT_ANALOG_MIN);
    Serial.printf("*** Plug the charger to wake up.\n\n");
    Serial.flush();

    // Stop the motor for good and let the motor task take it into account
    if(motorService != nullptr) {
        motorService->motor->shutdown();
        delay(100);
    }

    // Motor driver in standby, and stays there during deep sleep
    for(gpio_num_t pin : motorDriverPins) {
        gpio_hold_dis(pin);
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
        gpio_hold_en(pin);
    }
    gpio_deep_sleep_hold_en();

    // LEDs off: as inputs nothing can drive them anymore (HomeSpan may still be blinking the red one)
    pinMode(O_HS_LED, INPUT);
    pinMode(O_MOTOR_LED, INPUT);

    // Wake up when the charger is plugged in, or after a while to check the battery again
    esp_sleep_enable_ext0_wakeup((gpio_num_t)I_VCHARG, HIGH);
    esp_sleep_enable_timer_wakeup((uint64_t)LOW_BATT_RECHECK_S * 1000000ULL);

    // WiFi and Bluetooth are powered down by deep sleep
    esp_deep_sleep_start();
}

/**
 * @brief Check the battery at boot, before anything is started (HomeSpan and its battery service are not running yet).
 * Goes back to deep sleep if the battery is too low and the charger is not plugged in.
 * 
 */
void checkBatteryAtBoot(void) {
    pinMode(I_VCHARG, INPUT);
    if(digitalRead(I_VCHARG) == HIGH) return;       // charging: stay awake

    uint32_t sum = 0;
    for(int i = 0; i < 16; i++) {
        sum += analogRead(A_VBATT_ADC);
        delay(5);
    }
    const int reading = sum / 16;

    // Coming back from a low battery sleep: ask for a bit more than the minimum, not to go on and off
    const bool fromSleep = esp_sleep_get_wakeup_cause() != ESP_SLEEP_WAKEUP_UNDEFINED;
    const int threshold = fromSleep ? VBATT_ANALOG_WAKE : VBATT_ANALOG_MIN;

    if(reading < threshold) {
        enterLowBatterySleep(reading);
    }
}

/**
 * @brief Check the battery while running. Called every second from loop().
 * The motor makes the voltage drop, so the battery is only judged when the motor is idle,
 * and it has to stay low for LOW_BATT_SLEEP_DELAY_MS.
 * 
 */
void checkBatteryWhileRunning(void) {
    static uint32_t lowSince = 0;
    static bool isLow = false;

    const bool low = batteryService->Battery->isCritical() && !motorService->motor->isBusy();
    const uint32_t now = millis();

    if(!low) {
        isLow = false;
        return;
    }
    if(!isLow) {
        isLow = true;
        lowSince = now;
        LOG1("BATTERY: low, deep sleep in %d s if it stays low\n", LOW_BATT_SLEEP_DELAY_MS / 1000);
        return;
    }
    if(now - lowSince >= LOW_BATT_SLEEP_DELAY_MS) {
        enterLowBatterySleep(batteryService->Battery->getReading());
    }
}

void turn_OFF_BLE() {
    LOG1("BLE OFF\n");
    btStop();
}

void setup() {
    // put your setup code here, to run once:
    Serial.begin(115200);
    delay(500);

    releaseSleepPinHolds();
    if(LOW_BATT_SLEEP_ENABLED) {
        checkBatteryAtBoot();
    }

    // turn_OFF_BLE();
    initHomeKit();
}

void loop() {
    // HomeSpan runs in its own task (autoPoll), the motor too. Only the battery is watched from here.
    if(LOW_BATT_SLEEP_ENABLED) {
        checkBatteryWhileRunning();
    }
    delay(1000);
}