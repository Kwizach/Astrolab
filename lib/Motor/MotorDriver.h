#pragma once

#include <atomic>
#include "HomeSpan.h"      // also provides LedPin (PWM)

#include "VNHSense.h"

// PWM frequency: 20kHz, above what can be heard. At 5kHz the motor whistles whenever it is not at 100%.
// (20kHz is the maximum of the VNH driver)
#define MOTOR_PWM_FREQ          20000
#define MOTOR_MIN_SPEED         20      // lowest PWM accepted as manual speed
#define MOTOR_TASK_PERIOD_MS    5       // motor task period
#define MOTOR_START_DELAY_MS    20      // delay between direction pins and PWM when leaving standby
#define MOTOR_RESTART_PAUSE_MS  500     // minimum rest between two moves (protects against instant reversal)
#define MOTOR_FULL_TIMEOUT_MS   30000   // max run time of a full open/close if no stall is detected
#define MOTOR_STATUS_LOG_MS     500     // log period while the motor runs
#define MOTOR_START_LOG_MS      200     // log period during the first MOTOR_START_LOG_FOR_MS, to see the start-up current
#define MOTOR_START_LOG_FOR_MS  60000   // TEMPORARY: whole move, while the stall detection is being tuned
// Stall detection is ignored that long after start, while the motor gets the table moving
#define STALL_BLANK_MS          1000
#define BUTTON_DEBOUNCE_MS      50
#define POSITION_TOLERANCE      3       // HomeKit moves shorter than this (in %) are ignored

// The time formulas (timeToOpen100 / timeToClose100) come from Time_vs_PWM.xlsx (2024: 9s to open or close at PWM 100).
// Measured again at PWM 100, after working on the friction: 9.4s to open, 8.8s to close.
// The factors are slightly lower than those times give (1.01 and 0.97):
// it is better to slow down a bit early than to reach the end stop fast.
// The travel time depends a lot on the friction of the mechanism: before it was cleaned up it was
// 14.2s to open and about 12.3s to close. Measure again (manual run, time of the "stall detected" line)
// and adjust these factors if the table gets slower.
#define TRAVEL_TIME_FACTOR_OPEN     1.00
#define TRAVEL_TIME_FACTOR_CLOSE    0.95

// Speed profile of a full open/close requested by HomeKit
// Smooth start: accelerate from RAMP_START_PWM to RAMP_MAX_PWM in RAMP_UP_MS.
// Smooth arrival: slow down to RAMP_END_PWM over the last RAMP_DOWN_DISTANCE % of the travel
// and keep that speed until the end stop.
#define RAMP_START_PWM          35      // closing
#define RAMP_START_PWM_OPEN     40      // opening needs more power to get going
#define RAMP_MAX_PWM            100
#define RAMP_END_PWM            50      // closing
#define RAMP_END_PWM_OPEN       37      // opening
#define RAMP_UP_MS              6000
#define RAMP_DOWN_DISTANCE      40
// Opening from the closed position: the slow down is not based on the estimated position (it came too early)
// but on the time: full speed until RAMP_OPEN_DOWN_AT_MS, then down to RAMP_END_PWM_OPEN in RAMP_OPEN_DOWN_MS.
// Measured with a start at 45 and the slow down at 9500: end stop reached after 12.1s, still at PWM 74.
// Opening from a position already more than RAMP_OPEN_TIMED_BELOW % open still uses the estimated position.
#define RAMP_OPEN_DOWN_AT_MS    8400
#define RAMP_OPEN_DOWN_MS       5000
#define RAMP_OPEN_TIMED_BELOW   5

enum MotorState { NotRunning=0, HomeKitOpen, HomeKitClose, ManualOpen, ManualClose };
static const char* const motorStateEnum[] = {"NotRunning", "HomeKitOpen", "HomeKitClose", "ManualOpen", "ManualClose" };

/**
 * Debounced digital input (active HIGH)
 */
struct DebouncedInput {
    int         pin = -1;
    bool        state = false;
    bool        raw = false;
    uint32_t    tChange = 0;

    void begin(int pin) {
        this->pin = pin;
        pinMode(pin, INPUT);
    }

    bool read(uint32_t now) {
        const bool r = digitalRead(pin);
        if(r != raw) {
            raw = r;
            tChange = now;
        }
        else if(raw != state && now - tChange >= BUTTON_DEBOUNCE_MS) {
            state = raw;
        }
        return state;
    }
};

/**
 * Motor driver (VNH H-bridge) and table buttons.
 *
 * Everything that touches the motor runs in one dedicated task (motorTask), so the stall
 * detection, the timeout and the buttons keep working whatever HomeSpan is doing.
 * Other tasks only talk to it through requestTarget() / requestPosition() / setDefaultSpeed()
 * and read the result with takePositionChanged() / currentPos.
 */
class MOTOR_DRIVER {
    LedPin *            pwm;
    int                 inAPin;
    int                 inBPin;
    int                 pwmPin;
    int                 sel0Pin;
    int                 sel1Pin;
    int                 senseEnPin;
    int                 vnhSensePin;

    int                 motorLEDPin;
    DebouncedInput      openBtn;
    DebouncedInput      closeBtn;

    // --- State owned by the motor task ---
    bool                rampProfile = false;    // true: full open/close with ramp, false: constant defaultSpeed
    bool                hasTarget = false;      // true: stop when targetPos is reached
    int                 targetPos = 0;
    volatile bool       hasPending = false;     // a HomeKit move is waiting to start
    int                 pendingTarget = 0;
    bool                waitRelease = false;    // buttons must be released before a new manual move
    int                 currentPwm = 0;
    uint32_t            tStart = 0;
    float               startPos = 0;           // estimated position when the move started
    uint32_t            tLastTick = 0;
    uint32_t            tLastLog = 0;
    uint32_t            tStopped = 0;
    uint32_t            timeoutMs = 0;

    // --- Requests coming from other tasks ---
    std::atomic<int>    targetRequest{-1};
    std::atomic<int>    positionRequest{-1};
    std::atomic<bool>   positionChanged{true};  // true at boot so HomeKit gets re-synced
    std::atomic<bool>   disabled{false};        // set by shutdown(): motor stays in standby for good

    public:
    VNHSENSE *          vnhSense;

    volatile MotorState motorState;
    volatile float      currentPos;             // estimated position, 0 (closed) to 100 (open)
    volatile int        defaultSpeed;

    // Optional: return true to refuse starting the motor (e.g. battery too low)
    bool                (* volatile isLockedOut)() = nullptr;

    MOTOR_DRIVER(
        int inAPin,
        int inBPin,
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
        int defaultSpeed,
        int initialPos
    ){
        this->inAPin = inAPin;
        this->inBPin = inBPin;
        this->pwmPin = pwmPin;
        this->sel0Pin = sel0Pin;
        this->sel1Pin = sel1Pin;
        this->senseEnPin = senseEnPin;
        this->vnhSensePin = vnhSensePin;
        this->motorLEDPin = motorLEDPin;
        setDefaultSpeed(defaultSpeed);

        vnhSense = new VNHSENSE(vnhSensePin, vnhSenseStall, vnhSenseFlat);

        // Set pins in OUTPUT mode, PWM in PWM (HomeSpan LedPin)
        pinMode(inAPin, OUTPUT);
        pinMode(inBPin, OUTPUT);
        pwm = new LedPin(pwmPin, 0, MOTOR_PWM_FREQ);    // (pin, initial level, frequency)
        pinMode(sel0Pin, OUTPUT);
        pinMode(sel1Pin, OUTPUT);
        pinMode(senseEnPin, OUTPUT);
        // Set pins connected to the table board
        pinMode(motorLEDPin, OUTPUT);
        openBtn.begin(astroOpenPin);
        closeBtn.begin(astroClosePin);

        currentPos = constrain(initialPos, 0, 100);

        stdby();

        printStatus();

        // start the task that owns the motor and the buttons
        xTaskCreateUniversal(motorTask, "motorTask", 4096, this, 3, NULL, 1);
    }

    /**************************************************************************************************
     * Thread-safe API (can be called from any task)
     **************************************************************************************************/

    /**
     * @brief ask the motor task to move the table to a position (0-100)
     */
    void requestTarget(int pos) {
        targetRequest = constrain(pos, 0, 100);
    }

    /**
     * @brief ask the motor task to declare the table is at a position (0-100), without moving it
     */
    void requestPosition(int pos) {
        positionRequest = constrain(pos, 0, 100);
    }

    /**
     * @brief set PWM speed of manual and partial moves
     */
    void setDefaultSpeed(int speed) {
        defaultSpeed = constrain(speed, MOTOR_MIN_SPEED, 100);
    }

    /**
     * @brief stop the motor and never start it again (until reboot). Used before going to deep sleep.
     * Allow a few motor task periods for it to take effect.
     */
    void shutdown() {
        disabled = true;
    }

    /**
     * @brief true once each time the position has to be reported to HomeKit
     */
    bool takePositionChanged() {
        return positionChanged.exchange(false);
    }

    bool isRunning() {
        return motorState != NotRunning;
    }

    /**
     * @brief true if the motor runs or is about to
     */
    bool isBusy() {
        return isRunning() || hasPending || targetRequest.load() >= 0;
    }

    /**
     * @brief Time in ms to fully open the table at a given PWM (only valid for pwm >= 10)
     */
    float timeToOpen100(float pwmSpeed) {
        const float a = -0.00001862832878;
        const float b = 0.000002066422686;
        const float c = -1.06501888038;

        return TRAVEL_TIME_FACTOR_OPEN * pow((a + b * pwmSpeed), c);
    }

    /**
     * @brief Time in ms to fully close the table at a given PWM
     */
    float timeToClose100(float pwmSpeed) {
        const float a = 2335703.25649;
        const float b = -1.20734324;

        return TRAVEL_TIME_FACTOR_CLOSE * a * pow(pwmSpeed, b);
    }

    void printStatus() {
        LOG1("\n##### Status #######\n");
        LOG1("# State: %s\n", motorStateEnum[motorState]);
        LOG1("# currentPos: %d\n", (int)lround(currentPos));
        LOG1("# manualSpeed: %d\n", (int)defaultSpeed);
        LOG1("# vnhSense: %d\n", vnhSense->reading());
        LOG1("# stall limit: %d\n", (int)vnhSense->maxReading);
        LOG1("# flat range: %d\n", (int)vnhSense->flatRange);
        LOG1("####################\n\n");
    }

    /**************************************************************************************************
     * Private section: everything below runs in the motor task only
     **************************************************************************************************/
    private:

    bool isOpening() {
        return motorState == ManualOpen || motorState == HomeKitOpen;
    }

    /**
     * @brief set pins so the chip is in standby mode
     */
    void stdby() {
        pwm->set(0);
        currentPwm = 0;
        digitalWrite(inAPin, LOW);
        digitalWrite(inBPin, LOW);
        digitalWrite(sel0Pin, LOW);
        digitalWrite(sel1Pin, LOW);
        digitalWrite(senseEnPin, LOW);
        // Turn off green LED
        digitalWrite(motorLEDPin, LOW);
        tStopped = millis();
        motorState = NotRunning;
    }

    /**
     * @brief stop the motor and report the new position
     */
    void finish(const char* reason) {
        const MotorState was = motorState;
        stdby();
        positionChanged = true;
        LOG1("MOTOR: %s stopped (%s), currentPos: %d%%\n", motorStateEnum[was], reason, (int)lround(currentPos));
    }

    /**
     * @brief leave standby and get the table moving in the direction given by state
     */
    void begin(MotorState state) {
        motorState = state;
        const bool opening = isOpening();

        pwm->set(0);
        currentPwm = 0;
        digitalWrite(inAPin, opening ? LOW : HIGH);
        digitalWrite(inBPin, opening ? HIGH : LOW);
        // Current Monitoring on MultiSense: HSB when opening, HSA when closing
        digitalWrite(sel0Pin, opening ? LOW : HIGH);
        digitalWrite(sel1Pin, LOW);
        digitalWrite(senseEnPin, HIGH);
        // Turn on green LED
        digitalWrite(motorLEDPin, HIGH);
        // To power on the device from standby, toggle INA, SEL0 first
        // toggle PWM from 0 to 1 with a delay of 20ms
        // this avoids any overstress on the device in case of existing short-to-battery
        delay(MOTOR_START_DELAY_MS);

        if(rampProfile) {
            timeoutMs = MOTOR_FULL_TIMEOUT_MS;
        }
        else {
            const float timeTo100 = opening ? timeToOpen100(defaultSpeed) : timeToClose100(defaultSpeed);
            timeoutMs = 1.5 * timeTo100 + 2000;
        }

        const uint32_t now = millis();
        tStart = now;
        startPos = currentPos;
        tLastTick = now;
        tLastLog = now;
        vnhSense->reset(now, STALL_BLANK_MS);

        LOG1("MOTOR: %s started, currentPos: %d%%\n", motorStateEnum[state], (int)lround(currentPos));
    }

    bool lockedOut() {
        if(isLockedOut != nullptr && isLockedOut()) {
            LOG1("MOTOR: refusing to start, battery too low\n");
            return true;
        }
        return false;
    }

    /**
     * @brief Open / Close button is pushed, start the table at default speed
     */
    void startManual(bool open) {
        // Whatever happens, wait for the button to be released before trying again
        if(open ? currentPos >= 100 : currentPos <= 0) {
            LOG1("MOTOR: table already fully %s\n", open ? "open" : "closed");
            waitRelease = true;
            return;
        }
        if(lockedOut()) {
            waitRelease = true;
            return;
        }
        rampProfile = false;
        hasTarget = false;
        begin(open ? ManualOpen : ManualClose);
    }

    /**
     * @brief HomeKit asked for a new position
     */
    void startHomeKit(int target) {
        const int current = lround(currentPos);

        if(abs(current - target) < POSITION_TOLERANCE || lockedOut()) {
            positionChanged = true;         // tell HomeKit the table stays where it is
            return;
        }
        if(target == 100 || target == 0) {
            // full open/close: smooth ramp, runs until the end stop (stall)
            rampProfile = true;
            hasTarget = false;
        }
        else {
            rampProfile = false;
            hasTarget = true;
            targetPos = target;
        }
        begin(target > current ? HomeKitOpen : HomeKitClose);
    }

    /**
     * @brief PWM of a full open/close: accelerate, full speed, then slow down when getting close to the end
     */
    int rampPwm(uint32_t elapsed) {
        const bool opening = isOpening();
        const int startPwm = opening ? RAMP_START_PWM_OPEN : RAMP_START_PWM;
        const int endPwm = opening ? RAMP_END_PWM_OPEN : RAMP_END_PWM;

        int up = RAMP_MAX_PWM;
        if(elapsed < RAMP_UP_MS) {
            up = startPwm + (int)((RAMP_MAX_PWM - startPwm) * elapsed / RAMP_UP_MS);
        }

        int down = RAMP_MAX_PWM;
        if(opening && startPos < RAMP_OPEN_TIMED_BELOW) {
            // opening from closed: slow down at a given time
            if(elapsed >= RAMP_OPEN_DOWN_AT_MS + RAMP_OPEN_DOWN_MS) {
                down = endPwm;
            }
            else if(elapsed > RAMP_OPEN_DOWN_AT_MS) {
                down = RAMP_MAX_PWM - (int)((RAMP_MAX_PWM - endPwm) * (elapsed - RAMP_OPEN_DOWN_AT_MS) / RAMP_OPEN_DOWN_MS);
            }
        }
        else {
            // slow down on the distance left according to the estimated position
            const float remaining = opening ? 100 - currentPos : currentPos;
            if(remaining < RAMP_DOWN_DISTANCE) {
                down = endPwm + (int)((RAMP_MAX_PWM - endPwm) * remaining / RAMP_DOWN_DISTANCE);
            }
        }

        return min(up, down);
    }

    /**
     * @brief motor is running: buttons, position estimate, speed, stall, target and timeout
     */
    void runStep(uint32_t now, bool open, bool close) {
        if(motorState == ManualOpen || motorState == ManualClose) {
            const bool held = (motorState == ManualOpen) ? open : close;
            if(!held) {
                finish("button released");
                return;
            }
        }
        else if(open || close) {
            // any button stops a HomeKit move
            waitRelease = true;
            finish("stopped by button");
            return;
        }

        const bool opening = isOpening();

        // Update the estimated position with the speed used since last step
        const uint32_t dt = now - tLastTick;
        tLastTick = now;
        if(dt > 0 && currentPwm >= 10) {
            const float timeTo100 = opening ? timeToOpen100(currentPwm) : timeToClose100(currentPwm);
            const float pos = currentPos + (opening ? 100.0 : -100.0) * dt / timeTo100;
            currentPos = constrain(pos, 0.0f, 100.0f);
        }

        const uint32_t elapsed = now - tStart;
        const int newPwm = rampProfile ? rampPwm(elapsed) : (int)defaultSpeed;
        if(newPwm != currentPwm) {
            pwm->set(newPwm);
            currentPwm = newPwm;
            vnhSense->restartWindow();      // the current follows the PWM: wait for it to be steady again
        }

        vnhSense->sample(now);
        if(vnhSense->isStall()) {
            // end stop reached
            currentPos = opening ? 100 : 0;
            waitRelease = true;
            LOG1("MOTOR: stall detected after %u ms (%s, pwm: %d, vnhSense: %d, range: %d)\n", (unsigned int)elapsed,
                 vnhSense->isOverCurrent() ? "over current" : "flat current", currentPwm, vnhSense->reading(), vnhSense->range());
            finish("stall");
            return;
        }
        if(hasTarget && (opening ? currentPos >= targetPos : currentPos <= targetPos)) {
            currentPos = targetPos;
            finish("target reached");
            return;
        }
        if(elapsed > timeoutMs) {
            waitRelease = true;
            LOG1("/!\\ MOTOR: no stall detected after %u ms\n", (unsigned int)elapsed);
            finish("TIMEOUT");
            return;
        }

        if(now - tLastLog >= (elapsed < MOTOR_START_LOG_FOR_MS ? MOTOR_START_LOG_MS : MOTOR_STATUS_LOG_MS)) {
            tLastLog = now;
            LOG1("MOTOR: t: %u\tpwm: %d\tpos: %d%%\tvnhSense: %d\trange: %d\n", (unsigned int)elapsed, currentPwm, (int)lround(currentPos), vnhSense->reading(), vnhSense->range());
        }
    }

    /**
     * @brief one iteration of the motor task
     */
    void step() {
        if(disabled) {
            if(isRunning()) finish("shutdown");
            return;                             // the pins are not touched anymore
        }

        const uint32_t now = millis();
        const bool open = openBtn.read(now);
        const bool close = closeBtn.read(now);
        const bool any = open || close;

        if(!any) waitRelease = false;

        // Position forced from the serial console
        int request = positionRequest.exchange(-1);
        if(request >= 0) {
            if(isRunning()) finish("position forced");
            hasPending = false;
            currentPos = request;
            positionChanged = true;
            LOG1("MOTOR: currentPos set to %d%%\n", request);
        }

        // New target from HomeKit
        request = targetRequest.exchange(-1);
        if(request >= 0) {
            if(any) {
                // the buttons on the table always win
                LOG1("MOTOR: HomeKit request ignored, buttons in use\n");
                positionChanged = true;
            }
            else {
                if(isRunning()) finish("new HomeKit target");
                pendingTarget = request;
                hasPending = true;
            }
        }

        if(isRunning()) {
            runStep(now, open, close);
            return;
        }

        // let the motor rest between two moves
        if(now - tStopped < MOTOR_RESTART_PAUSE_MS) return;

        if(any) {
            if(hasPending) {
                hasPending = false;
                positionChanged = true;
            }
            if(!waitRelease) startManual(open);
            return;
        }

        if(hasPending) {
            startHomeKit(pendingTarget);
            hasPending = false;
        }
    }

    static void motorTask(void *args){
        MOTOR_DRIVER * m = (MOTOR_DRIVER*)args;

        for(;;){
            m->step();
            delay(MOTOR_TASK_PERIOD_MS);
        }
    }
};
