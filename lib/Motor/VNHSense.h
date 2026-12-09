#pragma once

#include <Arduino.h>

#define VNHSENSE_SAMPLE_MS      20      // Analog motor current read period
#define VNHSENSE_STALL_SAMPLES  10      // Consecutive readings above the limit to declare a stall (10 x 20ms = 200ms)
#define VNHSENSE_FLAT_SAMPLES   25      // Readings looked at to tell if the current is flat (25 x 20ms = 500ms)
#define VNHSENSE_FLAT_MIN       300     // Below this the motor draws (almost) nothing: not a stall

/**
 * Stall detection based on the VNH MultiSense current output.
 *
 * Two ways to see that the motor is blocked (measured on the table):
 * - over current: the reading is above maxReading. Only works at high PWM: the current of a
 *   blocked motor follows the PWM, at 50% it is the same as when the table moves.
 * - flat current: while the motor turns the reading moves all the time (+/-50 to 150),
 *   once blocked it does not move anymore (+/-10). Works at any PWM, as long as the PWM is steady.
 *
 * No background task: sample() is called from the motor task while the motor runs.
 */
class VNHSENSE {
    int             vnhsensePin;            // pin to use for an analog read of the motor current
    int             analogReading;          // last analog reading
    int             overCount;              // consecutive readings above maxReading
    uint32_t        tStart;                 // when the motor started
    uint32_t        blankMs;                // readings are ignored that long after start
    uint32_t        tLastSample;

    int             window[VNHSENSE_FLAT_SAMPLES];  // last readings at steady PWM
    int             windowCount;
    int             windowNext;

    public:
    volatile int    maxReading;             // over current limit
    volatile int    flatRange;              // the current is flat if it stays within this range (0: flat detection off)

    VNHSENSE(int vnhsensePin, int maxReading, int flatRange){
        this->vnhsensePin = vnhsensePin;
        this->maxReading = maxReading;
        this->flatRange = flatRange;
        analogReading = 0;
        overCount = 0;
        tStart = 0;
        blankMs = 0;
        tLastSample = 0;
        windowCount = 0;
        windowNext = 0;
    }

    /**
     * @brief call when the motor starts
     *
     * @param blankMs ignore the readings that long, while the motor gets the table moving
     */
    void reset(uint32_t now, uint32_t blankMs) {
        this->blankMs = blankMs;
        analogReading = 0;
        overCount = 0;
        tStart = now;
        tLastSample = now;
        restartWindow();
    }

    /**
     * @brief call each time the PWM changes: the current follows the PWM, so it is not flat on its own
     */
    void restartWindow() {
        windowCount = 0;
        windowNext = 0;
    }

    /**
     * @brief read the motor current if a sample is due
     */
    void sample(uint32_t now) {
        if(now - tLastSample < VNHSENSE_SAMPLE_MS) return;
        tLastSample = now;

        analogReading = analogRead(vnhsensePin);

        if(now - tStart < blankMs) {
            overCount = 0;
            return;
        }
        overCount = (analogReading > maxReading) ? overCount + 1 : 0;

        window[windowNext] = analogReading;
        windowNext = (windowNext + 1) % VNHSENSE_FLAT_SAMPLES;
        if(windowCount < VNHSENSE_FLAT_SAMPLES) windowCount++;
    }

    /**
     * @brief difference between the highest and the lowest of the last readings
     *
     * @return int -1 if there are not enough readings yet (start, or the PWM just changed)
     */
    int range() {
        if(windowCount < VNHSENSE_FLAT_SAMPLES) return(-1);
        int lo = window[0];
        int hi = window[0];
        for(int i = 1; i < VNHSENSE_FLAT_SAMPLES; i++) {
            if(window[i] < lo) lo = window[i];
            if(window[i] > hi) hi = window[i];
        }
        return(hi - lo);
    }

    boolean isOverCurrent() {
        return(overCount >= VNHSENSE_STALL_SAMPLES);
    }

    boolean isFlat() {
        const int r = range();
        return(flatRange > 0 && r >= 0 && r <= flatRange && analogReading > VNHSENSE_FLAT_MIN);
    }

    boolean isStall() {
        return(isOverCurrent() || isFlat());
    }

    int reading() {
        return(analogReading);
    }
};
