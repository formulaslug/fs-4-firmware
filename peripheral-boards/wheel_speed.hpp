#pragma once

#include "mbed.h"

class WheelSpeed {
public:
    /**
     * @brief constructor for wheel speed sensor
     * Part#: ATS668LSM (This has been changed but the output is still a square wave)
     * Datasheet: https://www.allegromicro.com/-/media/files/datasheets/ats668-datasheet.pdf
     * The sensor outputs a square wave which is then read by a GPIO pin
     * Uses a timer and interrupt that triggers on rising edge to computes period -> frequency -> rpm
     *
     * @param input_pin pin the sensor is connected to on the mcu
     * @param teeth_per_rev number of teeth on the gear being measured
     */
    WheelSpeed(PinName input_pin, uint8_t teeth_per_rev);

    void set_teeth_per_rev(uint8_t new_tpr);

    /**
     * @brief Calculates rpm by taking  (# of teeth passed) / period
     */
    float update();

private:
    /**
     * @brief Increments teeth_passed on each tooth/rising edge of the square wave
     */
    void onRiseISR();

    InterruptIn sensor;

    uint8_t teeth_per_rev;
    uint32_t start_us;
    volatile uint8_t teeth_passed; // Sampled at 100hz, doubt that there would be more than 256 teeth passed in 0.1 seconds
    float rpm;
    // 32-bit microsecond timestamps from us_ticker_read() (wraps ~71 min; unsigned math is wrap-safe).
    // Using the raw us_ticker keeps the rising-edge ISR cheap: Timer::elapsed_time() takes nested
    // critical sections + a 64-bit ticker read, which is far too heavy to call on every tooth.
    volatile uint32_t time_last_cycle;
    volatile uint32_t time_recent_tooth;
    volatile bool do_timer_wheelspeed;
};
