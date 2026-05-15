#ifndef _MOTIONBIT_H
#define _MOTIONBIT_H

// include files
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_NeoPixel.h>

// public constants
// Mapping from schematic:
// M1 = PCA9685 LED6 / LED7
// M2 = PCA9685 LED4 / LED5
// M3 = PCA9685 LED2 / LED3
// M4 = PCA9685 LED0 / LED1
enum motionbit_motor_ch_t
{
    M1 = 6,
    M2 = 4,
    M3 = 2,
    M4 = 0,
    ALL_CH = 1000,
};

enum motionbit_motor_dir_t
{
    ROTATE_F = 0,
    ROTATE_B = 1
};

enum motionbit_neopixel_ch_t
{
    LED_0 = 0,
    LED_1 = 1,
    ALL_LED = 10
};

// class definition
class MotionBitInterface
{
public:
    MotionBitInterface();
    ~MotionBitInterface();
    void begin(uint32_t pwm_freq);

    class PCA9685Interface
    {
    public:
        PCA9685Interface(MotionBitInterface &MotionBit);
        ~PCA9685Interface();

        void begin(uint32_t pwm_freq);
        void set_pwm(uint8_t ch, uint16_t Ton);
        void close_all(void);

    private:
        MotionBitInterface &MotionBitRef;
    };

    class MotorInterface
    {
    public:
        MotorInterface(MotionBitInterface &MotionBit);
        ~MotorInterface();

        void run(motionbit_motor_ch_t ch, motionbit_motor_dir_t dir, uint8_t speed);
        void brake(motionbit_motor_ch_t ch);

    private:
        MotionBitInterface &MotionBitRef;
    };

    class NeoPixelInterface
    {
    public:
        NeoPixelInterface(MotionBitInterface &MotionBit);
        ~NeoPixelInterface();

    private:
        MotionBitInterface &MotionBitRef;
        Adafruit_NeoPixel Pixels;
    };

    PCA9685Interface PCA9685;
    MotorInterface Motor;
    NeoPixelInterface NeoPixel;
};

// global variables
extern MotionBitInterface MotionBit;

#endif