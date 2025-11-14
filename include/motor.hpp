#ifndef INCLUDE_SERVO_HPP_
#define INCLUDE_SERVO_HPP_

#include <Servo.h>

namespace Motor {

class Wrapper {

public:
    Wrapper(int aPinNum): pinNum{aPinNum}, motor{}
    {
    }

    ~Wrapper() = default;

    void init()
    {
        motor.attach(pinNum);
    }

    void setAngle(int aAngle)
    {
        if (aAngle > 180 || aAngle == angle)
            return;
        angle = aAngle;
        motor.write(angle);
    }

    int getAngle()
    {
        return angle;
    }

private:
    int angle{0};
    int pinNum;
    Servo motor; 
};
}; // namespace Servo


#endif /* INCLUDE_SERVO_HPP_ */
