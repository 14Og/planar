#ifndef INCLUDE_JOYSTICK_HPP_
#define INCLUDE_JOYSTICK_HPP_

#include <Arduino.h>

#include "filter.hpp"

namespace Joystick {

class Joystick {
public:
    Joystick(int aPinX, int aPinY): pinX{aPinX}, pinY{aPinY}
    {

    }

    void init()
    {
        pinMode(pinX, INPUT);
        pinMode(pinY, INPUT);
    }

    RawPosition getRaw()
    {
        RawPosition pos{analogRead(pinX), 1023 - analogRead(pinY)};
        Serial.print(pos.x);
        Serial.print(" ");
        Serial.print(pos.y);
        return SlidingWindow::filter(pos);
    }

private:
   int pinX;
   int pinY; 
};


}; // namespace Joystick

#endif /* INCLUDE_JOYSTICK_HPP_ */
