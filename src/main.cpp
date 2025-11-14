#include "defines.hpp"
#include "planar.hpp"
#include "joystick.hpp"

Planar::Robot robot{Defines::kServoPin1, Defines::kServoPin2};
Joystick::Joystick joystick{Defines::kJpinX, Defines::kJpinY};

void setup()
{
	Serial.begin(9600);
	robot.init();
	robot.moveJoints(90, 90);
	joystick.init();
}

void loop()
{
	auto raw = joystick.getRaw();
	robot.moveRaw(raw.x, raw.y);
	delay(10);
}
