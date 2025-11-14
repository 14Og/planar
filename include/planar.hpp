#ifndef INCLUDE_PLANAR_HPP_
#define INCLUDE_PLANAR_HPP_

#include <Arduino.h>

#include "motor.hpp"

namespace Planar {

struct Position {
	float theta1{0};
	float theta2{0};
	bool valid{false};

	Position(float aTheta1, float aTheta2, bool aValid) : 
        theta1{aTheta1}, theta2{aTheta2}, valid{aValid}
	{
	}
	Position() = default;
};

class Robot {

	static constexpr auto kL1{29};
	static constexpr auto kL2{58};
	static constexpr auto kD{55};

public:
	static constexpr auto kXmin{-10};
	static constexpr auto kXmax{55};
	static constexpr auto kYmin{30};
	static constexpr auto kYmax{70};

public:
	Robot(int aServoPin1, int aServoPin2) : motor1{aServoPin1}, motor2{aServoPin2}
	{
	}

	void init()
	{
		motor1.init();
		motor2.init();
	}

	~Robot() = default;

	void moveRaw(int aJx, int aJy)
	{

		auto x          = map(aJx, 0, 1023, kXmin, kXmax);
		auto y          = map(aJy, 0, 1023, kYmin, kYmax);
		moveToPoint(x, y);
	}

	void moveToPoint(int aX, int aY)
	{
		auto solution = inverseKinematics(aX, aY);
        if (!solution.valid)
            return;
		moveJoints(solution.theta1, solution.theta2);
	}

	void moveJoints(uint8_t aTheta1, uint8_t aTheta2)
	{
        motor1.setAngle(aTheta1);
        motor2.setAngle(aTheta2);
	}

	Position getCurrentPosition()
	{
		auto pos1 = motor1.getAngle();
		auto pos2 = motor2.getAngle();
		return {static_cast<float>(pos1), static_cast<float>(pos2), true};
	}

private:
	Position inverseKinematics(int aX, int aY)
	{
		Serial.print("  ");
		Serial.print(aX);
		Serial.print(" ");
		Serial.print(aY);

		float theta1 = 0;
		float theta2 = 0;

		float a1     = -2.0 * kL1 * (aX + kD / 2.0);
		float b1     = -2.0 * aY * kL1;
		float c1     = (aX + kD / 2.0) * (aX + kD / 2.0) + aY * aY + kL1 * kL1 - kL2 * kL2;

		float d1     = b1 * b1 - c1 * c1 + a1 * a1;
		if (d1 < 0) {
            Serial.println();
            return {};
        }
        theta1 = 2 * atan2f(-b1 + sqrtf(d1), c1 - a1);
        theta1 *= 180.0 / M_PI;
        theta1 = constrain(theta1, 0, 180);

		float a2 = -2.0 * kL1 * (aX - kD / 2.0);
		float b2 = -2.0 * aY * kL1;
		float c2 = (aX - kD / 2.0) * (aX - kD / 2.0) + aY * aY + kL1 * kL1 - kL2 * kL2;

		float d2 = b2 * b2 - c2 * c2 + a2 * a2;
		if (d2 < 0) {
            Serial.println();
            return {};
        }

        theta2 = 2 * atan2f(-b2 - sqrtf(d2), c2 - a2);
        theta2 *= 180.0 / M_PI;
        theta2 = constrain(theta2, 0, 180);

		Serial.print("  ");
		Serial.print(theta1);
		Serial.print(" ");
		Serial.println(theta2);

		return {theta1, theta2, true};
	}

public:
	Motor::Wrapper motor1;
	Motor::Wrapper motor2;
};
} // namespace Planar

#endif /* INCLUDE_PLANAR_HPP_ */
