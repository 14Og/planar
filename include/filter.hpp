#ifndef INCLUDE_FILTER_HPP_
#define INCLUDE_FILTER_HPP_

namespace Joystick {

struct RawPosition {
	int x{0};
	int y{0};
	RawPosition(int aX, int aY) : x{aX}, y{aY}
	{
	}
	RawPosition() = default;
};

struct SlidingWindow {
	static constexpr int kMemory{10};
	SlidingWindow() = delete;

	static RawPosition filter(const RawPosition &aNewValue)
	{
		xSum += aNewValue.x;
		ySum += aNewValue.y;
		if (++counter >= kMemory)
			counter = 0;
		xSum -= values[counter].x;
		ySum -= values[counter].y;

		values[counter] = aNewValue;

		return {static_cast<int>(xSum / kMemory), static_cast<int>(ySum / kMemory)};
	}

private:
	static inline RawPosition values[kMemory];
	static inline int64_t xSum{0};
	static inline int64_t ySum{0};
	static inline uint8_t counter{0};
};
} // namespace Joystick

#endif /* INCLUDE_FILTER_HPP_ */
