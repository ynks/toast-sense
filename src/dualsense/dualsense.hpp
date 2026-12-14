/**
 * @file dualsense.hpp
 * @author nullptr Studios
 * @date 28 Nov 2026
 */

#pragma once

#include <toast/types.hpp>

#include <span>

namespace dualsense {

enum class Side : u8 {
	left,
	right,
	both,
};

enum class TriggerMode : u8 {
	off,
	feedback,
	slope,
	weapon,
	vibration,
	bow,
	galloping,
	machine,
};

struct [[ToastStruct]] TriggerEffect {
	TriggerMode mode = TriggerMode::off;
	i32 start = 0;
	i32 stop = 0;
	i32 strength = 0;
	i32 strength2 = 0;
	i32 frequency = 0;
	i32 period = 0;
};

[[nodiscard]]
DUALSENSE_API auto isConnected() -> bool;

[[nodiscard]]
DUALSENSE_API auto deviceCount() -> i32;

DUALSENSE_API void setLightbar(f32 r, f32 g, f32 b, i32 device = 0);

DUALSENSE_API void setPlayerLeds(u32 mask, i32 device = 0);

DUALSENSE_API void setMuteLed(i32 mode, i32 device = 0);

DUALSENSE_API void setTriggerEffect(Side side, const TriggerEffect& effect, i32 device = 0);

DUALSENSE_API void clearTriggerEffects(i32 device = 0);

[[nodiscard]]
DUALSENSE_API auto battery(i32 device = 1) -> f32;

DUALSENSE_API auto playHapticSamples(std::span<const f32> samples, u32 sample_rate, f32 gain = 1.0F) -> bool;

}
