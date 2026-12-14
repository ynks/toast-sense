/**
 * @file haptic_mixer.hpp
 * @author nullptr Studios
 * @date 28 Nov 2026
 */

#pragma once

#include <toast/types.hpp>

#include <mutex>
#include <span>
#include <vector>

namespace dualsense {

enum class Waveform : u8 {
	sine,
	square,
	triangle,
	saw,
	noise,
};

struct SynthParams {
	Waveform waveform = Waveform::sine;
	f32 frequency = 120.0F;
	f32 frequency_end = 120.0F;
	f32 amplitude = 1.0F;
	f32 attack = 0.005F;
	f32 release = 0.02F;
	f32 duration = 0.2F;
	u32 sample_rate = 48000;
};

[[nodiscard]]
auto synthesize(const SynthParams& params) -> std::vector<f32>;

[[nodiscard]]
auto resample(std::span<const f32> samples, u32 from_rate, u32 to_rate) -> std::vector<f32>;

class HapticMixer {
public:
	static constexpr u32 k_sample_rate = 48000;
	static constexpr usize k_left_channel = 2;
	static constexpr usize k_right_channel = 3;

	void setSampleRate(u32 rate);

	void play(std::span<const f32> samples, u32 sample_rate, f32 gain, f32 pan, i32 tag);

	void stop(i32 tag);

	auto render(std::span<f32> interleaved, usize channels) -> bool;

	[[nodiscard]]
	auto active() const -> bool;

	[[nodiscard]]
	auto voiceCount() const -> usize;

private:
	struct Voice {
		std::vector<f32> samples;
		usize position = 0;
		f32 left = 1.0F;
		f32 right = 1.0F;
		i32 tag = 0;
	};

	mutable std::mutex m_mutex;
	std::vector<Voice> m_voices;
	u32 m_rate = k_sample_rate;
};

}
