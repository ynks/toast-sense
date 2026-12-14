#include "haptic_mixer.hpp"

#include <algorithm>
#include <cmath>

namespace dualsense {

namespace {

constexpr f32 k_two_pi = 6.28318530717959F;

auto noise(u32& state) -> f32 {
	state = state * 1664525U + 1013904223U;
	return static_cast<f32>(static_cast<i32>(state >> 8U) & 0xFFFF) / 32768.0F - 1.0F;
}

}

auto synthesize(const SynthParams& params) -> std::vector<f32> {
	const u32 rate = std::max<u32>(params.sample_rate, 1);
	const usize count = static_cast<usize>(std::max(params.duration, 0.0F) * static_cast<f32>(rate));
	std::vector<f32> out(count);
	if (count == 0) {
		return out;
	}

	const f32 amplitude = std::clamp(params.amplitude, 0.0F, 1.0F);
	const f32 attack = std::max(params.attack, 0.0F);
	const f32 release = std::max(params.release, 0.0F);
	const f32 total = static_cast<f32>(count) / static_cast<f32>(rate);

	f32 phase = 0.0F;    // in cycles
	u32 seed = 0x12345678U;
	for (usize i = 0; i < count; ++i) {
		const f32 time = static_cast<f32>(i) / static_cast<f32>(rate);
		const f32 progress = count > 1 ? static_cast<f32>(i) / static_cast<f32>(count - 1) : 0.0F;
		const f32 frequency = params.frequency + (params.frequency_end - params.frequency) * progress;

		f32 sample = 0.0F;
		switch (params.waveform) {
			case Waveform::sine: sample = std::sin(k_two_pi * phase); break;
			case Waveform::square: sample = phase < 0.5F ? 1.0F : -1.0F; break;
			case Waveform::triangle: sample = 4.0F * std::abs(phase - 0.5F) - 1.0F; break;
			case Waveform::saw: sample = 2.0F * phase - 1.0F; break;
			case Waveform::noise: sample = noise(seed); break;
		}

		f32 envelope = 1.0F;
		if (attack > 0.0F && time < attack) {
			envelope = time / attack;
		}
		if (release > 0.0F && total - time < release) {
			envelope = std::min(envelope, (total - time) / release);
		}
		out[i] = sample * amplitude * std::clamp(envelope, 0.0F, 1.0F);

		phase += std::max(frequency, 0.0F) / static_cast<f32>(rate);
		phase -= std::floor(phase);
	}
	return out;
}

auto resample(std::span<const f32> samples, u32 from_rate, u32 to_rate) -> std::vector<f32> {
	if (samples.empty() || from_rate == 0 || to_rate == 0) {
		return {};
	}
	if (from_rate == to_rate) {
		return {samples.begin(), samples.end()};
	}

	const f64 ratio = static_cast<f64>(from_rate) / static_cast<f64>(to_rate);
	const usize count = static_cast<usize>(std::floor(static_cast<f64>(samples.size()) / ratio));
	std::vector<f32> out(count);
	for (usize i = 0; i < count; ++i) {
		const f64 source = static_cast<f64>(i) * ratio;
		const usize a = std::min(static_cast<usize>(source), samples.size() - 1);
		const usize b = std::min(a + 1, samples.size() - 1);
		const f32 t = static_cast<f32>(source - static_cast<f64>(a));
		out[i] = samples[a] + (samples[b] - samples[a]) * t;
	}
	return out;
}

void HapticMixer::setSampleRate(u32 rate) {
	std::scoped_lock lock(m_mutex);
	m_rate = rate == 0 ? k_sample_rate : rate;
}

void HapticMixer::play(std::span<const f32> samples, u32 sample_rate, f32 gain, f32 pan, i32 tag) {
	u32 rate = 0;
	{
		std::scoped_lock lock(m_mutex);
		rate = m_rate;
	}

	Voice voice;
	voice.samples = resample(samples, sample_rate, rate);
	if (voice.samples.empty()) {
		return;
	}
	const f32 clamped_pan = std::clamp(pan, -1.0F, 1.0F);
	voice.left = gain * (clamped_pan > 0.0F ? 1.0F - clamped_pan : 1.0F);
	voice.right = gain * (clamped_pan < 0.0F ? 1.0F + clamped_pan : 1.0F);
	voice.tag = tag;

	std::scoped_lock lock(m_mutex);
	m_voices.push_back(std::move(voice));
}

void HapticMixer::stop(i32 tag) {
	std::scoped_lock lock(m_mutex);
	if (tag == 0) {
		m_voices.clear();
		return;
	}
	std::erase_if(m_voices, [tag](const Voice& voice) { return voice.tag == tag; });
}

auto HapticMixer::render(std::span<f32> interleaved, usize channels) -> bool {
	std::ranges::fill(interleaved, 0.0F);
	if (channels <= k_right_channel) {
		return false;
	}
	const usize frames = interleaved.size() / channels;

	std::scoped_lock lock(m_mutex);
	if (m_voices.empty()) {
		return false;
	}

	for (Voice& voice : m_voices) {
		const usize n = std::min(frames, voice.samples.size() - voice.position);
		for (usize i = 0; i < n; ++i) {
			const f32 sample = voice.samples[voice.position + i];
			interleaved[i * channels + k_left_channel] += sample * voice.left;
			interleaved[i * channels + k_right_channel] += sample * voice.right;
		}
		voice.position += n;
	}
	std::erase_if(m_voices, [](const Voice& voice) { return voice.position >= voice.samples.size(); });

	// voices add up so clamp to full scale
	for (usize i = 0; i < frames; ++i) {
		f32& left = interleaved[i * channels + k_left_channel];
		f32& right = interleaved[i * channels + k_right_channel];
		left = std::clamp(left, -1.0F, 1.0F);
		right = std::clamp(right, -1.0F, 1.0F);
	}
	return true;
}

auto HapticMixer::active() const -> bool {
	std::scoped_lock lock(m_mutex);
	return !m_voices.empty();
}

auto HapticMixer::voiceCount() const -> usize {
	std::scoped_lock lock(m_mutex);
	return m_voices.size();
}

}
