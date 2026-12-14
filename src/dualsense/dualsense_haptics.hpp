/**
 * @file dualsense_haptics.hpp
 * @author nullptr Studios
 * @date 28 Nov 2026
 */

#pragma once

#include "audio_sink.hpp"
#include "device_manager.hpp"
#include "settings.hpp"

#include <input/haptics.hpp>

#include <memory>
#include <unordered_map>

namespace dualsense {

class AudioHaptics {
public:
	AudioHaptics(DeviceManager& manager, const Settings& settings);
	~AudioHaptics();

	AudioHaptics(const AudioHaptics&) = delete;
	auto operator=(const AudioHaptics&) -> AudioHaptics& = delete;

	[[nodiscard]]
	static auto current() noexcept -> AudioHaptics*;

	auto play(std::span<const f32> samples, u32 sample_rate, f32 gain, f32 pan, i32 tag) -> bool;

	void stop(i32 tag);

	void tick();

	[[nodiscard]]
	auto mixer() noexcept -> HapticMixer& {
		return m_mixer;
	}

private:
	DeviceManager& m_manager;
	const Settings& m_settings;
	HapticMixer m_mixer;
	std::unique_ptr<IAudioSink> m_sink;
	bool m_warned_bluetooth = false;
	bool m_warned_sink = false;
};

class DualSenseRumble final : public input::IHapticBackend {
public:
	explicit DualSenseRumble(DeviceManager& manager) : m_manager(manager) { }

	[[nodiscard]]
	auto name() const -> std::string_view override;

	[[nodiscard]]
	auto activeDevice() const -> i32 override;

	void rumble(i32 device, f32 low, f32 high, u32 duration_ms) override;

private:
	DeviceManager& m_manager;
};

class AdaptiveTriggerMode final : public input::IHapticMode {
public:
	explicit AdaptiveTriggerMode(DeviceManager& manager) : m_manager(manager) { }

	[[nodiscard]]
	auto name() const -> std::string_view override;

	void play(const input::HapticRequest& request) override;
	void stop(const input::HapticTarget& target) override;

private:
	DeviceManager& m_manager;
	std::unordered_map<i32, u8> m_sides;
};

class AudioHapticMode final : public input::IHapticMode {
public:
	explicit AudioHapticMode(DeviceManager& manager) : m_manager(manager) { }

	[[nodiscard]]
	auto name() const -> std::string_view override;

	void play(const input::HapticRequest& request) override;
	void stop(const input::HapticTarget& target) override;

private:
	DeviceManager& m_manager;
};

struct TriggerSpec {
	Side side = Side::right;
	TriggerEffect effect;
};

[[nodiscard]]
auto readTriggerSpec(const assets::DataValue& root, f32 strength) -> TriggerSpec;

struct AudioSpec {
	SynthParams synth;
	f32 pan = 0.0F;
};

[[nodiscard]]
auto readAudioSpec(const assets::DataValue& root, f32 duration_seconds) -> AudioSpec;

}
