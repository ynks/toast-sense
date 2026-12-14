#include "dualsense_haptics.hpp"

#include <toast/log.hpp>

#include <algorithm>
#include <cmath>

namespace dualsense {

namespace {

AudioHaptics* g_audio = nullptr;

auto number(const assets::DataValue& root, std::string_view key, f64 fallback) -> f64 {
	if (!root.isObject() || !root.contains(key)) {
		return fallback;
	}
	const assets::DataValue& value = root[key];
	switch (value.type()) {
		case assets::DataType::int_t: return static_cast<f64>(value.as<i64>());
		case assets::DataType::float_t: return value.as<f64>();
		case assets::DataType::bool_t: return value.as<bool>() ? 1.0 : 0.0;
		default: return fallback;
	}
}

auto text(const assets::DataValue& root, std::string_view key, std::string_view fallback) -> std::string {
	if (!root.isObject() || !root.contains(key)) {
		return std::string(fallback);
	}
	const assets::DataValue& value = root[key];
	if (value.type() != assets::DataType::string_t) {
		return std::string(fallback);
	}
	return value.as<std::string>();
}

auto has(const assets::DataValue& root, std::string_view key) -> bool {
	return root.isObject() && root.contains(key);
}

auto roundedInt(f64 value) -> i32 {
	return static_cast<i32>(std::lround(value));
}

auto parseMode(const std::string& name) -> TriggerMode {
	if (name == "off") {
		return TriggerMode::off;
	}
	if (name == "slope") {
		return TriggerMode::slope;
	}
	if (name == "weapon") {
		return TriggerMode::weapon;
	}
	if (name == "vibration") {
		return TriggerMode::vibration;
	}
	if (name == "bow") {
		return TriggerMode::bow;
	}
	if (name == "galloping") {
		return TriggerMode::galloping;
	}
	if (name == "machine") {
		return TriggerMode::machine;
	}
	if (name != "feedback") {
		TOAST_WARN("Dualsense", "unknown trigger effect \"{}\", using feedback", name);
	}
	return TriggerMode::feedback;
}

auto parseWaveform(const std::string& name) -> Waveform {
	if (name == "square") {
		return Waveform::square;
	}
	if (name == "triangle") {
		return Waveform::triangle;
	}
	if (name == "saw") {
		return Waveform::saw;
	}
	if (name == "noise") {
		return Waveform::noise;
	}
	return Waveform::sine;
}

auto deviceOf(const input::HapticTarget& target) -> i32 {
	return target.backend == "dualsense" ? target.device : 0;
}

}

// AudioHaptics

AudioHaptics::AudioHaptics(DeviceManager& manager, const Settings& settings)
    : m_manager(manager), m_settings(settings), m_sink(makeAudioSink(m_mixer)) {
	g_audio = this;
}

AudioHaptics::~AudioHaptics() {
	if (m_sink) {
		m_sink->close();
	}
	if (g_audio == this) {
		g_audio = nullptr;
	}
}

auto AudioHaptics::current() noexcept -> AudioHaptics* {
	return g_audio;
}

auto AudioHaptics::play(std::span<const f32> samples, u32 sample_rate, f32 gain, f32 pan, i32 tag) -> bool {
	if (!m_manager.hasUsbPad()) {
		if (m_manager.count() > 0 && !m_warned_bluetooth) {
			TOAST_WARN("Dualsense", "audio haptics need the controller on the USB cable, a Bluetooth one does not play them");
			m_warned_bluetooth = true;
		}
		return false;
	}

	if (!m_sink->isOpen()) {
		std::string reason;
		if (!m_sink->open(reason)) {
			if (!m_warned_sink) {
				TOAST_WARN("Dualsense", "audio haptics unavailable: {}", reason);
				m_warned_sink = true;
			}
			return false;
		}
		m_warned_sink = false;
	}

	m_mixer.play(samples, sample_rate, gain * m_settings.audio_haptics_gain, pan, tag);
	return true;
}

void AudioHaptics::stop(i32 tag) {
	m_mixer.stop(tag);
}

void AudioHaptics::tick() {
	if (m_sink->isOpen() && !m_manager.hasUsbPad()) {
		m_mixer.stop(0);
		m_sink->close();
	}
}

// the backend

auto DualSenseRumble::name() const -> std::string_view {
	return "dualsense";
}

auto DualSenseRumble::activeDevice() const -> i32 {
	const Pad* pad = m_manager.active();
	return pad != nullptr ? pad->id() : 0;
}

void DualSenseRumble::rumble(i32 device, f32 low, f32 high, u32 duration_ms) {
	// left is the low frequency motor and right the high one
	m_manager.rumble(device, low, high, duration_ms, Clock::now());
}

// adaptive_trigger

auto readTriggerSpec(const assets::DataValue& root, f32 strength) -> TriggerSpec {
	TriggerSpec spec;

	const std::string side = text(root, "trigger", "right");
	spec.side = side == "left" ? Side::left : side == "both" ? Side::both : Side::right;

	TriggerEffect& e = spec.effect;
	e.mode = parseMode(text(root, "effect", "feedback"));
	e.start = roundedInt(number(root, "start", 0.0));
	e.stop = roundedInt(number(root, has(root, "end") ? "end" : "stop", 0.0));
	e.frequency = roundedInt(number(root, "frequency", 0.0));
	e.period = roundedInt(number(root, "period", 0.0));

	f64 first = number(root, "strength", 0.0);
	f64 second = number(root, "strength2", 0.0);

	// galloping uses its strengths as positions so no scaling
	const f64 scale = std::max<f64>(strength, 0.0);
	if (e.mode != TriggerMode::galloping) {
		first *= scale;
		second *= scale;
	}
	e.strength = roundedInt(first);
	e.strength2 = roundedInt(second);

	if (scale <= 0.0 && e.mode != TriggerMode::off) {
		e.mode = TriggerMode::off;
	}
	return spec;
}

auto AdaptiveTriggerMode::name() const -> std::string_view {
	return "adaptive_trigger";
}

void AdaptiveTriggerMode::play(const input::HapticRequest& request) {
	if (!request.haptic.hasValue()) {
		return;
	}
	const i32 device = deviceOf(request.target);
	Pad* pad = m_manager.find(device);
	if (pad == nullptr) {
		return;
	}

	const TriggerSpec spec = readTriggerSpec(request.haptic->root(), request.strength);
	m_manager.setTriggerEffect(spec.side, spec.effect, pad->id());

	u8& sides = m_sides[pad->id()];
	sides = static_cast<u8>(sides | (spec.side == Side::left || spec.side == Side::both ? 1U : 0U) |
	                        (spec.side == Side::right || spec.side == Side::both ? 2U : 0U));
}

void AdaptiveTriggerMode::stop(const input::HapticTarget& target) {
	Pad* pad = m_manager.find(deviceOf(target));
	if (pad == nullptr) {
		return;
	}
	const auto it = m_sides.find(pad->id());
	if (it == m_sides.end()) {
		return;
	}
	const u8 sides = it->second;
	m_sides.erase(it);

	// set through the manager so a late pad does not get the effect
	const Side side = sides == 3U ? Side::both : sides == 1U ? Side::left : Side::right;
	m_manager.setTriggerEffect(side, {}, pad->id());
}

// audio_haptic

auto readAudioSpec(const assets::DataValue& root, f32 duration_seconds) -> AudioSpec {
	AudioSpec spec;
	SynthParams& s = spec.synth;
	s.waveform = parseWaveform(text(root, "waveform", "sine"));
	s.frequency = static_cast<f32>(number(root, "frequency", 120.0));
	s.frequency_end = static_cast<f32>(number(root, "frequency_end", s.frequency));
	s.amplitude = static_cast<f32>(number(root, "amplitude", 1.0));
	s.attack = static_cast<f32>(number(root, "attack_ms", 5.0)) / 1000.0F;
	s.release = static_cast<f32>(number(root, "release_ms", 20.0)) / 1000.0F;
	s.duration = duration_seconds;
	s.sample_rate = HapticMixer::k_sample_rate;
	spec.pan = static_cast<f32>(number(root, "pan", 0.0));
	return spec;
}

auto AudioHapticMode::name() const -> std::string_view {
	return "audio_haptic";
}

void AudioHapticMode::play(const input::HapticRequest& request) {
	AudioHaptics* audio = AudioHaptics::current();
	if (audio == nullptr || !request.haptic.hasValue()) {
		return;
	}
	const Pad* pad = m_manager.find(deviceOf(request.target));
	if (pad == nullptr) {
		return;
	}

	const AudioSpec spec = readAudioSpec(request.haptic->root(), request.duration);
	const std::vector<f32> samples = synthesize(spec.synth);
	audio->play(samples, spec.synth.sample_rate, request.strength, spec.pan, pad->id());
}

void AudioHapticMode::stop(const input::HapticTarget& target) {
	AudioHaptics* audio = AudioHaptics::current();
	if (audio == nullptr) {
		return;
	}
	const Pad* pad = m_manager.find(deviceOf(target));
	if (pad != nullptr) {
		audio->stop(pad->id());
	}
}

}
