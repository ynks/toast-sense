/**
 * @file audio_sink.hpp
 * @author nullptr Studios
 * @date 28 Nov 2026
 */

#pragma once

#include "haptic_mixer.hpp"

#include <memory>
#include <string>

namespace dualsense {

class IAudioSink {
public:
	IAudioSink() = default;
	IAudioSink(const IAudioSink&) = delete;
	auto operator=(const IAudioSink&) -> IAudioSink& = delete;
	virtual ~IAudioSink() = default;

	virtual auto open(std::string& reason) -> bool = 0;

	virtual void close() = 0;

	[[nodiscard]]
	virtual auto isOpen() const -> bool = 0;
};

[[nodiscard]]
auto makeAudioSink(HapticMixer& mixer) -> std::unique_ptr<IAudioSink>;

}
