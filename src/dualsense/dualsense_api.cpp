#include "device_manager.hpp"
#include "dualsense_haptics.hpp"

#include <dualsense/dualsense.hpp>

namespace dualsense {

auto isConnected() -> bool {
	const DeviceManager* manager = DeviceManager::current();
	return manager != nullptr && manager->count() > 0;
}

auto deviceCount() -> i32 {
	const DeviceManager* manager = DeviceManager::current();
	return manager != nullptr ? manager->count() : 0;
}

void setLightbar(f32 r, f32 g, f32 b, i32 device) {
	if (DeviceManager* manager = DeviceManager::current()) {
		manager->setLightbar(r, g, b, device);
	}
}

void setPlayerLeds(u32 mask, i32 device) {
	if (DeviceManager* manager = DeviceManager::current()) {
		manager->setPlayerLeds(mask, device);
	}
}

void setMuteLed(i32 mode, i32 device) {
	if (DeviceManager* manager = DeviceManager::current()) {
		manager->setMuteLed(mode, device);
	}
}

void setTriggerEffect(Side side, const TriggerEffect& effect, i32 device) {
	if (DeviceManager* manager = DeviceManager::current()) {
		manager->setTriggerEffect(side, effect, device);
	}
}

void clearTriggerEffects(i32 device) {
	if (DeviceManager* manager = DeviceManager::current()) {
		manager->clearTriggerEffects(device);
	}
}

auto battery(i32 device) -> f32 {
	const DeviceManager* manager = DeviceManager::current();
	const Pad* pad = manager != nullptr ? manager->find(device) : nullptr;
	return pad != nullptr ? pad->battery() : -1.0F;
}

auto playHapticSamples(std::span<const f32> samples, u32 sample_rate, f32 gain) -> bool {
	AudioHaptics* audio = AudioHaptics::current();
	const DeviceManager* manager = DeviceManager::current();
	if (audio == nullptr || manager == nullptr) {
		return false;
	}
	const Pad* pad = manager->active();
	return audio->play(samples, sample_rate, gain, 0.0F, pad != nullptr ? pad->id() : 0);
}

}
