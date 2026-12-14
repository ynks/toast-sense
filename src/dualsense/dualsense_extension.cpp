#include "device_manager.hpp"
#include "dualsense_device.hpp"
#include "dualsense_haptics.hpp"
#include "settings.hpp"

#include <dualsense/dualsense.hpp>

#include <input/devices.hpp>
#include <input/haptics.hpp>

#include <input/input_events.hpp>

#include <toast/events/listener.hpp>
#include <toast/extensions/extension.hpp>
#include <toast/log.hpp>
#include <toast/scripting/lua.hpp>

#include <atomic>
#include <memory>
#include <optional>

namespace dualsense {

namespace {

class DualsenseExtension : public toast::Extension {
public:
	void init(toast::ExtensionContext& ctx) override {
		TOAST_INFO("Dualsense", "{} {} is starting", ctx.manifest().name, ctx.manifest().versionString());
		m_settings = std::make_unique<Settings>();
		m_manager = std::make_unique<DeviceManager>(hid::makeHidApiBackend());
		m_audio = std::make_unique<AudioHaptics>(*m_manager, *m_settings);

		m_manager->setDefaultLightbar(m_settings->lightbar_default);
		m_manager->refresh(Clock::now(), true);

		// toast-input owns them until this module unloads
		auto device = std::make_unique<DualSenseDevice>(*m_manager);
		m_device = device.get();
		input::addDevice(std::move(device));

		auto backend = std::make_unique<DualSenseRumble>(*m_manager);
		m_backend = backend.get();
		input::addHapticBackend(std::move(backend));

		auto trigger = std::make_unique<AdaptiveTriggerMode>(*m_manager);
		m_trigger_mode = trigger.get();
		input::addHapticMode(std::move(trigger));

		auto audio = std::make_unique<AudioHapticMode>(*m_manager);
		m_audio_mode = audio.get();
		input::addHapticMode(std::move(audio));

		// SDL controller leaves PlayStation pads to us while one is open
		m_gamepad_filter = input::addGamepadFilter([this](const input::GamepadInfo& pad) {
			return pad.playstation && m_settings && m_settings->replace_sdl_controller && m_manager && m_manager->count() > 0;
		});

		m_listener = std::make_unique<event::Listener>();
		m_listener->subscribe<input::GamepadChanged>([this](const input::GamepadChanged&) {
			m_scan_now = true;
			return false;
		});

		TOAST_INFO("Dualsense", "device provider \"dualsense\", haptic backend \"dualsense\" and modes adaptive_trigger, audio_haptic registered");
		bindLua(ctx);
	}

	void load(toast::ExtensionContext& /*ctx*/) override {
		applySettings();
	}

	void earlyTick(toast::ExtensionContext& /*ctx*/) override {
		if (!m_manager) {
			return;
		}
		applySettings();
		m_manager->refresh(Clock::now(), m_scan_now.exchange(false));
	}

	void tick(toast::ExtensionContext& /*ctx*/) override {
		if (!m_manager) {
			return;
		}
		// drain reports when toast-input did not poll
		if (!m_device->consumePolled()) {
			m_manager->pollInput();
		}
		m_manager->flush(Clock::now());
		m_audio->tick();
	}

	void unload(toast::ExtensionContext& /*ctx*/) override {
		if (m_manager) {
			m_manager->clearTriggerEffects(0);
			m_manager->flush(Clock::now());
		}
	}

	void destroy(toast::ExtensionContext& /*ctx*/) override {
		TOAST_INFO("Dualsense", "shutting down");
		// remove now so they do not outlive what they point at
		input::removeHapticMode(m_audio_mode);
		input::removeHapticMode(m_trigger_mode);
		input::removeHapticBackend(m_backend);
		input::removeDevice(m_device);
		m_device = nullptr;
		m_backend = nullptr;
		m_trigger_mode = nullptr;
		m_audio_mode = nullptr;

		input::removeGamepadFilter(m_gamepad_filter);
		m_gamepad_filter = 0;
		m_listener.reset();
		m_audio.reset();
		m_manager.reset();
		m_settings.reset();
	}

private:
	void applySettings() {
		m_manager->setEnabled(m_settings->enabled);
		m_manager->setDefaultLightbar(m_settings->lightbar_default);
	}

	void bindLua(toast::ExtensionContext& ctx) {
		auto lua = ctx.lua();
		lua.enumeration<Side>("Side", {{"left", Side::left}, {"right", Side::right}, {"both", Side::both}});
		lua.enumeration<TriggerMode>(
		    "TriggerMode",
		    {{"off", TriggerMode::off},
		     {"feedback", TriggerMode::feedback},
		     {"slope", TriggerMode::slope},
		     {"weapon", TriggerMode::weapon},
		     {"vibration", TriggerMode::vibration},
		     {"bow", TriggerMode::bow},
		     {"galloping", TriggerMode::galloping},
		     {"machine", TriggerMode::machine}}
		);

		lua.function("isConnected", [] { return isConnected(); });
		lua.function("deviceCount", [] { return deviceCount(); });
		lua.function("setLightbar", [](f32 r, f32 g, f32 b, std::optional<i32> device) { setLightbar(r, g, b, device.value_or(0)); });
		lua.function("setPlayerLeds", [](u32 mask, std::optional<i32> device) { setPlayerLeds(mask, device.value_or(0)); });
		lua.function("setMuteLed", [](i32 mode, std::optional<i32> device) { setMuteLed(mode, device.value_or(0)); });
		lua.function("setTriggerEffect", [](Side side, TriggerEffect effect, std::optional<i32> device) {
			if (static_cast<u8>(side) > static_cast<u8>(Side::both)) {
				throw toast::lua::Error("side must be dualsense.Side.left, right or both");
			}
			if (static_cast<u8>(effect.mode) > static_cast<u8>(TriggerMode::machine)) {
				throw toast::lua::Error("mode must be a dualsense.TriggerMode");
			}
			setTriggerEffect(side, effect, device.value_or(0));
		});
		lua.function("clearTriggerEffects", [](std::optional<i32> device) { clearTriggerEffects(device.value_or(0)); });
		lua.function("battery", [](std::optional<i32> device) { return battery(device.value_or(1)); });
	}

	std::unique_ptr<Settings> m_settings;
	std::unique_ptr<DeviceManager> m_manager;
	std::unique_ptr<AudioHaptics> m_audio;

	// owned by toast-input
	DualSenseDevice* m_device = nullptr;
	DualSenseRumble* m_backend = nullptr;
	AdaptiveTriggerMode* m_trigger_mode = nullptr;
	AudioHapticMode* m_audio_mode = nullptr;

	u32 m_gamepad_filter = 0;
	std::atomic<bool> m_scan_now {false};
	std::unique_ptr<event::Listener> m_listener;
};

}

}

TOAST_EXTENSION(dualsense::DualsenseExtension)
