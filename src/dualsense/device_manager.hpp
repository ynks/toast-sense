/**
 * @file device_manager.hpp
 * @author nullptr Studios
 * @date 28 Nov 2026
 */

#pragma once

#include "pad.hpp"

#include <dualsense/dualsense.hpp>

#include <glm/vec3.hpp>

#include <functional>
#include <memory>
#include <vector>

namespace dualsense {

class DeviceManager {
public:
	explicit DeviceManager(std::unique_ptr<hid::IHidBackend> backend);

	~DeviceManager();

	DeviceManager(const DeviceManager&) = delete;
	auto operator=(const DeviceManager&) -> DeviceManager& = delete;

	[[nodiscard]]
	static auto current() noexcept -> DeviceManager*;

	void refresh(Clock::time_point now, bool force = false);

	void pollInput();

	void flush(Clock::time_point now);

	void setEnabled(bool enabled);

	[[nodiscard]]
	auto enabled() const noexcept -> bool;

	void setDefaultLightbar(const glm::vec3& color);

	void onCountChanged(std::function<void(i32)> callback);

  [[nodiscard]]
	auto count() const noexcept -> i32;

	[[nodiscard]]
	auto active() const noexcept -> Pad*;

	[[nodiscard]]
	auto find(i32 id) const noexcept -> Pad*;

	void setLightbar(f32 r, f32 g, f32 b, i32 device);
	void setPlayerLeds(u32 mask, i32 device);
	void setMuteLed(i32 mode, i32 device);
	void setTriggerEffect(Side side, const TriggerEffect& effect, i32 device);
	void setTriggerBlock(Side side, const hid::TriggerBlock& block, i32 device);
	void clearTriggerEffects(i32 device);

	void rumble(i32 device, f32 low, f32 high, u32 duration_ms, Clock::time_point now);

	[[nodiscard]]
	auto pads() const noexcept -> const std::vector<std::unique_ptr<Pad>>&;

	[[nodiscard]]
	auto hasUsbPad() const noexcept -> bool;

private:
	void open(const hid::DeviceInfo& info);
	void dropLost();
	void applyToNew(Pad& pad);
	void notifyCount();

	template<typename Fn>
	void each(i32 device, Fn&& fn) {
		for (auto& pad : m_pads) {
			if (device == 0 || pad->id() == device) {
				fn(*pad);
			}
		}
	}

	std::unique_ptr<hid::IHidBackend> m_backend;
	std::vector<std::unique_ptr<Pad>> m_pads;
	std::vector<std::string> m_failed_paths;
	i32 m_next_id = 1;
	i32 m_active_id = 0;
	bool m_enabled = true;
	bool m_logged_none = false;
	Clock::time_point m_last_enumeration {};
	bool m_enumerated = false;

	hid::OutputState m_sticky;
	u32 m_sticky_set = 0;
	glm::vec3 m_default_lightbar {0.0F, 0.25F, 1.0F};

	std::function<void(i32)> m_on_count_changed;
	i32 m_notified_count = 0;
};

}
