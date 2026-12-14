#include "device_manager.hpp"

#include <toast/log.hpp>

#include <algorithm>
#include <cmath>

namespace dualsense {

namespace {

DeviceManager* g_manager = nullptr;

constexpr auto k_scan_interval_idle = std::chrono::seconds(1);
constexpr auto k_scan_interval_busy = std::chrono::seconds(3);

constexpr std::array<u8, 5> k_player_pattern {0b00100, 0b01010, 0b10101, 0b11011, 0b11111};

auto toByte(f32 value) -> u8 {
	return static_cast<u8>(std::lround(std::clamp(value, 0.0F, 1.0F) * 255.0F));
}

auto describe(const hid::DeviceInfo& info) -> std::string {
	return std::string(info.product == hid::k_product_edge ? "DualSense Edge" : "DualSense") +
	       (info.transport == hid::Transport::bluetooth ? " (Bluetooth)" : " (USB)");
}

}

DeviceManager::DeviceManager(std::unique_ptr<hid::IHidBackend> backend) : m_backend(std::move(backend)) {
	g_manager = this;
	m_sticky.left_trigger = hid::encodeTrigger({});
	m_sticky.right_trigger = hid::encodeTrigger({});
}

DeviceManager::~DeviceManager() {
	m_on_count_changed = nullptr;
	m_pads.clear();
	m_backend.reset();
	if (g_manager == this) {
		g_manager = nullptr;
	}
}

auto DeviceManager::current() noexcept -> DeviceManager* {
	return g_manager;
}

void DeviceManager::refresh(Clock::time_point now, bool force) {
	dropLost();

	if (!m_enabled || m_backend == nullptr) {
		return;
	}

	const auto interval = m_pads.empty() ? k_scan_interval_idle : k_scan_interval_busy;
	if (!force && m_enumerated && now - m_last_enumeration < interval) {
		notifyCount();
		return;
	}
	m_enumerated = true;
	m_last_enumeration = now;

	const std::vector<hid::DeviceInfo> found = m_backend->enumerate();
	for (const hid::DeviceInfo& info : found) {
		const bool known = std::ranges::any_of(m_pads, [&info](const std::unique_ptr<Pad>& pad) { return pad->info().path == info.path; });
		if (known || std::ranges::find(m_failed_paths, info.path) != m_failed_paths.end()) {
			continue;
		}
		open(info);
	}

	std::erase_if(m_failed_paths, [&found](const std::string& path) {
		return std::ranges::none_of(found, [&path](const hid::DeviceInfo& info) { return info.path == path; });
	});

	if (m_pads.empty() && !m_logged_none) {
		TOAST_INFO("Dualsense", "no DualSense controller found, looking again when one is plugged in");
		m_logged_none = true;
	}
	notifyCount();
}

void DeviceManager::open(const hid::DeviceInfo& info) {
	std::unique_ptr<hid::IHidDevice> device = m_backend->open(info);
	if (device == nullptr) {
		TOAST_WARN("Dualsense", "found a {} but could not open it (another program may have it exclusively)", describe(info));
		m_failed_paths.push_back(info.path);
		return;
	}

	auto pad = std::make_unique<Pad>(m_next_id++, info, std::move(device));
	TOAST_INFO("Dualsense", "{} connected as controller {}", describe(info), pad->id());
	applyToNew(*pad);
	if (m_active_id == 0) {
		m_active_id = pad->id();
	}
	m_logged_none = false;
	m_pads.push_back(std::move(pad));
}

void DeviceManager::applyToNew(Pad& pad) {
	hid::OutputState& out = pad.output();

	u32 dirty = hid::dirty_lightbar_setup | hid::dirty_lightbar | hid::dirty_player_leds | hid::dirty_left_trigger |
	            hid::dirty_right_trigger | hid::dirty_rumble;
	if ((m_sticky_set & hid::dirty_lightbar) != 0) {
		out.red = m_sticky.red;
		out.green = m_sticky.green;
		out.blue = m_sticky.blue;
	} else {
		out.red = toByte(m_default_lightbar.r);
		out.green = toByte(m_default_lightbar.g);
		out.blue = toByte(m_default_lightbar.b);
	}

	if ((m_sticky_set & hid::dirty_player_leds) != 0) {
		out.player_leds = m_sticky.player_leds;
	} else {
		out.player_leds = k_player_pattern[static_cast<usize>(pad.id() - 1) % k_player_pattern.size()];
	}

	if ((m_sticky_set & hid::dirty_mute_led) != 0) {
		out.mute_led = m_sticky.mute_led;
		dirty |= hid::dirty_mute_led;
	}
	if ((m_sticky_set & hid::dirty_left_trigger) != 0) {
		out.left_trigger = m_sticky.left_trigger;
	}
	if ((m_sticky_set & hid::dirty_right_trigger) != 0) {
		out.right_trigger = m_sticky.right_trigger;
	}
	pad.mark(dirty);
}

void DeviceManager::dropLost() {
	bool dropped = false;
	for (auto it = m_pads.begin(); it != m_pads.end();) {
		if ((*it)->lost()) {
			TOAST_INFO("Dualsense", "controller {} disconnected", (*it)->id());
			if (m_active_id == (*it)->id()) {
				m_active_id = 0;
			}
			it = m_pads.erase(it);
			dropped = true;
		} else {
			++it;
		}
	}
	if (dropped) {
		m_logged_none = false;
		// a controller that went away and comes back must not stay blacklisted
		m_failed_paths.clear();
		m_enumerated = false;
	}
	if (m_active_id == 0 && !m_pads.empty()) {
		m_active_id = m_pads.front()->id();
	}
}

void DeviceManager::notifyCount() {
	if (count() != m_notified_count) {
		m_notified_count = count();
		if (m_on_count_changed) {
			m_on_count_changed(m_notified_count);
		}
	}
}

void DeviceManager::pollInput() {
	for (auto& pad : m_pads) {
		pad->poll();
		if (pad->wasUsed()) {
			m_active_id = pad->id();
		}
	}
}

void DeviceManager::flush(Clock::time_point now) {
	for (auto& pad : m_pads) {
		pad->flush(now);
	}
}

void DeviceManager::setEnabled(bool enabled) {
	if (m_enabled == enabled) {
		return;
	}
	m_enabled = enabled;
	if (!enabled) {
		TOAST_INFO("Dualsense", "disabled in the settings, releasing the controllers");
		m_pads.clear();
		m_active_id = 0;
		notifyCount();
	} else {
		m_enumerated = false;
		m_logged_none = false;
	}
}

auto DeviceManager::enabled() const noexcept -> bool {
	return m_enabled;
}

void DeviceManager::setDefaultLightbar(const glm::vec3& color) {
	if (m_default_lightbar == color) {
		return;
	}
	m_default_lightbar = color;
	// a color the game chose wins over the default
	if ((m_sticky_set & hid::dirty_lightbar) == 0) {
		for (auto& pad : m_pads) {
			pad->output().red = toByte(color.r);
			pad->output().green = toByte(color.g);
			pad->output().blue = toByte(color.b);
			pad->mark(hid::dirty_lightbar);
		}
	}
}

void DeviceManager::onCountChanged(std::function<void(i32)> callback) {
	m_on_count_changed = std::move(callback);
}

auto DeviceManager::count() const noexcept -> i32 {
	return static_cast<i32>(m_pads.size());
}

auto DeviceManager::active() const noexcept -> Pad* {
	return find(0);
}

auto DeviceManager::find(i32 id) const noexcept -> Pad* {
	const i32 wanted = id == 0 ? m_active_id : id;
	for (const auto& pad : m_pads) {
		if (pad->id() == wanted) {
			return pad.get();
		}
	}
	return nullptr;
}

auto DeviceManager::hasUsbPad() const noexcept -> bool {
	return std::ranges::any_of(m_pads, [](const std::unique_ptr<Pad>& pad) { return pad->info().transport == hid::Transport::usb; });
}

void DeviceManager::setLightbar(f32 r, f32 g, f32 b, i32 device) {
	m_sticky.red = toByte(r);
	m_sticky.green = toByte(g);
	m_sticky.blue = toByte(b);
	m_sticky_set |= hid::dirty_lightbar;
	each(device, [this](Pad& pad) {
		pad.output().red = m_sticky.red;
		pad.output().green = m_sticky.green;
		pad.output().blue = m_sticky.blue;
		pad.mark(hid::dirty_lightbar);
	});
}

void DeviceManager::setPlayerLeds(u32 mask, i32 device) {
	m_sticky.player_leds = static_cast<u8>(mask & 0x1FU);
	m_sticky_set |= hid::dirty_player_leds;
	each(device, [this](Pad& pad) {
		pad.output().player_leds = m_sticky.player_leds;
		pad.mark(hid::dirty_player_leds);
	});
}

void DeviceManager::setMuteLed(i32 mode, i32 device) {
	m_sticky.mute_led = static_cast<u8>(std::clamp(mode, 0, 2));
	m_sticky_set |= hid::dirty_mute_led;
	each(device, [this](Pad& pad) {
		pad.output().mute_led = m_sticky.mute_led;
		pad.mark(hid::dirty_mute_led);
	});
}

void DeviceManager::setTriggerBlock(Side side, const hid::TriggerBlock& block, i32 device) {
	const bool left = side == Side::left || side == Side::both;
	const bool right = side == Side::right || side == Side::both;
	if (left) {
		m_sticky.left_trigger = block;
		m_sticky_set |= hid::dirty_left_trigger;
	}
	if (right) {
		m_sticky.right_trigger = block;
		m_sticky_set |= hid::dirty_right_trigger;
	}
	each(device, [&](Pad& pad) {
		if (left) {
			pad.output().left_trigger = block;
			pad.mark(hid::dirty_left_trigger);
		}
		if (right) {
			pad.output().right_trigger = block;
			pad.mark(hid::dirty_right_trigger);
		}
	});
}

void DeviceManager::setTriggerEffect(Side side, const TriggerEffect& effect, i32 device) {
	setTriggerBlock(side, hid::encodeTrigger(effect), device);
}

void DeviceManager::clearTriggerEffects(i32 device) {
	setTriggerBlock(Side::both, hid::encodeTrigger({}), device);
}

void DeviceManager::rumble(i32 device, f32 low, f32 high, u32 duration_ms, Clock::time_point now) {
	if (Pad* pad = find(device)) {
		pad->rumble(low, high, duration_ms, now);
	}
}

auto DeviceManager::pads() const noexcept -> const std::vector<std::unique_ptr<Pad>>& {
	return m_pads;
}

}
