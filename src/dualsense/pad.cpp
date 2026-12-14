#include "pad.hpp"

#include <toast/log.hpp>

#include <algorithm>
#include <array>
#include <cmath>

namespace dualsense {

namespace {

constexpr auto k_min_write_interval = std::chrono::milliseconds(5);

constexpr u32 k_max_write_failures = 20;

constexpr f32 k_use_threshold = 0.5F;

auto toMotor(f32 value) -> u8 {
	return static_cast<u8>(std::lround(std::clamp(value, 0.0F, 1.0F) * 255.0F));
}

}

Pad::Pad(i32 id, hid::DeviceInfo info, std::unique_ptr<hid::IHidDevice> device)
    : m_id(id), m_info(std::move(info)), m_device(std::move(device)) {
	// triggers start off since zeros are not a valid effect
	m_output.left_trigger = hid::encodeTrigger({});
	m_output.right_trigger = hid::encodeTrigger({});

	// reading calibration switches bluetooth to the full report 0x31
	std::array<u8, 64> feature {};
	feature[0] = hid::k_calibration_feature_id;
	const i32 size = m_device->getFeature(feature);
	if (size > 0) {
		m_calibration = hid::parseCalibration(std::span<const u8>(feature.data(), static_cast<usize>(size)));
	}
	if (!m_calibration.valid) {
		TOAST_WARN("Dualsense", "controller {}: no calibration report, the motion sensors are uncalibrated", m_id);
	}
}

Pad::~Pad() {
	if (m_device == nullptr || m_lost) {
		return;
	}
	m_output.motor_left = 0;
	m_output.motor_right = 0;
	m_output.left_trigger = hid::encodeTrigger({});
	m_output.right_trigger = hid::encodeTrigger({});
	send(hid::dirty_rumble | hid::dirty_left_trigger | hid::dirty_right_trigger);
}

auto Pad::id() const noexcept -> i32 {
	return m_id;
}

auto Pad::info() const noexcept -> const hid::DeviceInfo& {
	return m_info;
}

auto Pad::isEdge() const noexcept -> bool {
	return m_info.product == hid::k_product_edge;
}

auto Pad::poll() -> i32 {
	if (m_lost) {
		return 0;
	}

	std::array<u8, 128> buffer {};
	i32 changed = 0;
	m_used = false;

	// cap the reads so a flooded device cannot stall the frame
	for (i32 reads = 0; reads < 32; ++reads) {
		const i32 size = m_device->read(buffer);
		if (size < 0) {
			m_lost = true;
			return changed;
		}
		if (size == 0) {
			break;
		}

		const std::optional<hid::InputState> state = hid::parseInputReport(std::span<const u8>(buffer.data(), static_cast<usize>(size)));
		if (!state) {
			continue;
		}
		m_input = *state;
		m_has_input = true;
		++changed;

		const f32 stick = std::max({std::abs(hid::stickAxis(m_input.left_x)), std::abs(hid::stickAxis(m_input.left_y)),
		                            std::abs(hid::stickAxis(m_input.right_x)), std::abs(hid::stickAxis(m_input.right_y))});
		const f32 trigger = static_cast<f32>(std::max(m_input.left_trigger, m_input.right_trigger)) / 255.0F;
		if (m_input.buttons != 0 || stick >= k_use_threshold || trigger >= k_use_threshold || m_input.touch[0].down) {
			m_used = true;
		}
	}
	return changed;
}

auto Pad::lost() const noexcept -> bool {
	return m_lost;
}

auto Pad::hasInput() const noexcept -> bool {
	return m_has_input;
}

auto Pad::input() const noexcept -> const hid::InputState& {
	return m_input;
}

auto Pad::calibration() const noexcept -> const hid::Calibration& {
	return m_calibration;
}

auto Pad::wasUsed() const noexcept -> bool {
	return m_used;
}

auto Pad::output() noexcept -> hid::OutputState& {
	return m_output;
}

auto Pad::output() const noexcept -> const hid::OutputState& {
	return m_output;
}

void Pad::mark(u32 dirty) noexcept {
	m_dirty |= dirty;
}

auto Pad::dirty() const noexcept -> u32 {
	return m_dirty;
}

void Pad::rumble(f32 low, f32 high, u32 duration_ms, Clock::time_point now) {
	const u8 left = toMotor(low);
	const u8 right = toMotor(high);
	if (left != m_output.motor_left || right != m_output.motor_right) {
		m_output.motor_left = left;
		m_output.motor_right = right;
		m_dirty |= hid::dirty_rumble;
	}
	m_rumble_on = left != 0 || right != 0;
	m_rumble_until = now + std::chrono::milliseconds(duration_ms);
}

auto Pad::flush(Clock::time_point now) -> bool {
	if (m_lost) {
		return false;
	}

	// a rumble that nobody refreshed runs out
	if (m_rumble_on && now >= m_rumble_until) {
		m_rumble_on = false;
		if (m_output.motor_left != 0 || m_output.motor_right != 0) {
			m_output.motor_left = 0;
			m_output.motor_right = 0;
			m_dirty |= hid::dirty_rumble;
		}
	}

	if (m_dirty == 0) {
		return false;
	}
	if (m_wrote_once && now - m_last_write < k_min_write_interval) {
		return false;
	}

	const u32 dirty = m_dirty;
	m_dirty = 0;
	m_last_write = now;
	m_wrote_once = true;
	send(dirty);
	return true;
}

void Pad::send(u32 dirty) {
	i32 written = 0;
	if (m_info.transport == hid::Transport::bluetooth) {
		const auto report = hid::buildBluetoothReport(m_output, dirty, m_sequence);
		m_sequence = static_cast<u8>((m_sequence + 1) & 0x0F);
		written = m_device->write(report);
	} else {
		const auto report = hid::buildUsbReport(m_output, dirty);
		written = m_device->write(report);
	}

	if (written < 0) {
		m_dirty |= dirty;
		if (++m_write_failures >= k_max_write_failures) {
			m_lost = true;
		}
		return;
	}
	m_write_failures = 0;
	++m_written;
}

auto Pad::battery() const noexcept -> f32 {
	if (!m_has_input) {
		return -1.0F;
	}
	if (m_input.battery_status == hid::BatteryStatus::full) {
		return 1.0F;
	}
	return static_cast<f32>(m_input.battery_level) / 10.0F;
}

auto Pad::reportsWritten() const noexcept -> u32 {
	return m_written;
}

}
