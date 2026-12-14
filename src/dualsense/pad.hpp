/**
 * @file pad.hpp
 * @author nullptr Studios
 * @date 28 Nov 2026
 */

#pragma once

#include "hid_device.hpp"
#include "hid_report.hpp"

#include <chrono>
#include <memory>

namespace dualsense {

using Clock = std::chrono::steady_clock;

class Pad {
public:
	Pad(i32 id, hid::DeviceInfo info, std::unique_ptr<hid::IHidDevice> device);

	~Pad();

	Pad(const Pad&) = delete;
	auto operator=(const Pad&) -> Pad& = delete;

	[[nodiscard]]
	auto id() const noexcept -> i32;

  [[nodiscard]]
	auto info() const noexcept -> const hid::DeviceInfo&;

  [[nodiscard]]
	auto isEdge() const noexcept -> bool;

	auto poll() -> i32;

	[[nodiscard]]
	auto lost() const noexcept -> bool;

  [[nodiscard]]
	auto hasInput() const noexcept -> bool;

  [[nodiscard]]
	auto input() const noexcept -> const hid::InputState&;

  [[nodiscard]]
	auto calibration() const noexcept -> const hid::Calibration&;

  [[nodiscard]]
	auto wasUsed() const noexcept -> bool;

  [[nodiscard]]
	auto output() noexcept -> hid::OutputState&;

  [[nodiscard]]
	auto output() const noexcept -> const hid::OutputState&;

  void mark(u32 dirty) noexcept;

  [[nodiscard]]
	auto dirty() const noexcept -> u32;

	void rumble(f32 low, f32 high, u32 duration_ms, Clock::time_point now);

	auto flush(Clock::time_point now) -> bool;

	[[nodiscard]]
	auto battery() const noexcept -> f32;

	[[nodiscard]]
	auto reportsWritten() const noexcept -> u32;

private:
	void send(u32 dirty);

	i32 m_id;
	hid::DeviceInfo m_info;
	std::unique_ptr<hid::IHidDevice> m_device;

	hid::InputState m_input;
	hid::Calibration m_calibration;
	bool m_has_input = false;
	bool m_used = false;
	bool m_lost = false;

	hid::OutputState m_output;
	u32 m_dirty = 0;
	bool m_rumble_on = false;
	Clock::time_point m_rumble_until {};
	Clock::time_point m_last_write {};
	bool m_wrote_once = false;
	u8 m_sequence = 0;
	u32 m_write_failures = 0;
	u32 m_written = 0;
};

}
