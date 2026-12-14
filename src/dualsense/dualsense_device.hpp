/**
 * @file dualsense_device.hpp
 * @author nullptr Studios
 * @date 28 Nov 2026
 */

#pragma once

#include "device_manager.hpp"

#include <input/devices.hpp>

#include <vector>

namespace dualsense {

class DualSenseDevice final : public input::IDeviceProvider {
public:
	explicit DualSenseDevice(DeviceManager& manager);

	[[nodiscard]]
	auto prefix() const -> std::string_view override;

	[[nodiscard]]
	auto codes() const -> std::span<const input::CodeInfo> override;

	void poll(input::InputFrame& frame) override;

	[[nodiscard]]
	auto consumePolled() noexcept -> bool;

private:
	DeviceManager& m_manager;
	std::vector<input::CodeInfo> m_codes;
	bool m_polled = false;
};

}
