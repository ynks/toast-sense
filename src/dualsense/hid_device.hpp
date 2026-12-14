/**
 * @file hid_device.hpp
 * @author nullptr Studios
 * @date 28 Nov 2026
 */

#pragma once

#include <toast/types.hpp>

#include <memory>
#include <span>
#include <string>
#include <vector>

namespace dualsense::hid {

enum class Transport : u8 {
	usb,
	bluetooth,
};

struct DeviceInfo {
	std::string path;
	std::string serial;
	u16 product = 0;
	Transport transport = Transport::usb;
};

class IHidDevice {
public:
	IHidDevice() = default;
	IHidDevice(const IHidDevice&) = delete;
	auto operator=(const IHidDevice&) -> IHidDevice& = delete;
	virtual ~IHidDevice() = default;

	virtual auto read(std::span<u8> buffer) -> i32 = 0;

	virtual auto write(std::span<const u8> report) -> i32 = 0;

	virtual auto getFeature(std::span<u8> buffer) -> i32 = 0;
};

class IHidBackend {
public:
	IHidBackend() = default;
	IHidBackend(const IHidBackend&) = delete;
	auto operator=(const IHidBackend&) -> IHidBackend& = delete;
	virtual ~IHidBackend() = default;

	[[nodiscard]]
	virtual auto enumerate() -> std::vector<DeviceInfo> = 0;

	[[nodiscard]]
	virtual auto open(const DeviceInfo& info) -> std::unique_ptr<IHidDevice> = 0;
};

[[nodiscard]]
auto makeHidApiBackend() -> std::unique_ptr<IHidBackend>;

}
