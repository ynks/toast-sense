#include "hid_device.hpp"
#include "hid_report.hpp"

#include <toast/log.hpp>

#include <hidapi/hidapi.h>

#include <algorithm>

namespace dualsense::hid {

namespace {

class HidApiDevice final : public IHidDevice {
public:
	explicit HidApiDevice(hid_device* handle) : m_handle(handle) {
		hid_set_nonblocking(m_handle, 1);
	}

	~HidApiDevice() override {
		hid_close(m_handle);
	}

	auto read(std::span<u8> buffer) -> i32 override {
		return hid_read(m_handle, buffer.data(), buffer.size());
	}

	auto write(std::span<const u8> report) -> i32 override {
		return hid_write(m_handle, report.data(), report.size());
	}

	auto getFeature(std::span<u8> buffer) -> i32 override {
		return hid_get_feature_report(m_handle, buffer.data(), buffer.size());
	}

private:
	hid_device* m_handle;
};

class HidApiBackend final : public IHidBackend {
public:
	HidApiBackend() {
		m_ready = hid_init() == 0;
		if (!m_ready) {
			TOAST_WARN("Dualsense", "hidapi failed to initialize, no controller will be found");
		}
	}

	~HidApiBackend() override {
		if (m_ready) {
			hid_exit();
		}
	}

	auto enumerate() -> std::vector<DeviceInfo> override {
		std::vector<DeviceInfo> found;
		if (!m_ready) {
			return found;
		}

		hid_device_info* list = hid_enumerate(k_vendor_sony, 0);
		for (hid_device_info* it = list; it != nullptr; it = it->next) {
			if (it->product_id != k_product_dualsense && it->product_id != k_product_edge) {
				continue;
			}
			if (it->path == nullptr) {
				continue;
			}
			DeviceInfo info;
			info.path = it->path;
			info.product = it->product_id;
			info.transport = it->bus_type == HID_API_BUS_BLUETOOTH ? Transport::bluetooth : Transport::usb;
			if (it->serial_number != nullptr) {
				for (const wchar_t* c = it->serial_number; *c != 0; ++c) {
					info.serial.push_back(*c < 128 ? static_cast<char>(*c) : '?');
				}
			}
			// a controller can be listed once per top level collection
			if (std::ranges::none_of(found, [&info](const DeviceInfo& other) { return other.path == info.path; })) {
				found.push_back(std::move(info));
			}
		}
		hid_free_enumeration(list);
		return found;
	}

	auto open(const DeviceInfo& info) -> std::unique_ptr<IHidDevice> override {
		hid_device* handle = hid_open_path(info.path.c_str());
		if (handle == nullptr) {
			return nullptr;
		}
		return std::make_unique<HidApiDevice>(handle);
	}

private:
	bool m_ready = false;
};

}

auto makeHidApiBackend() -> std::unique_ptr<IHidBackend> {
	return std::make_unique<HidApiBackend>();
}

}
