#include "dualsense_device.hpp"

#include <algorithm>
#include <cmath>

namespace dualsense {

namespace {

using input::InputKind;

// button codes are the bit index of hid::Button
constexpr i32 k_axis_base = 100;
constexpr i32 k_touch_base = 200;
constexpr i32 k_motion_base = 300;

enum Axis : i32 {
	axis_left_stick = k_axis_base,
	axis_right_stick,
	axis_left_x,
	axis_left_y,
	axis_right_x,
	axis_right_y,
	axis_left_trigger,
	axis_right_trigger,
	axis_battery,
};

enum Touch : i32 {
	touch_0 = k_touch_base,
	touch_1,
	touch_0_down,
	touch_1_down,
};

enum Motion : i32 {
	motion_gyro_x = k_motion_base,
	motion_gyro_y,
	motion_gyro_z,
	motion_accel_x,
	motion_accel_y,
	motion_accel_z,
};

struct ButtonName {
	const char* name;
	hid::Button button;
};

// clang-format off
constexpr std::array k_buttons {
	ButtonName {"cross", hid::button_cross},
	ButtonName {"circle", hid::button_circle},
	ButtonName {"square", hid::button_square},
	ButtonName {"triangle", hid::button_triangle},
	ButtonName {"l1", hid::button_l1},
	ButtonName {"r1", hid::button_r1},
	ButtonName {"l2_button", hid::button_l2},
	ButtonName {"r2_button", hid::button_r2},
	ButtonName {"l3", hid::button_l3},
	ButtonName {"r3", hid::button_r3},
	ButtonName {"create", hid::button_create},
	ButtonName {"options", hid::button_options},
	ButtonName {"ps", hid::button_ps},
	ButtonName {"touchpad_click", hid::button_touchpad},
	ButtonName {"mute", hid::button_mute},
	ButtonName {"dpad_up", hid::button_dpad_up},
	ButtonName {"dpad_right", hid::button_dpad_right},
	ButtonName {"dpad_down", hid::button_dpad_down},
	ButtonName {"dpad_left", hid::button_dpad_left},
	ButtonName {"left_fn", hid::button_left_fn},
	ButtonName {"right_fn", hid::button_right_fn},
	ButtonName {"left_paddle", hid::button_left_paddle},
	ButtonName {"right_paddle", hid::button_right_paddle},
};
// clang-format on

constexpr auto bitIndex(hid::Button button) -> i32 {
	i32 index = 0;
	for (u32 bit = button; bit > 1; bit >>= 1U) {
		++index;
	}
	return index;
}

auto touchPosition(const hid::TouchPoint& point) -> glm::vec2 {
	if (!point.down) {
		return {0.0F, 0.0F};
	}
	return {static_cast<f32>(point.x) / static_cast<f32>(hid::k_touch_width - 1),
	        static_cast<f32>(point.y) / static_cast<f32>(hid::k_touch_height - 1)};
}

}

DualSenseDevice::DualSenseDevice(DeviceManager& manager) : m_manager(manager) {
	for (const ButtonName& b : k_buttons) {
		m_codes.push_back({b.name, InputKind::button, bitIndex(b.button)});
	}
	m_codes.push_back({"left_stick", InputKind::axis2d, axis_left_stick});
	m_codes.push_back({"right_stick", InputKind::axis2d, axis_right_stick});
	m_codes.push_back({"left_x", InputKind::axis1d, axis_left_x});
	m_codes.push_back({"left_y", InputKind::axis1d, axis_left_y});
	m_codes.push_back({"right_x", InputKind::axis1d, axis_right_x});
	m_codes.push_back({"right_y", InputKind::axis1d, axis_right_y});
	m_codes.push_back({"left_trigger", InputKind::axis1d, axis_left_trigger});
	m_codes.push_back({"right_trigger", InputKind::axis1d, axis_right_trigger});
	m_codes.push_back({"battery", InputKind::axis1d, axis_battery});
	m_codes.push_back({"touchpad/0", InputKind::axis2d, touch_0});
	m_codes.push_back({"touchpad/1", InputKind::axis2d, touch_1});
	m_codes.push_back({"touchpad/0/down", InputKind::button, touch_0_down});
	m_codes.push_back({"touchpad/1/down", InputKind::button, touch_1_down});
	m_codes.push_back({"gyro_x", InputKind::axis1d, motion_gyro_x});
	m_codes.push_back({"gyro_y", InputKind::axis1d, motion_gyro_y});
	m_codes.push_back({"gyro_z", InputKind::axis1d, motion_gyro_z});
	m_codes.push_back({"accel_x", InputKind::axis1d, motion_accel_x});
	m_codes.push_back({"accel_y", InputKind::axis1d, motion_accel_y});
	m_codes.push_back({"accel_z", InputKind::axis1d, motion_accel_z});
}

auto DualSenseDevice::prefix() const -> std::string_view {
	return "dualsense";
}

auto DualSenseDevice::codes() const -> std::span<const input::CodeInfo> {
	return m_codes;
}

void DualSenseDevice::poll(input::InputFrame& frame) {
	m_polled = true;
	m_manager.pollInput();

	const Pad* pad = m_manager.active();
	if (pad == nullptr || !pad->hasInput()) {
		frame.connected(false);
		return;
	}
	frame.connected(true);

	const hid::InputState& in = pad->input();
	const hid::Calibration& cal = pad->calibration();

	for (const ButtonName& b : k_buttons) {
		frame.button(bitIndex(b.button), (in.buttons & b.button) != 0);
	}

	const f32 lx = hid::stickAxis(in.left_x);
	const f32 ly = hid::stickAxis(in.left_y);
	const f32 rx = hid::stickAxis(in.right_x);
	const f32 ry = hid::stickAxis(in.right_y);
	frame.axis2d(axis_left_stick, {lx, ly});
	frame.axis2d(axis_right_stick, {rx, ry});
	frame.axis(axis_left_x, lx);
	frame.axis(axis_left_y, ly);
	frame.axis(axis_right_x, rx);
	frame.axis(axis_right_y, ry);
	frame.axis(axis_left_trigger, static_cast<f32>(in.left_trigger) / 255.0F);
	frame.axis(axis_right_trigger, static_cast<f32>(in.right_trigger) / 255.0F);
	frame.axis(axis_battery, std::max(pad->battery(), 0.0F));

	frame.axis2d(touch_0, touchPosition(in.touch[0]));
	frame.axis2d(touch_1, touchPosition(in.touch[1]));
	frame.button(touch_0_down, in.touch[0].down);
	frame.button(touch_1_down, in.touch[1].down);

	for (usize i = 0; i < 3; ++i) {
		frame.axis(motion_gyro_x + static_cast<i32>(i), hid::gyroRadPerSecond(cal, i, in.gyro[i]));
		frame.axis(motion_accel_x + static_cast<i32>(i), hid::accelMetersPerSecond2(cal, i, in.accel[i]));
	}

	if (pad->wasUsed()) {
		frame.activity("controller, playstation");
	}
}

auto DualSenseDevice::consumePolled() noexcept -> bool {
	const bool polled = m_polled;
	m_polled = false;
	return polled;
}

}
