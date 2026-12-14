/**
 * @file hid_report.hpp
 * @author nullptr Studios
 * @date 28 Nov 2026
 */

#pragma once

#include <dualsense/dualsense.hpp>

#include <toast/types.hpp>

#include <array>
#include <optional>
#include <span>

namespace dualsense::hid {

constexpr u16 k_vendor_sony = 0x054C;
constexpr u16 k_product_dualsense = 0x0CE6;
constexpr u16 k_product_edge = 0x0DF2;

constexpr usize k_usb_output_size = 63;
constexpr usize k_bluetooth_output_size = 78;
constexpr usize k_common_size = 47;

constexpr u8 k_usb_output_id = 0x02;
constexpr u8 k_bluetooth_output_id = 0x31;
constexpr u8 k_usb_input_id = 0x01;
constexpr u8 k_bluetooth_input_id = 0x31;
constexpr u8 k_calibration_feature_id = 0x05;

constexpr u8 k_crc_seed_output = 0xA2;
constexpr u8 k_crc_seed_input = 0xA1;

constexpr i32 k_touch_width = 1920;
constexpr i32 k_touch_height = 1080;

[[nodiscard]]
auto crc32(u8 seed, std::span<const u8> data) -> u32;

using TriggerBlock = std::array<u8, 11>;

[[nodiscard]]
auto encodeTrigger(const TriggerEffect& effect) -> TriggerBlock;

struct OutputState {
	u8 motor_left = 0;
	u8 motor_right = 0;
	u8 red = 0;
	u8 green = 0;
	u8 blue = 0;
	u8 player_leds = 0;
	u8 mute_led = 0;
	TriggerBlock left_trigger {};
	TriggerBlock right_trigger {};
};

enum Dirty : u32 {
	dirty_none = 0,
	dirty_rumble = 1U << 0,
	dirty_lightbar = 1U << 1,
	dirty_player_leds = 1U << 2,
	dirty_mute_led = 1U << 3,
	dirty_left_trigger = 1U << 4,
	dirty_right_trigger = 1U << 5,
	dirty_lightbar_setup = 1U << 6,
};

void writeCommon(std::span<u8, k_common_size> common, const OutputState& state, u32 dirty);

[[nodiscard]]
auto buildUsbReport(const OutputState& state, u32 dirty) -> std::array<u8, k_usb_output_size>;

[[nodiscard]]
auto buildBluetoothReport(const OutputState& state, u32 dirty, u8 sequence) -> std::array<u8, k_bluetooth_output_size>;

enum Button : u32 {
	button_square = 1U << 0,
	button_cross = 1U << 1,
	button_circle = 1U << 2,
	button_triangle = 1U << 3,
	button_l1 = 1U << 4,
	button_r1 = 1U << 5,
	button_l2 = 1U << 6,
	button_r2 = 1U << 7,
	button_create = 1U << 8,
	button_options = 1U << 9,
	button_l3 = 1U << 10,
	button_r3 = 1U << 11,
	button_ps = 1U << 12,
	button_touchpad = 1U << 13,
	button_mute = 1U << 14,
	button_dpad_up = 1U << 15,
	button_dpad_right = 1U << 16,
	button_dpad_down = 1U << 17,
	button_dpad_left = 1U << 18,
	button_left_fn = 1U << 19,
	button_right_fn = 1U << 20,
	button_left_paddle = 1U << 21,
	button_right_paddle = 1U << 22,
};

struct TouchPoint {
	bool down = false;
	u8 id = 0;
	u16 x = 0;
	u16 y = 0;
};

enum class BatteryStatus : u8 {
	discharging,
	charging,
	full,
	unknown,
};

struct InputState {
	u8 left_x = 128;
	u8 left_y = 128;
	u8 right_x = 128;
	u8 right_y = 128;
	u8 left_trigger = 0;
	u8 right_trigger = 0;
	u32 buttons = 0;
	std::array<i16, 3> gyro {};
	std::array<i16, 3> accel {};
	std::array<TouchPoint, 2> touch {};
	u8 battery_level = 0;
	BatteryStatus battery_status = BatteryStatus::unknown;
	u32 sensor_timestamp = 0;
};

[[nodiscard]]
auto parseInputReport(std::span<const u8> report) -> std::optional<InputState>;

[[nodiscard]]
auto stickAxis(u8 raw) -> f32;

struct Calibration {
	std::array<i32, 3> gyro_bias {};
	std::array<i32, 3> gyro_plus {1, 1, 1};
	std::array<i32, 3> gyro_minus {-1, -1, -1};
	i32 gyro_speed_plus = 0;
	i32 gyro_speed_minus = 0;
	std::array<i32, 3> accel_plus {1, 1, 1};
	std::array<i32, 3> accel_minus {-1, -1, -1};
	bool valid = false;
};

[[nodiscard]]
auto parseCalibration(std::span<const u8> feature) -> Calibration;

[[nodiscard]]
auto gyroRadPerSecond(const Calibration& calibration, usize axis, i16 raw) -> f32;

[[nodiscard]]
auto accelMetersPerSecond2(const Calibration& calibration, usize axis, i16 raw) -> f32;

}
