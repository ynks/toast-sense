#include "hid_report.hpp"

#include <algorithm>
#include <cmath>

namespace dualsense::hid {

namespace {

constexpr f32 k_pi = 3.14159265358979F;
constexpr f32 k_gravity = 9.80665F;
constexpr f32 k_gyro_res_per_deg_s = 1024.0F;    // the calibrated gyro is in 1/1024 degrees per second
constexpr f32 k_accel_res_per_g = 8192.0F;       // the calibrated accelerometer is in 1/8192 g

constexpr usize k_zones = 10;    // the travel of a trigger is split in ten zones

// offsets of the common block as in hid_report.hpp
constexpr usize o_flags0 = 0;
constexpr usize o_flags1 = 1;
constexpr usize o_motor_right = 2;
constexpr usize o_motor_left = 3;
constexpr usize o_mute_led = 8;
constexpr usize o_right_trigger = 10;
constexpr usize o_left_trigger = 21;
constexpr usize o_flags2 = 38;
constexpr usize o_lightbar_setup = 41;
constexpr usize o_player_leds = 43;
constexpr usize o_red = 44;
constexpr usize o_green = 45;
constexpr usize o_blue = 46;

constexpr u8 f0_rumble_emulation = 0x01;
constexpr u8 f0_use_rumble_not_haptics = 0x02;
constexpr u8 f0_right_trigger = 0x04;
constexpr u8 f0_left_trigger = 0x08;
constexpr u8 f1_mute_led = 0x01;
constexpr u8 f1_lightbar = 0x04;
constexpr u8 f1_player_leds = 0x10;
constexpr u8 f2_lightbar_setup = 0x02;
constexpr u8 f2_improved_rumble = 0x04;
constexpr u8 lightbar_setup_light_out = 0x02;

// 0x20 is the effect flag and the low bits pick the effect
constexpr u8 mode_off = 0x05;
constexpr u8 mode_feedback = 0x21;
constexpr u8 mode_bow = 0x22;
constexpr u8 mode_galloping = 0x23;
constexpr u8 mode_weapon = 0x25;
constexpr u8 mode_vibration = 0x26;
constexpr u8 mode_machine = 0x27;

auto clampTo(i32 value, i32 low, i32 high) -> i32 {
	return std::clamp(value, low, high);
}

void setZoneMask(TriggerBlock& block, u32 mask) {
	block[1] = static_cast<u8>(mask & 0xFFU);
	block[2] = static_cast<u8>((mask >> 8) & 0xFFU);
}

void packZoneStrengths(TriggerBlock& block, const std::array<i32, k_zones>& strengths) {
	u32 mask = 0;
	u32 packed = 0;
	for (usize zone = 0; zone < k_zones; ++zone) {
		if (strengths[zone] > 0) {
			mask |= 1U << zone;
			packed |= static_cast<u32>((strengths[zone] - 1) & 7) << (3U * zone);
		}
	}
	setZoneMask(block, mask);
	for (usize i = 0; i < 4; ++i) {
		block[3 + i] = static_cast<u8>((packed >> (8U * i)) & 0xFFU);
	}
}

auto offBlock() -> TriggerBlock {
	TriggerBlock block {};
	block[0] = mode_off;
	return block;
}

auto reflect(u32 reflected_crc_poly) -> std::array<u32, 256> {
	std::array<u32, 256> table {};
	for (u32 i = 0; i < 256; ++i) {
		u32 c = i;
		for (u32 k = 0; k < 8; ++k) {
			c = (c & 1U) != 0 ? (c >> 1U) ^ reflected_crc_poly : c >> 1U;
		}
		table[i] = c;
	}
	return table;
}

auto readLe16(std::span<const u8> data, usize offset) -> u16 {
	return static_cast<u16>(data[offset] | (data[offset + 1] << 8));
}

auto readLe32(std::span<const u8> data, usize offset) -> u32 {
	return static_cast<u32>(data[offset]) | (static_cast<u32>(data[offset + 1]) << 8) | (static_cast<u32>(data[offset + 2]) << 16) |
	       (static_cast<u32>(data[offset + 3]) << 24);
}

auto readTouch(std::span<const u8> common, usize offset) -> TouchPoint {
	TouchPoint point;
	const u8 contact = common[offset];
	point.down = (contact & 0x80U) == 0;
	point.id = contact & 0x7FU;
	point.x = static_cast<u16>(common[offset + 1] | ((common[offset + 2] & 0x0FU) << 8));
	point.y = static_cast<u16>((common[offset + 2] >> 4U) | (common[offset + 3] << 4U));
	return point;
}

void parseCommon(std::span<const u8> common, InputState& state) {
	state.left_x = common[0];
	state.left_y = common[1];
	state.right_x = common[2];
	state.right_y = common[3];
	state.left_trigger = common[4];
	state.right_trigger = common[5];

	const u8 b0 = common[7];
	const u8 b1 = common[8];
	const u8 b2 = common[9];

	u32 buttons = 0;
	const auto set = [&buttons](bool condition, Button bit) {
		if (condition) {
			buttons |= bit;
		}
	};
	set((b0 & 0x10U) != 0, button_square);
	set((b0 & 0x20U) != 0, button_cross);
	set((b0 & 0x40U) != 0, button_circle);
	set((b0 & 0x80U) != 0, button_triangle);
	set((b1 & 0x01U) != 0, button_l1);
	set((b1 & 0x02U) != 0, button_r1);
	set((b1 & 0x04U) != 0, button_l2);
	set((b1 & 0x08U) != 0, button_r2);
	set((b1 & 0x10U) != 0, button_create);
	set((b1 & 0x20U) != 0, button_options);
	set((b1 & 0x40U) != 0, button_l3);
	set((b1 & 0x80U) != 0, button_r3);
	set((b2 & 0x01U) != 0, button_ps);
	set((b2 & 0x02U) != 0, button_touchpad);
	set((b2 & 0x04U) != 0, button_mute);
	set((b2 & 0x10U) != 0, button_left_fn);
	set((b2 & 0x20U) != 0, button_right_fn);
	set((b2 & 0x40U) != 0, button_left_paddle);
	set((b2 & 0x80U) != 0, button_right_paddle);

	// hat is 0 north clockwise in 45 degree steps and 8 released
	const u8 hat = b0 & 0x0FU;
	set(hat == 7 || hat == 0 || hat == 1, button_dpad_up);
	set(hat >= 1 && hat <= 3, button_dpad_right);
	set(hat >= 3 && hat <= 5, button_dpad_down);
	set(hat >= 5 && hat <= 7, button_dpad_left);
	state.buttons = buttons;

	for (usize i = 0; i < 3; ++i) {
		state.gyro[i] = static_cast<i16>(readLe16(common, 15 + 2 * i));
		state.accel[i] = static_cast<i16>(readLe16(common, 21 + 2 * i));
	}
	state.sensor_timestamp = readLe32(common, 27);
	state.touch[0] = readTouch(common, 32);
	state.touch[1] = readTouch(common, 36);

	const u8 battery = common[52];
	state.battery_level = std::min<u8>(battery & 0x0FU, 10);
	switch (battery >> 4U) {
		case 0: state.battery_status = BatteryStatus::discharging; break;
		case 1: state.battery_status = BatteryStatus::charging; break;
		case 2: state.battery_status = BatteryStatus::full; break;
		default: state.battery_status = BatteryStatus::unknown; break;
	}
}

constexpr usize k_input_common_size = 53;

}

auto crc32(u8 seed, std::span<const u8> data) -> u32 {
	static const std::array<u32, 256> table = reflect(0xEDB88320U);
	u32 crc = 0xFFFFFFFFU;
	crc = table[(crc ^ seed) & 0xFFU] ^ (crc >> 8U);
	for (const u8 byte : data) {
		crc = table[(crc ^ byte) & 0xFFU] ^ (crc >> 8U);
	}
	return ~crc;
}

auto encodeTrigger(const TriggerEffect& effect) -> TriggerBlock {
	const i32 start = clampTo(effect.start, 0, 9);
	const i32 end = clampTo(effect.stop, 0, 9);
	const i32 strength = clampTo(effect.strength, 0, 8);
	const i32 strength2 = clampTo(effect.strength2, 0, 8);
	const i32 frequency = clampTo(effect.frequency, 0, 255);

	TriggerBlock block {};
	switch (effect.mode) {
		case TriggerMode::off: return offBlock();

		case TriggerMode::feedback: {
			if (strength == 0) {
				return offBlock();
			}
			std::array<i32, k_zones> zones {};
			for (i32 z = start; z < static_cast<i32>(k_zones); ++z) {
				zones[static_cast<usize>(z)] = strength;
			}
			block[0] = mode_feedback;
			packZoneStrengths(block, zones);
			return block;
		}

		case TriggerMode::slope: {
			if (strength == 0 || strength2 == 0) {
				return offBlock();
			}
			const i32 last = std::max(end, start + 1);
			std::array<i32, k_zones> zones {};
			for (i32 z = start; z < static_cast<i32>(k_zones); ++z) {
				const f32 t = z >= last ? 1.0F : static_cast<f32>(z - start) / static_cast<f32>(last - start);
				const i32 s = static_cast<i32>(std::lround(static_cast<f32>(strength) + t * static_cast<f32>(strength2 - strength)));
				zones[static_cast<usize>(z)] = clampTo(s, 1, 8);
			}
			block[0] = mode_feedback;
			packZoneStrengths(block, zones);
			return block;
		}

		case TriggerMode::weapon: {
			// weapon start 2..7 end start+1..8 strength is a byte
			if (strength == 0) {
				return offBlock();
			}
			const i32 s = clampTo(start, 2, 7);
			const i32 e = clampTo(end, s + 1, 8);
			block[0] = mode_weapon;
			setZoneMask(block, (1U << s) | (1U << e));
			block[3] = static_cast<u8>(strength - 1);
			return block;
		}

		case TriggerMode::vibration: {
			if (strength == 0 || frequency == 0) {
				return offBlock();
			}
			std::array<i32, k_zones> zones {};
			for (i32 z = start; z < static_cast<i32>(k_zones); ++z) {
				zones[static_cast<usize>(z)] = strength;
			}
			block[0] = mode_vibration;
			packZoneStrengths(block, zones);
			block[9] = static_cast<u8>(frequency);
			return block;
		}

		case TriggerMode::bow: {
			// bow start 0..7 end start+1..8 strengths are 3 bits each
			if (strength == 0 || strength2 == 0) {
				return offBlock();
			}
			const i32 s = clampTo(start, 0, 7);
			const i32 e = clampTo(end, s + 1, 8);
			block[0] = mode_bow;
			setZoneMask(block, (1U << s) | (1U << e));
			block[3] = static_cast<u8>(((strength - 1) & 7) | (((strength2 - 1) & 7) << 3));
			return block;
		}

		case TriggerMode::galloping: {
			// galloping feet are zones of the period
			if (frequency == 0) {
				return offBlock();
			}
			const i32 s = clampTo(start, 0, 8);
			const i32 e = clampTo(end, s + 1, 9);
			const i32 first = clampTo(effect.strength, 0, 6);
			const i32 second = clampTo(effect.strength2, first + 1, 7);
			block[0] = mode_galloping;
			setZoneMask(block, (1U << s) | (1U << e));
			block[3] = static_cast<u8>((first & 7) | ((second & 7) << 3));
			block[4] = static_cast<u8>(frequency);
			return block;
		}

		case TriggerMode::machine: {
			// machine amplitudes are 3 bits each in block[3]
			if (frequency == 0) {
				return offBlock();
			}
			const i32 s = clampTo(start, 0, 8);
			const i32 e = clampTo(end, s + 1, 9);
			const i32 a = clampTo(effect.strength, 0, 7);
			const i32 b = clampTo(effect.strength2, 0, 7);
			block[0] = mode_machine;
			setZoneMask(block, (1U << s) | (1U << e));
			block[3] = static_cast<u8>((a & 7) | ((b & 7) << 3));
			block[4] = static_cast<u8>(frequency);
			block[5] = static_cast<u8>(clampTo(effect.period, 0, 255));
			return block;
		}
	}
	return offBlock();
}

void writeCommon(std::span<u8, k_common_size> common, const OutputState& state, u32 dirty) {
	std::ranges::fill(common, u8 {0});

	u8 flags0 = 0;
	u8 flags1 = 0;
	u8 flags2 = 0;

	if ((dirty & dirty_rumble) != 0) {
		// same three bits the Linux driver sets for rumble
		flags0 |= f0_rumble_emulation | f0_use_rumble_not_haptics;
		flags2 |= f2_improved_rumble;
		common[o_motor_right] = state.motor_right;
		common[o_motor_left] = state.motor_left;
	}
	if ((dirty & dirty_right_trigger) != 0) {
		flags0 |= f0_right_trigger;
		std::ranges::copy(state.right_trigger, common.begin() + o_right_trigger);
	}
	if ((dirty & dirty_left_trigger) != 0) {
		flags0 |= f0_left_trigger;
		std::ranges::copy(state.left_trigger, common.begin() + o_left_trigger);
	}
	if ((dirty & dirty_mute_led) != 0) {
		flags1 |= f1_mute_led;
		common[o_mute_led] = state.mute_led;
	}
	if ((dirty & dirty_lightbar_setup) != 0) {
		flags2 |= f2_lightbar_setup;
		common[o_lightbar_setup] = lightbar_setup_light_out;
	}
	if ((dirty & dirty_lightbar) != 0) {
		flags1 |= f1_lightbar;
		common[o_red] = state.red;
		common[o_green] = state.green;
		common[o_blue] = state.blue;
	}
	if ((dirty & dirty_player_leds) != 0) {
		flags1 |= f1_player_leds;
		common[o_player_leds] = state.player_leds & 0x1FU;
	}

	common[o_flags0] = flags0;
	common[o_flags1] = flags1;
	common[o_flags2] = flags2;
}

auto buildUsbReport(const OutputState& state, u32 dirty) -> std::array<u8, k_usb_output_size> {
	std::array<u8, k_usb_output_size> report {};
	report[0] = k_usb_output_id;
	writeCommon(std::span<u8, k_common_size>(report.data() + 1, k_common_size), state, dirty);
	return report;
}

auto buildBluetoothReport(const OutputState& state, u32 dirty, u8 sequence) -> std::array<u8, k_bluetooth_output_size> {
	std::array<u8, k_bluetooth_output_size> report {};
	report[0] = k_bluetooth_output_id;
	report[1] = static_cast<u8>((sequence & 0x0FU) << 4U);
	report[2] = 0x10;    // the tag of the DualSense output reports
	writeCommon(std::span<u8, k_common_size>(report.data() + 3, k_common_size), state, dirty);

	const usize crc_offset = k_bluetooth_output_size - 4;
	const u32 crc = crc32(k_crc_seed_output, std::span<const u8>(report.data(), crc_offset));
	for (usize i = 0; i < 4; ++i) {
		report[crc_offset + i] = static_cast<u8>((crc >> (8U * i)) & 0xFFU);
	}
	return report;
}

auto parseInputReport(std::span<const u8> report) -> std::optional<InputState> {
	if (report.empty()) {
		return std::nullopt;
	}

	InputState state;
	if (report[0] == k_usb_input_id) {
		if (report.size() < 1 + k_input_common_size) {
			return std::nullopt;
		}
		parseCommon(report.subspan(1, k_input_common_size), state);
		return state;
	}

	if (report[0] == k_bluetooth_input_id) {
		if (report.size() < k_bluetooth_output_size) {
			return std::nullopt;
		}
		const usize crc_offset = k_bluetooth_output_size - 4;
		const u32 expected = readLe32(report, crc_offset);
		if (crc32(k_crc_seed_input, report.first(crc_offset)) != expected) {
			return std::nullopt;
		}
		parseCommon(report.subspan(2, k_input_common_size), state);
		return state;
	}
	return std::nullopt;
}

auto stickAxis(u8 raw) -> f32 {
	return std::clamp((static_cast<f32>(raw) - 128.0F) / 127.0F, -1.0F, 1.0F);
}

auto parseCalibration(std::span<const u8> feature) -> Calibration {
	Calibration c;
	if (feature.size() < 35 || feature[0] != k_calibration_feature_id) {
		return c;
	}
	const auto s16 = [&feature](usize offset) { return static_cast<i32>(static_cast<i16>(readLe16(feature, offset))); };

	// calibration order is biases then plus minus then speed then accel
	c.gyro_bias = {s16(1), s16(3), s16(5)};
	c.gyro_plus = {s16(7), s16(11), s16(15)};
	c.gyro_minus = {s16(9), s16(13), s16(17)};
	c.gyro_speed_plus = s16(19);
	c.gyro_speed_minus = s16(21);
	c.accel_plus = {s16(23), s16(27), s16(31)};
	c.accel_minus = {s16(25), s16(29), s16(33)};
	c.valid = true;
	return c;
}

auto gyroRadPerSecond(const Calibration& calibration, usize axis, i16 raw) -> f32 {
	constexpr f32 k_raw_per_deg_s = 16.0F;    // the nominal scale of the sensor when there is no calibration
	f32 degrees = static_cast<f32>(raw) / k_raw_per_deg_s;
	if (calibration.valid) {
		const i32 denominator = calibration.gyro_plus[axis] - calibration.gyro_minus[axis];
		if (denominator != 0) {
			const f32 numerator = static_cast<f32>(calibration.gyro_speed_plus + calibration.gyro_speed_minus) * k_gyro_res_per_deg_s;
			const f32 calibrated = numerator * static_cast<f32>(raw - calibration.gyro_bias[axis]) / static_cast<f32>(denominator);
			degrees = calibrated / k_gyro_res_per_deg_s;
		}
	}
	return degrees * (k_pi / 180.0F);
}

auto accelMetersPerSecond2(const Calibration& calibration, usize axis, i16 raw) -> f32 {
	f32 g = static_cast<f32>(raw) / k_accel_res_per_g;
	if (calibration.valid) {
		const i32 range = calibration.accel_plus[axis] - calibration.accel_minus[axis];
		if (range != 0) {
			const i32 bias = calibration.accel_plus[axis] - range / 2;
			const f32 calibrated = 2.0F * k_accel_res_per_g * static_cast<f32>(raw - bias) / static_cast<f32>(range);
			g = calibrated / k_accel_res_per_g;
		}
	}
	return g * k_gravity;
}

}
