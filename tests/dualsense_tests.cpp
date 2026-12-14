#include "test_registry.hpp"

#include <dualsense/device_manager.hpp>
#include <dualsense/dualsense_device.hpp>
#include <dualsense/dualsense_haptics.hpp>
#include <dualsense/haptic_mixer.hpp>
#include <dualsense/hid_report.hpp>
#include <dualsense/pad.hpp>

#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <vector>

namespace {

using namespace dualsense;

auto referenceCrc(const std::vector<u8>& bytes) -> u32 {
	u32 c = 0xFFFFFFFFU;
	for (const u8 b : bytes) {
		c ^= b;
		for (int i = 0; i < 8; ++i) {
			c = (c & 1U) != 0 ? (c >> 1U) ^ 0xEDB88320U : c >> 1U;
		}
	}
	return ~c;
}

auto near(f32 a, f32 b, f32 eps = 1e-4F) -> bool {
	return std::abs(a - b) <= eps;
}

// a fake HID world

struct FakeState {
	std::deque<std::vector<u8>> inputs;
	std::vector<std::vector<u8>> writes;
	std::vector<u8> feature;
	bool gone = false;
};

struct FakeWorld {
	std::vector<hid::DeviceInfo> present;
	std::map<std::string, std::shared_ptr<FakeState>> states;
	int enumerations = 0;
	int refuse_open = 0;
};

class FakeDevice final : public hid::IHidDevice {
public:
	explicit FakeDevice(std::shared_ptr<FakeState> state) : m_state(std::move(state)) { }

	auto read(std::span<u8> buffer) -> i32 override {
		if (m_state->gone) {
			return -1;
		}
		if (m_state->inputs.empty()) {
			return 0;
		}
		const std::vector<u8> report = m_state->inputs.front();
		m_state->inputs.pop_front();
		std::copy(report.begin(), report.end(), buffer.begin());
		return static_cast<i32>(report.size());
	}

	auto write(std::span<const u8> report) -> i32 override {
		if (m_state->gone) {
			return -1;
		}
		m_state->writes.emplace_back(report.begin(), report.end());
		return static_cast<i32>(report.size());
	}

	auto getFeature(std::span<u8> buffer) -> i32 override {
		std::copy(m_state->feature.begin(), m_state->feature.end(), buffer.begin());
		return static_cast<i32>(m_state->feature.size());
	}

private:
	std::shared_ptr<FakeState> m_state;
};

class FakeBackend final : public hid::IHidBackend {
public:
	explicit FakeBackend(std::shared_ptr<FakeWorld> world) : m_world(std::move(world)) { }

	auto enumerate() -> std::vector<hid::DeviceInfo> override {
		++m_world->enumerations;
		return m_world->present;
	}

	auto open(const hid::DeviceInfo& info) -> std::unique_ptr<hid::IHidDevice> override {
		if (m_world->refuse_open > 0) {
			--m_world->refuse_open;
			return nullptr;
		}
		auto& state = m_world->states[info.path];
		if (!state) {
			state = std::make_shared<FakeState>();
		}
		return std::make_unique<FakeDevice>(state);
	}

private:
	std::shared_ptr<FakeWorld> m_world;
};

auto usbInfo(const char* path = "usb0") -> hid::DeviceInfo {
	hid::DeviceInfo info;
	info.path = path;
	info.product = hid::k_product_dualsense;
	info.transport = hid::Transport::usb;
	return info;
}

auto btInfo(const char* path = "bt0") -> hid::DeviceInfo {
	hid::DeviceInfo info = usbInfo(path);
	info.transport = hid::Transport::bluetooth;
	return info;
}

auto usbInput(u8 lx, u8 ly, u8 l2, u8 buttons0, u8 buttons1, u8 buttons2) -> std::vector<u8> {
	std::vector<u8> report(64, 0);
	report[0] = hid::k_usb_input_id;
	report[1] = lx;
	report[2] = ly;
	report[3] = 128;
	report[4] = 128;
	report[5] = l2;
	report[8] = buttons0;
	report[9] = buttons1;
	report[10] = buttons2;
	return report;
}

auto btInput(const std::vector<std::pair<usize, u8>>& common) -> std::vector<u8> {
	std::vector<u8> report(78, 0);
	report[0] = 0x31;
	for (usize i = 0; i < 4; ++i) {
		report[2 + i] = 128;    // sticks centered
	}
	report[2 + 7] = 0x08;    // hat released
	report[2 + 32] = 0x80;    // no finger
	report[2 + 36] = 0x80;
	for (usize i = 0; i < 4; ++i) {
		report[2 + i] = 128;
	}
	report[2 + 7] = 0x08;
	for (const auto& [offset, value] : common) {
		report[2 + offset] = value;
	}
	std::vector<u8> seeded {0xA1};
	seeded.insert(seeded.end(), report.begin(), report.begin() + 74);
	const u32 crc = referenceCrc(seeded);
	for (int i = 0; i < 4; ++i) {
		report[74 + i] = static_cast<u8>((crc >> (8 * i)) & 0xFF);
	}
	return report;
}

auto after(Clock::time_point base, int ms) -> Clock::time_point {
	return base + std::chrono::milliseconds(ms);
}

// crc and reports

SENSE_TEST("crc32 matches the reference", crc) {
	const std::vector<u8> data {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
	std::vector<u8> all {0xA2};
	all.insert(all.end(), data.begin(), data.end());
	CHECK(hid::crc32(0xA2, data) == referenceCrc(all));

	const std::vector<u8> check {'2', '3', '4', '5', '6', '7', '8', '9'};
	CHECK(hid::crc32('1', check) == 0xCBF43926U);
}

SENSE_TEST("usb output report layout", usb_report) {
	hid::OutputState state;
	state.red = 10;
	state.green = 20;
	state.blue = 30;
	state.player_leds = 0b100;
	state.motor_left = 200;
	state.motor_right = 100;
	const auto report = hid::buildUsbReport(state, hid::dirty_lightbar | hid::dirty_player_leds | hid::dirty_rumble);

	CHECK(report.size() == 63);
	CHECK(report[0] == 0x02);
	const u8* c = report.data() + 1;    // the common block
	CHECK((c[0] & 0x03) == 0x03);
	CHECK((c[0] & 0x0C) == 0);          // triggers not valid
	CHECK((c[1] & 0x04) != 0);          // lightbar valid
	CHECK((c[1] & 0x10) != 0);          // player leds valid
	CHECK((c[1] & 0x01) == 0);          // mute led not valid
	CHECK((c[38] & 0x04) != 0);         // improved rumble
	CHECK(c[2] == 100);                 // right motor
	CHECK(c[3] == 200);                 // left motor
	CHECK(c[43] == 0b100);
	CHECK(c[44] == 10 && c[45] == 20 && c[46] == 30);
}

SENSE_TEST("only the dirty parts are valid", valid_bits) {
	hid::OutputState state;
	state.red = 255;
	const auto report = hid::buildUsbReport(state, hid::dirty_lightbar);
	const u8* c = report.data() + 1;
	CHECK(c[0] == 0);
	CHECK(c[1] == 0x04);
	CHECK(c[38] == 0);

	const auto setup = hid::buildUsbReport(state, hid::dirty_lightbar_setup);
	CHECK((setup[1 + 38] & 0x02) != 0);
	CHECK(setup[1 + 41] == 0x02);
}

SENSE_TEST("trigger effects go to the right offsets", trigger_offsets) {
	hid::OutputState state;
	state.right_trigger = hid::encodeTrigger({.mode = TriggerMode::weapon, .start = 2, .stop = 5, .strength = 6});
	state.left_trigger = hid::encodeTrigger({.mode = TriggerMode::feedback, .start = 3, .strength = 4});
	const auto report = hid::buildUsbReport(state, hid::dirty_left_trigger | hid::dirty_right_trigger);
	const u8* c = report.data() + 1;
	CHECK((c[0] & 0x0C) == 0x0C);
	CHECK(c[10] == 0x25);
	CHECK(c[21] == 0x21);
}

SENSE_TEST("bluetooth output report has sequence, tag and a valid crc", bt_report) {
	hid::OutputState state;
	state.blue = 77;
	const auto report = hid::buildBluetoothReport(state, hid::dirty_lightbar, 0x1B);    // only the low nibble counts

	CHECK(report.size() == 78);
	CHECK(report[0] == 0x31);
	CHECK(report[1] == 0xB0);
	CHECK(report[2] == 0x10);
	CHECK((report[3 + 1] & 0x04) != 0);    // the common block starts at 3
	CHECK(report[3 + 46] == 77);

	std::vector<u8> seeded {0xA2};
	seeded.insert(seeded.end(), report.begin(), report.begin() + 74);
	const u32 expected = referenceCrc(seeded);
	const u32 stored = report[74] | (report[75] << 8) | (report[76] << 16) | (static_cast<u32>(report[77]) << 24);
	CHECK(stored == expected);

	state.blue = 78;
	const auto other = hid::buildBluetoothReport(state, hid::dirty_lightbar, 0x1B);
	CHECK(other[74] != report[74] || other[75] != report[75] || other[76] != report[76] || other[77] != report[77]);
}

// trigger effects

SENSE_TEST("trigger effect encodings", trigger_encoding) {
	// off
	CHECK(hid::encodeTrigger({})[0] == 0x05);

	auto block = hid::encodeTrigger({.mode = TriggerMode::feedback, .start = 0, .strength = 8});
	CHECK(block[0] == 0x21);
	CHECK(block[1] == 0xFF && block[2] == 0x03);
	CHECK(block[3] == 0xFF && block[4] == 0xFF && block[5] == 0xFF && block[6] == 0x3F);

	block = hid::encodeTrigger({.mode = TriggerMode::feedback, .start = 4, .strength = 1});
	CHECK(block[1] == 0xF0 && block[2] == 0x03);
	CHECK(block[3] == 0 && block[4] == 0 && block[5] == 0 && block[6] == 0);

	// strength 0 is off
	CHECK(hid::encodeTrigger({.mode = TriggerMode::feedback, .start = 4, .strength = 0})[0] == 0x05);

	block = hid::encodeTrigger({.mode = TriggerMode::weapon, .start = 0, .stop = 20, .strength = 9});
	CHECK(block[0] == 0x25);
	CHECK(block[1] == 0x04 && block[2] == 0x01);    // zones 2 and 8
	CHECK(block[3] == 7);

	block = hid::encodeTrigger({.mode = TriggerMode::vibration, .start = 5, .strength = 3, .frequency = 40});
	CHECK(block[0] == 0x26);
	CHECK(block[1] == 0xE0 && block[2] == 0x03);
	CHECK(block[9] == 40);
	CHECK(hid::encodeTrigger({.mode = TriggerMode::vibration, .start = 5, .strength = 3, .frequency = 0})[0] == 0x05);

	// bow
	block = hid::encodeTrigger({.mode = TriggerMode::bow, .start = 1, .stop = 4, .strength = 5, .strength2 = 2});
	CHECK(block[0] == 0x22);
	CHECK(block[1] == ((1 << 1) | (1 << 4)));
	CHECK(block[3] == (4 | (1 << 3)));

	// galloping
	block = hid::encodeTrigger({.mode = TriggerMode::galloping, .start = 0, .stop = 9, .strength = 2, .strength2 = 5, .frequency = 30});
	CHECK(block[0] == 0x23);
	CHECK(block[3] == (2 | (5 << 3)));
	CHECK(block[4] == 30);

	// machine
	block = hid::encodeTrigger({.mode = TriggerMode::machine, .start = 1, .stop = 8, .strength = 3, .strength2 = 7, .frequency = 50, .period = 12});
	CHECK(block[0] == 0x27);
	CHECK(block[3] == (3 | (7 << 3)));
	CHECK(block[4] == 50 && block[5] == 12);
}

SENSE_TEST("slope interpolates the strength", trigger_slope) {
	const auto block = hid::encodeTrigger({.mode = TriggerMode::slope, .start = 0, .stop = 4, .strength = 2, .strength2 = 6});
	CHECK(block[0] == 0x21);
	const u32 packed = block[3] | (block[4] << 8) | (block[5] << 16) | (static_cast<u32>(block[6]) << 24);
	const auto at = [packed](int zone) { return static_cast<int>((packed >> (3 * zone)) & 7U) + 1; };
	CHECK(at(0) == 2);
	CHECK(at(1) == 3);
	CHECK(at(2) == 4);
	CHECK(at(3) == 5);
	CHECK(at(4) == 6);
	CHECK(at(9) == 6);
}

// input reports

SENSE_TEST("usb input report parses", usb_input) {
	std::vector<u8> report = usbInput(255, 0, 200, 0x20 | 0x02, 0x01 | 0x80, 0x01 | 0x04);
	report[16] = 0x34;
	report[17] = 0x12;
	report[33] = 5;
	report[34] = 0xAB;
	report[35] = static_cast<u8>(0x03 | ((0x2CD & 0x0F) << 4));
	report[36] = static_cast<u8>(0x2CD >> 4);
	report[37] = 0x80;    // finger 1 up
	report[53] = 0x15;

	const auto state = hid::parseInputReport(report);
	CHECK(state.has_value());
	CHECK(state->left_x == 255 && state->left_y == 0 && state->left_trigger == 200);
	CHECK((state->buttons & hid::button_cross) != 0);
	CHECK((state->buttons & hid::button_dpad_right) != 0);
	CHECK((state->buttons & hid::button_dpad_up) == 0);
	CHECK((state->buttons & hid::button_l1) != 0 && (state->buttons & hid::button_r3) != 0);
	CHECK((state->buttons & hid::button_ps) != 0 && (state->buttons & hid::button_mute) != 0);
	CHECK((state->buttons & hid::button_circle) == 0);
	CHECK(state->gyro[0] == 0x1234);
	CHECK(state->touch[0].down && state->touch[0].id == 5 && state->touch[0].x == 0x3AB && state->touch[0].y == 0x2CD);
	CHECK(!state->touch[1].down);
	CHECK(state->battery_level == 5 && state->battery_status == hid::BatteryStatus::charging);
	CHECK(near(hid::stickAxis(255), 1.0F) && near(hid::stickAxis(128), 0.0F) && near(hid::stickAxis(0), -1.0F));
}

SENSE_TEST("hat gives the diagonals", hat) {
	const auto parse = [](u8 value) { return *hid::parseInputReport(usbInput(128, 128, 0, value, 0, 0)); };
	CHECK(parse(0).buttons == hid::button_dpad_up);
	CHECK(parse(1).buttons == (hid::button_dpad_up | hid::button_dpad_right));
	CHECK(parse(5).buttons == (hid::button_dpad_down | hid::button_dpad_left));
	CHECK(parse(8).buttons == 0);
}

SENSE_TEST("bluetooth input report checks its crc", bt_input) {
	std::vector<u8> report = btInput({{0, 77}});
	const auto state = hid::parseInputReport(report);
	CHECK(state.has_value() && state->left_x == 77);

	report[10] ^= 0xFF;    // corrupt it
	CHECK(!hid::parseInputReport(report).has_value());

	CHECK(!hid::parseInputReport(std::vector<u8>(10, 0)).has_value());
	CHECK(!hid::parseInputReport(std::vector<u8> {0x7F, 0, 0}).has_value());
}

SENSE_TEST("calibration scales the sensors", calibration) {
	std::vector<u8> feature(41, 0);
	feature[0] = 0x05;
	const auto put = [&feature](usize at, i16 value) {
		feature[at] = static_cast<u8>(value & 0xFF);
		feature[at + 1] = static_cast<u8>((value >> 8) & 0xFF);
	};
	put(1, 10);    // pitch bias
	put(7, 8000);
	put(9, -8000);    // pitch plus and minus
	put(19, 540);
	put(21, 540);    // speed
	put(23, 8192);
	put(25, -8192);    // accel x plus and minus

	const hid::Calibration cal = hid::parseCalibration(feature);
	CHECK(cal.valid);
	CHECK(cal.gyro_bias[0] == 10);
	// raw == bias is no rotation
	CHECK(near(hid::gyroRadPerSecond(cal, 0, 10), 0.0F));
	CHECK(near(hid::gyroRadPerSecond(cal, 0, 8010), 540.0F * 3.14159265F / 180.0F, 1e-2F));
	CHECK(near(hid::accelMetersPerSecond2(cal, 0, 8192), 9.80665F, 1e-2F));

	const hid::Calibration none = hid::parseCalibration(std::vector<u8> {});
	CHECK(!none.valid);
	CHECK(near(hid::accelMetersPerSecond2(none, 0, 8192), 9.80665F, 1e-3F));
}

// the pad on a fake device

SENSE_TEST("pad reads input and sends one report for many changes", pad_io) {
	auto state = std::make_shared<FakeState>();
	state->inputs.push_back(usbInput(128, 128, 0, 0x20, 0, 0));    // cross
	state->inputs.push_back(usbInput(255, 128, 255, 0x20, 0, 0));
	Pad pad(1, usbInfo(), std::make_unique<FakeDevice>(state));

	CHECK(pad.poll() == 2);
	CHECK(pad.hasInput() && pad.input().left_x == 255);
	CHECK(pad.wasUsed());
	CHECK(pad.poll() == 0);
	CHECK(!pad.wasUsed());

	const auto t0 = Clock::now();
	pad.output().red = 1;
	pad.mark(hid::dirty_lightbar);
	pad.output().player_leds = 4;
	pad.mark(hid::dirty_player_leds);
	CHECK(pad.flush(t0));
	CHECK(state->writes.size() == 1);
	CHECK(state->writes[0].size() == 63 && state->writes[0][0] == 0x02);

	CHECK(!pad.flush(after(t0, 100)));
	pad.mark(hid::dirty_lightbar);
	CHECK(!pad.flush(after(t0, 1)));
	CHECK(pad.flush(after(t0, 200)));
	CHECK(state->writes.size() == 2);
}

SENSE_TEST("rumble runs out", pad_rumble) {
	auto state = std::make_shared<FakeState>();
	Pad pad(1, usbInfo(), std::make_unique<FakeDevice>(state));
	const auto t0 = Clock::now();

	pad.rumble(1.0F, 0.5F, 100, t0);
	CHECK(pad.flush(t0));
	const auto on = state->writes.back();
	CHECK(on[1 + 3] == 255 && on[1 + 2] == 128);

	CHECK(!pad.flush(after(t0, 50)));    // still running
	CHECK(pad.flush(after(t0, 150)));
	const auto off = state->writes.back();
	CHECK(off[1 + 3] == 0 && off[1 + 2] == 0);
	CHECK((off[1] & 0x01) != 0);         // and the rumble bits are valid so the zeros are taken
}

SENSE_TEST("bluetooth pad counts its sequence", pad_bluetooth) {
	auto state = std::make_shared<FakeState>();
	Pad pad(1, btInfo(), std::make_unique<FakeDevice>(state));
	const auto t0 = Clock::now();
	for (int i = 0; i < 3; ++i) {
		pad.mark(hid::dirty_lightbar);
		CHECK(pad.flush(after(t0, i * 20)));
	}
	CHECK(state->writes.size() == 3);
	for (usize i = 0; i < 3; ++i) {
		CHECK(state->writes[i].size() == 78 && state->writes[i][0] == 0x31);
		CHECK(static_cast<usize>(state->writes[i][1] >> 4) == i);
	}
}

SENSE_TEST("a pad that is unplugged is lost", pad_lost) {
	auto state = std::make_shared<FakeState>();
	Pad pad(1, usbInfo(), std::make_unique<FakeDevice>(state));
	CHECK(!pad.lost());
	state->gone = true;
	pad.poll();
	CHECK(pad.lost());
	CHECK(!pad.flush(Clock::now()));
}

SENSE_TEST("a pad is left quiet when it closes", pad_quiet) {
	auto state = std::make_shared<FakeState>();
	{
		Pad pad(1, usbInfo(), std::make_unique<FakeDevice>(state));
		pad.output().right_trigger = hid::encodeTrigger({.mode = TriggerMode::weapon, .start = 2, .stop = 5, .strength = 6});
		pad.rumble(1.0F, 1.0F, 1000, Clock::now());
	}
	CHECK(state->writes.size() == 1);
	const auto last = state->writes.back();
	CHECK(last[1 + 2] == 0 && last[1 + 3] == 0);
	CHECK(last[1 + 10] == 0x05);    // the right trigger is free again
	CHECK((last[1] & 0x04) != 0);
}

// the manager

SENSE_TEST("no controller: nothing happens and nothing fails", manager_none) {
	auto world = std::make_shared<FakeWorld>();
	DeviceManager manager(std::make_unique<FakeBackend>(world));
	manager.refresh(Clock::now(), true);
	CHECK(manager.count() == 0);
	CHECK(manager.active() == nullptr);
	CHECK(!isConnected() && deviceCount() == 0);
	setLightbar(1, 0, 0);
	setPlayerLeds(3);
	setTriggerEffect(Side::right, {.mode = TriggerMode::weapon, .start = 2, .stop = 5, .strength = 6});
	clearTriggerEffects();
	CHECK(battery() < 0.0F);
	manager.pollInput();
	manager.flush(Clock::now());
}

SENSE_TEST("a controller that connects later gets what the game asked for", manager_sticky) {
	auto world = std::make_shared<FakeWorld>();
	DeviceManager manager(std::make_unique<FakeBackend>(world));
	manager.setDefaultLightbar({0.0F, 0.0F, 1.0F});
	const auto t0 = Clock::now();
	manager.refresh(t0, true);
	CHECK(manager.count() == 0);

	setLightbar(1.0F, 0.0F, 0.0F);
	setTriggerEffect(Side::left, {.mode = TriggerMode::feedback, .start = 0, .strength = 8});

	world->present.push_back(usbInfo());
	manager.refresh(after(t0, 2000));
	CHECK(manager.count() == 1);
	CHECK(isConnected() && deviceCount() == 1);
	manager.flush(after(t0, 2000));

	const auto& state = world->states["usb0"];
	CHECK(state->writes.size() == 1);
	const u8* c = state->writes[0].data() + 1;
	CHECK(c[44] == 255 && c[45] == 0 && c[46] == 0);
	CHECK(c[21] == 0x21);                               // left trigger
	CHECK(c[10] == 0x05);                               // right trigger free
	CHECK(c[43] == 0b00100);                            // player 1
	CHECK((c[38] & 0x02) != 0 && c[41] == 0x02);        // lightbar setup
}

SENSE_TEST("the default lightbar paints a new controller", manager_default_color) {
	auto world = std::make_shared<FakeWorld>();
	world->present.push_back(usbInfo());
	DeviceManager manager(std::make_unique<FakeBackend>(world));
	manager.setDefaultLightbar({0.0F, 1.0F, 0.0F});
	const auto t0 = Clock::now();
	manager.refresh(t0, true);
	manager.flush(t0);
	const u8* c = world->states["usb0"]->writes.at(0).data() + 1;
	CHECK(c[44] == 0 && c[45] == 255 && c[46] == 0);

	// a new default repaints while the game has not chosen
	manager.setDefaultLightbar({1.0F, 0.0F, 0.0F});
	manager.flush(after(t0, 50));
	const u8* d = world->states["usb0"]->writes.back().data() + 1;
	CHECK(d[44] == 255 && d[45] == 0);
}

SENSE_TEST("unplugging drops the controller and replugging opens it again", manager_hotplug) {
	auto world = std::make_shared<FakeWorld>();
	world->present.push_back(usbInfo());
	DeviceManager manager(std::make_unique<FakeBackend>(world));
	i32 notified = -1;
	manager.onCountChanged([&notified](i32 count) { notified = count; });
	const auto t0 = Clock::now();
	manager.refresh(t0, true);
	CHECK(manager.count() == 1 && notified == 1);

	world->states["usb0"]->gone = true;
	world->present.clear();
	manager.pollInput();
	manager.refresh(after(t0, 100));
	CHECK(manager.count() == 0 && notified == 0);

	world->present.push_back(usbInfo());
	world->states.clear();
	manager.refresh(after(t0, 3000));
	CHECK(manager.count() == 1 && notified == 1);
	CHECK(manager.active()->id() == 2);    // ids are not reused
}

SENSE_TEST("enumeration is throttled", manager_throttle) {
	auto world = std::make_shared<FakeWorld>();
	DeviceManager manager(std::make_unique<FakeBackend>(world));
	const auto t0 = Clock::now();
	manager.refresh(t0);
	manager.refresh(after(t0, 100));
	manager.refresh(after(t0, 900));
	CHECK(world->enumerations == 1);
	manager.refresh(after(t0, 1100));
	CHECK(world->enumerations == 2);
}

SENSE_TEST("a controller that can not be opened is tried again after it was away", manager_open_fails) {
	auto world = std::make_shared<FakeWorld>();
	world->present.push_back(usbInfo());
	world->refuse_open = 1;
	DeviceManager manager(std::make_unique<FakeBackend>(world));
	const auto t0 = Clock::now();
	manager.refresh(t0, true);
	CHECK(manager.count() == 0);
	manager.refresh(after(t0, 1500), true);
	CHECK(manager.count() == 0);
	world->present.clear();
	manager.refresh(after(t0, 3000), true);
	world->present.push_back(usbInfo());
	manager.refresh(after(t0, 4500), true);
	CHECK(manager.count() == 1);
}

SENSE_TEST("disabled releases the controllers", manager_disabled) {
	auto world = std::make_shared<FakeWorld>();
	world->present.push_back(usbInfo());
	DeviceManager manager(std::make_unique<FakeBackend>(world));
	const auto t0 = Clock::now();
	manager.refresh(t0, true);
	CHECK(manager.count() == 1);
	manager.setEnabled(false);
	CHECK(manager.count() == 0);
	manager.refresh(after(t0, 5000), true);
	CHECK(manager.count() == 0);
	manager.setEnabled(true);
	manager.refresh(after(t0, 6000), true);
	CHECK(manager.count() == 1);
}

SENSE_TEST("the pad that was used last is the active one", manager_active) {
	auto world = std::make_shared<FakeWorld>();
	world->present.push_back(usbInfo("usb0"));
	world->present.push_back(btInfo("bt0"));
	DeviceManager manager(std::make_unique<FakeBackend>(world));
	manager.refresh(Clock::now(), true);
	CHECK(manager.count() == 2);
	CHECK(manager.active()->id() == 1);
	CHECK(manager.hasUsbPad());

	world->states["bt0"]->inputs.push_back(btInput({}));    // nothing pressed
	manager.pollInput();
	CHECK(manager.active()->id() == 1);

	world->states["bt0"]->inputs.push_back(btInput({{7, 0x28}}));    // cross
	manager.pollInput();
	CHECK(manager.active()->id() == 2);
}

// the provider

SENSE_TEST("the provider writes the frame", provider) {
	auto world = std::make_shared<FakeWorld>();
	world->present.push_back(usbInfo());
	DeviceManager manager(std::make_unique<FakeBackend>(world));
	const auto t0 = Clock::now();
	manager.refresh(t0, true);

	DualSenseDevice device(manager);
	CHECK(device.prefix() == "dualsense");

	const auto code = [&device](std::string_view name) {
		const auto info = device.resolve(name);
		CHECK(info.has_value());
		return info->code;
	};
	CHECK(device.resolve("touchpad/0").has_value());
	CHECK(device.resolve("cross")->kind == input::InputKind::button);
	CHECK(device.resolve("left_stick")->kind == input::InputKind::axis2d);
	CHECK(!device.resolve("nonexistent").has_value());

	input::InputFrame frame;
	device.poll(frame);
	CHECK(!frame.isConnected());

	std::vector<u8> report = usbInput(255, 128, 255, 0x20, 0, 0x04);
	report[33] = 0;                                                      // finger 0 down at the middle
	report[34] = 0xBF;
	report[35] = static_cast<u8>(0x03 | ((0x21C & 0x0F) << 4));
	report[36] = static_cast<u8>(0x21C >> 4);
	report[37] = 0x80;
	world->states["usb0"]->inputs.push_back(report);

	frame.clear();
	device.poll(frame);
	CHECK(frame.isConnected());
	CHECK(frame.hadActivity());
	CHECK(frame.find(code("cross"))->scalar == 1.0F);
	CHECK(frame.find(code("circle"))->scalar == 0.0F);
	CHECK(frame.find(code("mute"))->scalar == 1.0F);
	CHECK(near(frame.find(code("left_trigger"))->scalar, 1.0F));
	CHECK(frame.find(code("left_stick"))->is_vector);
	CHECK(near(frame.find(code("left_stick"))->vector.x, 1.0F));
	const glm::vec2 finger = frame.find(code("touchpad/0"))->vector;
	CHECK(near(finger.x, 959.0F / 1919.0F, 2e-3F) && near(finger.y, 540.0F / 1079.0F, 2e-3F));
	CHECK(frame.find(code("touchpad/0/down"))->scalar == 1.0F);
	CHECK(frame.find(code("touchpad/1/down"))->scalar == 0.0F);

	world->states["usb0"]->gone = true;
	frame.clear();
	device.poll(frame);
	manager.refresh(after(t0, 1000));
	frame.clear();
	device.poll(frame);
	CHECK(!frame.isConnected());
}

// the mixer

SENSE_TEST("the synthesizer draws the envelope", synth) {
	SynthParams p;
	p.waveform = Waveform::square;
	p.frequency = 100.0F;
	p.frequency_end = 100.0F;
	p.duration = 0.1F;
	p.attack = 0.01F;
	p.release = 0.01F;
	const auto samples = synthesize(p);
	CHECK(samples.size() == 4800);
	CHECK(samples.front() == 0.0F);
	CHECK(std::abs(samples.back()) < 0.01F);
	f32 peak = 0.0F;
	for (const f32 s : samples) {
		peak = std::max(peak, std::abs(s));
		CHECK(std::abs(s) <= 1.0F);
	}
	CHECK(near(peak, 1.0F));

	p.amplitude = 0.5F;
	f32 half = 0.0F;
	for (const f32 s : synthesize(p)) {
		half = std::max(half, std::abs(s));
	}
	CHECK(near(half, 0.5F));

	SynthParams none;
	none.duration = 0.0F;
	CHECK(synthesize(none).empty());
}

SENSE_TEST("a sine of 100 Hz crosses zero 200 times a second", synth_frequency) {
	SynthParams p;
	p.frequency = 100.0F;
	p.frequency_end = 100.0F;
	p.duration = 1.0F;
	p.attack = 0.0F;
	p.release = 0.0F;
	const auto samples = synthesize(p);
	int crossings = 0;
	for (usize i = 1; i < samples.size(); ++i) {
		if ((samples[i - 1] < 0.0F) != (samples[i] < 0.0F)) {
			++crossings;
		}
	}
	CHECK(crossings >= 198 && crossings <= 202);
}

SENSE_TEST("resampling changes the length", resampling) {
	const std::vector<f32> in(24000, 0.5F);
	CHECK(resample(in, 24000, 48000).size() == 48000);
	CHECK(resample(in, 48000, 48000).size() == in.size());
	CHECK(resample(in, 48000, 24000).size() == 12000);
	CHECK(resample({}, 48000, 24000).empty());
	const std::vector<f32> ramp {0.0F, 1.0F};
	const auto up = resample(ramp, 1, 2);
	CHECK(up.size() == 4 && near(up[1], 0.5F));
}

SENSE_TEST("the mixer feeds the haptic channels only", mixer) {
	HapticMixer mixer;
	std::vector<f32> buffer(8 * 4, 9.0F);
	CHECK(!mixer.render(buffer, 4));
	for (const f32 s : buffer) {
		CHECK(s == 0.0F);
	}

	const std::vector<f32> voice(5, 0.5F);
	mixer.play(voice, HapticMixer::k_sample_rate, 1.0F, -1.0F, 7);    // the left actuator only
	CHECK(mixer.voiceCount() == 1);
	CHECK(mixer.render(buffer, 4));
	for (usize frame = 0; frame < 8; ++frame) {
		CHECK(buffer[frame * 4 + 0] == 0.0F && buffer[frame * 4 + 1] == 0.0F);
		CHECK(buffer[frame * 4 + 3] == 0.0F);
		CHECK(buffer[frame * 4 + 2] == (frame < 5 ? 0.5F : 0.0F));
	}
	CHECK(!mixer.active());    // the voice ended

	mixer.play(voice, HapticMixer::k_sample_rate, 2.0F, 0.0F, 1);
	mixer.play(voice, HapticMixer::k_sample_rate, 1.0F, 0.0F, 2);
	mixer.stop(1);
	CHECK(mixer.voiceCount() == 1);
	mixer.play(voice, HapticMixer::k_sample_rate, 4.0F, 0.0F, 3);
	CHECK(mixer.render(buffer, 4));
	CHECK(buffer[2] == 1.0F && buffer[3] == 1.0F);
	mixer.play(voice, HapticMixer::k_sample_rate, 1.0F, 0.0F, 4);
	mixer.stop(0);
	CHECK(mixer.voiceCount() == 0);

	// a device with two channels has no haptics
	std::vector<f32> stereo(8, 0.0F);
	mixer.play(voice, HapticMixer::k_sample_rate, 1.0F, 0.0F, 1);
	CHECK(!mixer.render(stereo, 2));
}

// the asset fields

SENSE_TEST("adaptive_trigger fields", trigger_spec) {
	assets::DataValue root = assets::DataValue::makeObject();
	root.set("trigger", assets::DataValue(std::string("left")));
	root.set("effect", assets::DataValue(std::string("weapon")));
	root.set("start", assets::DataValue(i64 {2}));
	root.set("end", assets::DataValue(i64 {5}));
	root.set("strength", assets::DataValue(f64 {6.0}));    // a float where an int is expected is fine

	TriggerSpec spec = readTriggerSpec(root, 1.0F);
	CHECK(spec.side == Side::left);
	CHECK(spec.effect.mode == TriggerMode::weapon);
	CHECK(spec.effect.start == 2 && spec.effect.stop == 5 && spec.effect.strength == 6);

	spec = readTriggerSpec(root, 0.5F);
	CHECK(spec.effect.strength == 3);
	spec = readTriggerSpec(root, 0.0F);
	CHECK(spec.effect.mode == TriggerMode::off);

	const assets::DataValue empty = assets::DataValue::makeObject();
	spec = readTriggerSpec(empty, 1.0F);
	CHECK(spec.side == Side::right && spec.effect.mode == TriggerMode::feedback);
}

SENSE_TEST("audio_haptic fields", audio_spec) {
	assets::DataValue root = assets::DataValue::makeObject();
	root.set("waveform", assets::DataValue(std::string("triangle")));
	root.set("frequency", assets::DataValue(f64 {80.0}));
	root.set("frequency_end", assets::DataValue(i64 {40}));
	root.set("pan", assets::DataValue(f64 {-0.5}));
	const AudioSpec spec = readAudioSpec(root, 0.3F);
	CHECK(spec.synth.waveform == Waveform::triangle);
	CHECK(near(spec.synth.frequency, 80.0F) && near(spec.synth.frequency_end, 40.0F));
	CHECK(near(spec.synth.duration, 0.3F) && near(spec.pan, -0.5F));
	CHECK(near(spec.synth.amplitude, 1.0F));
}

}
