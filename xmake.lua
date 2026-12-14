--[[
 * @file xmake.lua
 * @author Xein
 * @date 12 Dec 2026
]]

set_project("toast-sense")
set_xmakever("3.0.0")
add_rules("mode.debug", "mode.releasedbg", "mode.release")

includes(path.join(os.getenv("TOAST_SDK"), "xmake"))

add_requires("hidapi", { configs = { shared = false } })

target("dualsense", function()
	add_rules("toast.extension")
	add_files("src/**.cpp")
	add_packages("hidapi")
	if is_plat("windows") then
		add_syslinks("ole32", "oleaut32", "uuid", "setupapi")
	end
end)

target("dualsense-tests", function()
	add_rules("toast.tests")
	add_files(
		"src/dualsense/hid_report.cpp",
		"src/dualsense/pad.cpp",
		"src/dualsense/device_manager.cpp",
		"src/dualsense/haptic_mixer.cpp",
		"src/dualsense/dualsense_device.cpp",
		"src/dualsense/dualsense_haptics.cpp",
		"src/dualsense/dualsense_api.cpp",
		"src/dualsense/audio_sink.cpp",
		"tests/*.cpp"
	)
	if is_plat("windows") then
		add_syslinks("ole32", "oleaut32", "uuid")
	end
end)
