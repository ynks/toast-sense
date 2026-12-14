/**
 * @file settings.hpp
 * @author nullptr Studios
 * @date 28 Nov 2026
 */

#pragma once

#include <toast/settings/group.hpp>
#include <toast/types.hpp>

#include <glm/vec3.hpp>

namespace dualsense {

struct Settings : toast::params::Group<"dualsense"> {
	using Kind = toast::params::Kind;

	bool enabled = param(
	    &enabled, "enabled", true, {.name = "Enabled", .description = "Talk to DualSense controllers over HID"}
	);

	glm::vec3 lightbar_default = param(
	    &lightbar_default, "lightbar.default", glm::vec3 {0.0F, 0.25F, 1.0F},
	    {.name = "Lightbar color", .description = "Default color of the lightbar for a controller"}
	);

	f32 audio_haptics_gain = param(
	    &audio_haptics_gain, "audio_haptics.gain", 1.0F,
	    {.name = "Audio haptics gain", .min = 0.0F, .max = 4.0F, .description = "Volume for audio-based haptics"}
	);

	bool replace_sdl_controller = param(
	    &replace_sdl_controller, "replace_sdl_controller", true,
	    {.name = "Replace the SDL controller",
	     .kind = Kind::advanced,
	     .description = "Ignore the input data from SDL to avoid duplicated actions"}
	);
};

}
