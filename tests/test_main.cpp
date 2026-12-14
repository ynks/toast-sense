#include "test_registry.hpp"

#include <cstdio>
#include <string_view>

int main(int argc, char** argv) {
	const auto& cases = dualsense::tests::registry();

	std::string_view requested;
	for (int i = 1; i < argc; ++i) {
		const std::string_view arg = argv[i];
		if (arg == "--list") {
			for (const auto& test : cases) {
				std::printf("%s\n", test.name);
			}
			return 0;
		}
		if (arg == "--test" && i + 1 < argc) {
			requested = argv[++i];
		}
	}

	int ran = 0;
	for (const auto& test : cases) {
		if (!requested.empty() && requested != test.name) {
			continue;
		}
		std::printf("[ RUN      ] %s\n", test.name);
		std::fflush(stdout);
		test.fn();
		std::printf("[       OK ] %s\n", test.name);
		++ran;
	}
	if (ran == 0) {
		std::fprintf(stderr, "no test ran\n");
		return 1;
	}
	std::printf("all %d tests passed\n", ran);
	return 0;
}
