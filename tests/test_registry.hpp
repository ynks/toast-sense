/**
 * @file test_registry.hpp
 * @author nullptr Studios
 * @date 28 Nov 2026
 */

#pragma once

#include <cstdio>
#include <cstdlib>
#include <vector>

namespace dualsense::tests {

using TestFn = void (*)();

struct TestCase {
	const char* name;
	TestFn fn;
};

inline auto registry() -> std::vector<TestCase>& {
	static std::vector<TestCase> cases;
	return cases;
}

struct Registrar {
	Registrar(const char* name, TestFn fn) { registry().push_back({name, fn}); }
};

}

#define CHECK(cond)                                                                                                    \
	do {                                                                                                               \
		if (!(cond)) {                                                                                                 \
			std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);                              \
			std::exit(1);                                                                                              \
		}                                                                                                              \
	} while (false)

#define SENSE_TEST(name_str, fn_name)                                                                                  \
	static void fn_name();                                                                                             \
	static const dualsense::tests::Registrar fn_name##_registrar(name_str, &fn_name);                                  \
	static void fn_name()
