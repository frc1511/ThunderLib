#pragma once

#include <ThunderLibDriver/Logger.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_range_equals.hpp>

#include <filesystem>

// Path where resource files for tests are located
extern const std::filesystem::path kTestResourcesPath;

/**
 * Path to store output files from tests (logs, CSV exports, etc.).
 * This path is generated for the current test run.
 */
std::filesystem::path GetTestOutputPath();


