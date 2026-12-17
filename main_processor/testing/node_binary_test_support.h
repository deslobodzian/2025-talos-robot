#pragma once

// Shared subprocess helper for 2025-robot binary contract tests (--describe,
// --sim, --replay), eliminating duplicated ::popen harnesses across subsystem
// node_test suites.

#include <sys/wait.h>

#include <cstddef>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <string_view>

#include "talOS/process/runfile_test_support.h"

namespace robot_testing {

struct NodeRunResult {
  int status = 0;
  std::string output;
};

inline NodeRunResult RunNodeBinary(std::string_view node_path,
                                   std::string_view args,
                                   std::string_view config_path) {
  const std::string command = "'" + std::string{node_path} + "' " +
                              std::string{args} + " --config '" +
                              std::string{config_path} + "' 2>&1";
  FILE* pipe = ::popen(command.c_str(), "r");
  if (pipe == nullptr) {
    throw std::runtime_error("popen failed");
  }
  NodeRunResult result{};
  constexpr std::size_t kPipeChunkBytes = 4096;
  char buffer[kPipeChunkBytes];
  while (const std::size_t n = std::fread(buffer, 1, sizeof buffer, pipe)) {
    result.output.append(buffer, n);
  }
  const int raw_status = ::pclose(pipe);
  result.status = WIFEXITED(raw_status) ? WEXITSTATUS(raw_status) : -1;
  return result;
}

inline NodeRunResult RunNodeFromEnv(
    std::string_view args, std::string_view config_path = {},
    const char* node_env = "TALOS_TEST_NODE",
    const char* config_env = "TALOS_TEST_CONFIG") {
  const std::string resolved_config =
      config_path.empty() ? talos::testing::RunfileFromEnv(config_env)
                          : std::string{config_path};
  return RunNodeBinary(talos::testing::RunfileFromEnv(node_env), args,
                       resolved_config);
}

}  // namespace robot_testing
