#pragma once

// Shared subprocess helper for 2025-robot binary contract tests (--describe,
// --sim, --replay), eliminating duplicated ::popen harnesses across subsystem
// node_test suites and working identically on POSIX and Windows.

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef NOGDI
#define NOGDI
#endif
#include <windows.h>
#else
#include <sys/wait.h>
#endif

#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <initializer_list>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/process/runfile_test_support.h"

namespace robot_testing {

struct NodeRunResult {
  int status = 0;
  std::string output;
};

namespace detail {

inline constexpr std::size_t kPipeChunkBytes = 4096;

inline std::vector<std::string_view> SplitWhitespaceArgs(
    std::string_view args) {
  std::vector<std::string_view> tokens;
  std::size_t pos = 0;
  while (pos < args.size()) {
    while (pos < args.size() && (args[pos] == ' ' || args[pos] == '\t' ||
                                 args[pos] == '\n' || args[pos] == '\r')) {
      ++pos;
    }
    if (pos >= args.size()) break;
    const std::size_t start = pos;
    while (pos < args.size() && args[pos] != ' ' && args[pos] != '\t' &&
           args[pos] != '\n' && args[pos] != '\r') {
      ++pos;
    }
    tokens.push_back(args.substr(start, pos - start));
  }
  return tokens;
}

#ifdef _WIN32

struct ScopedWinHandle {
  HANDLE handle = INVALID_HANDLE_VALUE;
  ScopedWinHandle() = default;
  explicit ScopedWinHandle(HANDLE h) : handle(h) {}
  ~ScopedWinHandle() { reset(); }
  ScopedWinHandle(const ScopedWinHandle&) = delete;
  ScopedWinHandle& operator=(const ScopedWinHandle&) = delete;

  bool valid() const {
    return handle != nullptr && handle != INVALID_HANDLE_VALUE;
  }
  void reset(HANDLE h = INVALID_HANDLE_VALUE) {
    if (valid()) {
      ::CloseHandle(handle);
    }
    handle = h;
  }
};

inline std::wstring Utf8ToWide(std::string_view text) {
  if (text.empty()) return {};
  if (text.size() > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
    throw std::runtime_error("argument exceeds Win32 UTF-8 length limit");
  }
  const int len = static_cast<int>(text.size());
  const int wide_len =
      ::MultiByteToWideChar(CP_UTF8, 0, text.data(), len, nullptr, 0);
  if (wide_len <= 0) {
    throw std::runtime_error("MultiByteToWideChar failed");
  }
  std::wstring wide(static_cast<std::size_t>(wide_len), L'\0');
  if (::MultiByteToWideChar(CP_UTF8, 0, text.data(), len, wide.data(),
                            wide_len) <= 0) {
    throw std::runtime_error("MultiByteToWideChar conversion failed");
  }
  return wide;
}

// Quotes one argument per Windows CommandLineToArgvW / MSVC CRT argv rules.
inline std::wstring QuoteWin32Arg(std::wstring_view arg) {
  const bool needs_quotes =
      arg.empty() || arg.find_first_of(L" \t\n\v\"") != std::wstring_view::npos;
  if (!needs_quotes) return std::wstring{arg};

  std::wstring out;
  out.reserve(arg.size() + 2);
  out.push_back(L'"');
  std::size_t backslashes = 0;
  for (const wchar_t ch : arg) {
    if (ch == L'\\') {
      ++backslashes;
    } else if (ch == L'"') {
      out.append(backslashes * 2 + 1, L'\\');
      out.push_back(L'"');
      backslashes = 0;
    } else {
      out.append(backslashes, L'\\');
      out.push_back(ch);
      backslashes = 0;
    }
  }
  out.append(backslashes * 2, L'\\');
  out.push_back(L'"');
  return out;
}

inline NodeRunResult RunNodeBinaryWin32(std::string_view node_path,
                                        std::span<const std::string_view> args,
                                        std::string_view config_path) {
  const std::wstring app_w = Utf8ToWide(node_path);
  std::wstring cmdline = QuoteWin32Arg(app_w);
  for (const std::string_view arg : args) {
    cmdline.push_back(L' ');
    cmdline += QuoteWin32Arg(Utf8ToWide(arg));
  }
  cmdline += L" --config ";
  cmdline += QuoteWin32Arg(Utf8ToWide(config_path));

  SECURITY_ATTRIBUTES sa{};
  sa.nLength = sizeof(sa);
  sa.bInheritHandle = TRUE;

  HANDLE read_raw = INVALID_HANDLE_VALUE;
  HANDLE write_raw = INVALID_HANDLE_VALUE;
  if (!::CreatePipe(&read_raw, &write_raw, &sa, 0)) {
    throw std::runtime_error("CreatePipe failed");
  }
  ScopedWinHandle read_pipe{read_raw};
  ScopedWinHandle write_pipe{write_raw};
  if (!::SetHandleInformation(read_pipe.handle, HANDLE_FLAG_INHERIT, 0)) {
    throw std::runtime_error("SetHandleInformation failed");
  }

  ScopedWinHandle nul_in{
      ::CreateFileW(L"NUL", GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE,
                    &sa, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr)};

  STARTUPINFOW si{};
  si.cb = sizeof(si);
  si.dwFlags = STARTF_USESTDHANDLES;
  si.hStdInput = nul_in.valid() ? nul_in.handle : INVALID_HANDLE_VALUE;
  si.hStdOutput = write_pipe.handle;
  si.hStdError = write_pipe.handle;

  PROCESS_INFORMATION pi{};
  const BOOL ok = ::CreateProcessW(
      app_w.c_str(), cmdline.data(), nullptr, nullptr, /*bInheritHandles=*/TRUE,
      CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi);
  if (!ok) {
    throw std::runtime_error("CreateProcessW failed for " +
                             std::string{node_path});
  }
  ScopedWinHandle process{pi.hProcess};
  ScopedWinHandle thread{pi.hThread};
  thread.reset();
  write_pipe.reset();
  nul_in.reset();

  NodeRunResult result{};
  char buffer[kPipeChunkBytes];
  DWORD bytes_read = 0;
  while (::ReadFile(read_pipe.handle, buffer,
                    static_cast<DWORD>(sizeof(buffer)), &bytes_read, nullptr) &&
         bytes_read > 0) {
    result.output.append(buffer, static_cast<std::size_t>(bytes_read));
  }
  read_pipe.reset();

  ::WaitForSingleObject(process.handle, INFINITE);
  DWORD exit_code = 0;
  if (!::GetExitCodeProcess(process.handle, &exit_code)) {
    result.status = -1;
  } else {
    result.status = static_cast<int>(exit_code);
  }
  return result;
}

#else

inline std::string ShellQuotePosix(std::string_view arg) {
  std::string out;
  out.reserve(arg.size() + 2);
  out.push_back('\'');
  for (const char ch : arg) {
    if (ch == '\'') {
      out.append("'\\''");
    } else {
      out.push_back(ch);
    }
  }
  out.push_back('\'');
  return out;
}

inline NodeRunResult RunNodeBinaryPosix(std::string_view node_path,
                                        std::span<const std::string_view> args,
                                        std::string_view config_path) {
  std::string command = ShellQuotePosix(node_path);
  for (const std::string_view arg : args) {
    command.push_back(' ');
    command += ShellQuotePosix(arg);
  }
  command += " --config ";
  command += ShellQuotePosix(config_path);
  command += " 2>&1";

  FILE* pipe = ::popen(command.c_str(), "r");
  if (pipe == nullptr) {
    throw std::runtime_error("popen failed");
  }
  NodeRunResult result{};
  char buffer[kPipeChunkBytes];
  while (const std::size_t n = std::fread(buffer, 1, sizeof buffer, pipe)) {
    result.output.append(buffer, n);
  }
  const int raw_status = ::pclose(pipe);
  result.status = WIFEXITED(raw_status) ? WEXITSTATUS(raw_status) : -1;
  return result;
}

#endif

}  // namespace detail

inline std::filesystem::path TestTempPath(std::string_view filename) {
#ifdef _WIN32
  const DWORD needed = ::GetEnvironmentVariableA("TEST_TMPDIR", nullptr, 0);
  if (needed > 1) {
    std::string tmp(needed - 1, '\0');
    const DWORD got =
        ::GetEnvironmentVariableA("TEST_TMPDIR", tmp.data(), needed);
    if (got > 0) {
      tmp.resize(got);
      return std::filesystem::path{tmp} / filename;
    }
  }
#else
  if (const char* tmp = std::getenv("TEST_TMPDIR");
      tmp != nullptr && tmp[0] != '\0') {
    return std::filesystem::path{tmp} / filename;
  }
#endif
  return std::filesystem::temp_directory_path() / filename;
}

inline NodeRunResult RunNodeBinary(std::string_view node_path,
                                   std::span<const std::string_view> args,
                                   std::string_view config_path) {
#ifdef _WIN32
  return detail::RunNodeBinaryWin32(node_path, args, config_path);
#else
  return detail::RunNodeBinaryPosix(node_path, args, config_path);
#endif
}

inline NodeRunResult RunNodeBinary(std::string_view node_path,
                                   std::initializer_list<std::string_view> args,
                                   std::string_view config_path) {
  return RunNodeBinary(
      node_path, std::span<const std::string_view>{args.begin(), args.size()},
      config_path);
}

inline NodeRunResult RunNodeBinary(std::string_view node_path,
                                   std::string_view args,
                                   std::string_view config_path) {
  const std::vector<std::string_view> tokens =
      detail::SplitWhitespaceArgs(args);
  return RunNodeBinary(node_path, std::span<const std::string_view>{tokens},
                       config_path);
}

inline NodeRunResult RunNodeFromEnv(
    std::initializer_list<std::string_view> args,
    std::string_view config_path = {}, const char* node_env = "TALOS_TEST_NODE",
    const char* config_env = "TALOS_TEST_CONFIG") {
  const std::string resolved_config =
      config_path.empty() ? talos::testing::RunfileFromEnv(config_env)
                          : std::string{config_path};
  return RunNodeBinary(talos::testing::RunfileFromEnv(node_env), args,
                       resolved_config);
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
