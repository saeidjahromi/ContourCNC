#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace contour::programs {

class PlanError : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

inline constexpr std::size_t maximum_source_bytes = 32u * 1024u * 1024u;
inline constexpr std::size_t maximum_source_lines = 2'000'000;
inline constexpr std::size_t maximum_block_bytes = 16'384;
inline constexpr std::array<std::string_view, 6> fixtures{"G54", "G55", "G56", "G57", "G58", "G59"};
using OffsetTable = std::map<std::string, std::array<double, 3>>;
using ToolTable = std::map<std::string, double>;

struct Word {
  char letter{};
  double value{};
  std::string spelling;
};

struct NormalizedProgram {
  std::string code;
  // Adjustments made while loading (ignored harmless words, split lines), with counts.
  std::map<std::string, unsigned> ignored;
  std::vector<std::uint32_t> source_lines;
  std::vector<std::string> blocks;
  std::vector<unsigned> tool_numbers;
};

struct PreparedProgram {
  std::string code;
  NormalizedProgram normalized;
  std::size_t prefix_lines{};
};

// Lexical capability gate only. grblHAL remains the sole geometry interpreter.
NormalizedProgram normalize(std::string_view source, const std::function<void()> &service = {});
std::vector<Word> words(std::string_view compact_block);
std::vector<std::string> source_lines(std::string_view source,
                                      const std::function<void()> &service = {});
bool valid_fixture(std::string_view fixture) noexcept;

PreparedProgram program_input(std::string_view source, const std::array<double, 3> &offset,
                              std::string_view restore = {}, const ToolTable &tool_lengths = {},
                              const OffsetTable &work_offsets = {},
                              std::string_view active_fixture = "G54",
                              const std::function<void()> &service = {});

// Explicit Python-round-compatible conversion. The floating product is computed
// before this call, just as round(initial[i] * steps_per_mm[i]) was in 0.7.3.
std::int64_t round_ties_even(double value);
std::string sha256(std::string_view bytes);

} // namespace contour::programs
