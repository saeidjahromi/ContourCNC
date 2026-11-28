#include "contour/programs/validation.hpp"

#include <QCryptographicHash>
#include <QByteArray>
#include <QString>
#include <QChar>
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cctype>
#include <iomanip>
#include <limits>
#include <locale>
#include <set>
#include <sstream>

namespace contour::programs {
namespace {
bool digit(char ch) { return ch >= '0' && ch <= '9'; }
bool whitespace(unsigned char ch) {
  return ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n' || ch == '\v' || ch == '\f' ||
         (ch >= 0x1c && ch <= 0x1f);
}
std::string at(std::uint32_t line, std::string message) {
  return "Line " + std::to_string(line) + ": " + message;
}
std::string fixed(double value) {
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::fixed << std::setprecision(9) << value;
  return out.str();
}
void validate_offset(const std::array<double, 3> &offset) {
  for (double value : offset)
    if (!std::isfinite(value))
      throw PlanError("Invalid work offset table");
}
} // namespace

bool valid_fixture(std::string_view fixture) noexcept {
  return std::find(fixtures.begin(), fixtures.end(), fixture) != fixtures.end();
}

std::vector<std::string> source_lines(std::string_view source,
                                      const std::function<void()> &service) {
  std::vector<std::string> result;
  std::size_t begin = 0;
  for (std::size_t i = 0; i < source.size(); ++i) {
    if (service && (i % 65'536) == 0)
      service();
    const auto c = static_cast<unsigned char>(source[i]);
    const bool next_line =
        i + 1 < source.size() && c == 0xc2 && static_cast<unsigned char>(source[i + 1]) == 0x85;
    const bool unicode_line = i + 2 < source.size() && c == 0xe2 &&
                              static_cast<unsigned char>(source[i + 1]) == 0x80 &&
                              (static_cast<unsigned char>(source[i + 2]) == 0xa8 ||
                               static_cast<unsigned char>(source[i + 2]) == 0xa9);
    // Python str.splitlines includes these Unicode separators as well.
    if (c == '\n' || c == '\r' || c == '\v' || c == '\f' || (c >= 0x1c && c <= 0x1e) || next_line ||
        unicode_line) {
      result.emplace_back(source.substr(begin, i - begin));
      if (c == '\r' && i + 1 < source.size() && source[i + 1] == '\n')
        ++i;
      else if (next_line)
        ++i;
      else if (unicode_line)
        i += 2;
      begin = i + 1;
    }
  }
  if (begin < source.size())
    result.emplace_back(source.substr(begin));
  return result;
}

std::vector<Word> words(std::string_view block) {
  std::vector<Word> result;
  for (std::size_t pos = 0; pos < block.size();) {
    Word word;
    word.letter = block[pos++];
    if (word.letter < 'A' || word.letter > 'Z')
      throw PlanError("Unsupported syntax or macro");
    const auto start = pos;
    if (pos < block.size() && (block[pos] == '+' || block[pos] == '-'))
      ++pos;
    bool have_digit = false;
    while (pos < block.size() && digit(block[pos])) {
      ++pos;
      have_digit = true;
    }
    if (pos < block.size() && block[pos] == '.') {
      ++pos;
      while (pos < block.size() && digit(block[pos])) {
        ++pos;
        have_digit = true;
      }
    }
    if (!have_digit)
      throw PlanError("Unsupported syntax or macro");
    word.spelling = std::string(block.substr(start, pos - start));
    std::string_view numeric = word.spelling;
    if (numeric.front() == '+')
      numeric.remove_prefix(1);
    const auto parsed = std::from_chars(numeric.data(), numeric.data() + numeric.size(), word.value,
                                        std::chars_format::fixed);
    if (parsed.ec != std::errc{} || parsed.ptr != numeric.data() + numeric.size() ||
        !std::isfinite(word.value))
      throw PlanError("Nonfinite or out-of-range value");
    result.push_back(std::move(word));
  }
  return result;
}

NormalizedProgram normalize(std::string_view source, const std::function<void()> &service) {
  if (source.size() > maximum_source_bytes)
    throw PlanError("G-code source exceeds the 32 MiB source limit");
  const auto lines = source_lines(source, service);
  if (lines.size() > maximum_source_lines)
    throw PlanError("G-code source exceeds the source-line limit");
  constexpr std::array<double, 25> supported_g{0,  1,  2,  3,  4,  17, 18, 19, 20, 21,   40, 43, 49,
                                               54, 55, 56, 57, 58, 59, 80, 90, 91, 91.1, 94, -1};
  constexpr std::array<double, 7> supported_m{0, 2, 3, 4, 5, 6, 30};
  NormalizedProgram result;
  int tool = 0;
  bool changed = false, operation = false;
  std::set<unsigned> tools;
  std::uint32_t line_number = 0;
  for (const auto &raw : lines) {
    ++line_number;
    if (service && (line_number % 2048) == 1)
      service();
    if (raw.size() > maximum_block_bytes)
      throw PlanError(at(line_number, "source block exceeds the 16 KiB limit"));
    std::string compact;
    bool comment = false;
    // Normalize Unicode whitespace like the Python baseline. All surviving
    // command words still have to be ASCII and pass the explicit whitelist.
    const auto unicode =
        QString::fromUtf8(raw.data(), static_cast<qsizetype>(raw.size())).toUpper();
    for (QChar character : unicode) {
      const auto raw_ch = character.unicode();
      if (raw_ch > 127) {
        if (!comment && !character.isSpace())
          throw PlanError(at(line_number, "unsupported non-ASCII command syntax"));
        continue;
      }
      char ch = static_cast<char>(raw_ch >= 'a' && raw_ch <= 'z' ? raw_ch - 'a' + 'A' : raw_ch);
      if (ch == ';' && !comment)
        break;
      if (ch == '(') {
        if (comment)
          throw PlanError(at(line_number, "nested comments are not supported"));
        comment = true;
      } else if (ch == ')') {
        if (!comment)
          throw PlanError(at(line_number, "unmatched comment end"));
        comment = false;
      } else if (!comment && !whitespace(raw_ch))
        compact += ch;
    }
    if (comment)
      throw PlanError(at(line_number, "unclosed comment"));
    if (compact.empty() || compact == "%")
      continue;
    std::vector<Word> parsed;
    try {
      parsed = words(compact);
    } catch (const PlanError &e) {
      throw PlanError(at(line_number, e.what()));
    }
    // Words this three-axis build can safely do nothing about are dropped here, so the
    // engine never sees them. Every other unsupported word is still rejected below.
    //   M9   coolant off: there is no coolant output to switch off
    //   M1   optional stop: treated as the optional-stop switch being off
    //   G64  path-blending mode and its P/Q tolerance: the planner already blends corners
    //   O... a program-number line
    {
      bool blending = false, dwell = false;
      for (const auto &word : parsed) {
        blending |= word.letter == 'G' && word.value == 64;
        dwell |= word.letter == 'G' && word.value == 4;
      }
      const bool program_number = parsed.size() == 1 && parsed.front().letter == 'O';
      std::vector<Word> kept;
      for (auto &word : parsed) {
        const char *ignored = program_number                              ? "O program number"
                              : word.letter == 'M' && word.value == 9   ? "M9 coolant off"
                              : word.letter == 'M' && word.value == 1   ? "M1 optional stop"
                              : word.letter == 'G' && word.value == 64  ? "G64 path blending"
                                                                        : nullptr;
        if (ignored) {
          ++result.ignored[ignored];
          continue;
        }
        if (blending && !dwell && (word.letter == 'P' || word.letter == 'Q'))
          continue; // The tolerance words belong to the dropped G64.
        kept.push_back(std::move(word));
      }
      parsed = std::move(kept);
      if (parsed.empty())
        continue;
    }
    bool selects_tool = false, changes_tool = false, starts_operation = false, ends_program = false;
    int selected_tool = 0;
    for (const auto &word : parsed) {
      const auto letter = word.letter;
      const auto value = word.value;
      if (std::string_view("NGMXYZIJKRFSPTH").find(letter) == std::string_view::npos)
        throw PlanError(at(line_number, std::string(1, letter) +
                                            " words are not supported in this three-axis build"));
      if (letter == 'G' &&
          std::find(supported_g.begin(), supported_g.end() - 1, value) == supported_g.end() - 1)
        throw PlanError(at(line_number, "G" + word.spelling + " is not supported in this build"));
      if (letter == 'M' &&
          std::find(supported_m.begin(), supported_m.end(), value) == supported_m.end())
        throw PlanError(at(line_number, "M" + word.spelling +
                                            " requires an unsupported operation. Split the program "
                                            "into explicitly prepared operations."));
      if (letter == 'S' && (value < 0 || value > 24000))
        throw PlanError(at(line_number, "spindle RPM must be 0-24000"));
      if ((letter == 'T' || letter == 'H') &&
          (std::trunc(value) != value || value < 1 || value > 32))
        throw PlanError(at(line_number, "tool numbers must be 1-32"));
      if (letter == 'T' || letter == 'H')
        tools.insert(static_cast<unsigned>(value));
      if (letter == 'T' && !selects_tool) {
        selected_tool = static_cast<int>(value);
        selects_tool = true;
      }
      changes_tool |= letter == 'M' && value == 6;
      ends_program |= letter == 'M' && (value == 2 || value == 30);
      starts_operation |= letter == 'X' || letter == 'Y' || letter == 'Z' ||
                          (letter == 'M' && (value == 3 || value == 4));
    }
    if (selects_tool) {
      if (tool != 0 && selected_tool != tool)
        throw PlanError(at(line_number, "split multiple tools into separately prepared files"));
      tool = selected_tool;
    }
    if (changes_tool) {
      if (tool == 0 || changed || operation || starts_operation)
        throw PlanError(
            at(line_number, "M6 requires one selected tool before any motion or spindle start"));
      changed = true;
    }
    operation |= starts_operation;
    std::string block;
    for (const auto &word : parsed)
      if (word.letter != 'N') {
        block += word.letter;
        block += word.spelling;
      }
    result.code += block + '\n';
    result.blocks.push_back(std::move(block));
    result.source_lines.push_back(line_number);
    // M2/M30 end this file. Keep the whole source for display/hash identity,
    // but exclude its tail from planning, tool requirements and line restart.
    // Parse the complete terminal block so same-block motion is retained and
    // invalid words in that block still fail normal validation.
    if (ends_program)
      break;
  }
  if (result.blocks.empty())
    throw PlanError("The file contains no G-code");
  result.tool_numbers.assign(tools.begin(), tools.end());
  return result;
}

PreparedProgram program_input(std::string_view source, const std::array<double, 3> &offset,
                              std::string_view restore, const ToolTable &tool_lengths,
                              const OffsetTable &work_offsets, std::string_view active_fixture,
                              const std::function<void()> &service) {
  PreparedProgram result;
  result.normalized = normalize(source, service);
  // "G43 H1 Z15" is what most post-processors write. This engine applies a new tool length
  // only after it has worked out that block's coordinates, so when real tool lengths are in
  // use the offset is moved onto its own line first, which is the order of execution G-code
  // defines. Programs without tool lengths are passed through exactly as before.
  if (std::any_of(tool_lengths.begin(), tool_lengths.end(),
                  [](const auto &item) { return item.second != 0; })) {
    auto &program = result.normalized;
    std::vector<std::string> blocks;
    std::vector<std::uint32_t> lines;
    bool changed = false;
    for (std::size_t i = 0; i < program.blocks.size(); ++i) {
      const auto parsed = words(program.blocks[i]);
      bool offset_word = false, coordinates = false, tool = false;
      for (const auto &word : parsed) {
        offset_word |= word.letter == 'G' && (word.value == 43 || word.value == 49);
        coordinates |= word.letter == 'X' || word.letter == 'Y' || word.letter == 'Z';
        tool |= word.letter == 'T' || (word.letter == 'M' && word.value == 6);
      }
      // A tool selection in the same block is left for the explicit rejection later.
      if (!offset_word || !coordinates || tool) {
        blocks.push_back(program.blocks[i]);
        lines.push_back(program.source_lines[i]);
        continue;
      }
      std::string first, second;
      for (const auto &word : parsed) {
        const bool belongs = word.letter == 'H' ||
                             (word.letter == 'G' && (word.value == 43 || word.value == 49));
        auto &target = belongs ? first : second;
        target += word.letter;
        target += word.spelling;
      }
      blocks.push_back(std::move(first));
      lines.push_back(program.source_lines[i]);
      blocks.push_back(std::move(second));
      lines.push_back(program.source_lines[i]);
      ++program.ignored["G43/G49 moved ahead of its move"];
      changed = true;
    }
    if (changed) {
      program.blocks = std::move(blocks);
      program.source_lines = std::move(lines);
      program.code.clear();
      for (const auto &block : program.blocks)
        program.code += block + '\n';
    }
  }
  if (!valid_fixture(active_fixture))
    throw PlanError("Choose a fixture from G54 to G59");
  OffsetTable table = work_offsets;
  if (table.empty())
    for (auto fixture : fixtures)
      table[std::string(fixture)] = {0, 0, 0};
  if (table.size() != fixtures.size())
    throw PlanError("Work offset table must contain exactly G54 to G59");
  for (auto fixture : fixtures)
    if (!table.contains(std::string(fixture)))
      throw PlanError("Work offset table must contain exactly G54 to G59");
  table[std::string(active_fixture)] = offset;
  result.code = "N0G21G90G17G94\n";
  for (unsigned i = 0; i < fixtures.size(); ++i) {
    const auto &values = table.at(std::string(fixtures[i]));
    validate_offset(values);
    result.code += "N0G10L2P" + std::to_string(i + 1);
    for (unsigned axis = 0; axis < 3; ++axis)
      result.code += std::string(1, "XYZ"[axis]) + fixed(values[axis]);
    result.code += '\n';
  }
  result.code += "N0" + std::string(active_fixture) + '\n';
  for (const auto &[tool, length] : tool_lengths) {
    unsigned tool_id = 0;
    const auto parsed = std::from_chars(tool.data(), tool.data() + tool.size(), tool_id);
    if (parsed.ec != std::errc{} || parsed.ptr != tool.data() + tool.size() || tool_id < 1 ||
        tool_id > 32 || std::to_string(tool_id) != tool || !std::isfinite(length) ||
        std::abs(length) > 1000)
      throw PlanError("Invalid prepared tool table");
    result.code += "N0G10L1P" + tool + "Z" + fixed(length) + '\n';
  }
  if (restore.size() > maximum_block_bytes)
    throw PlanError("Restart restore prefix is too large");
  for (const auto &line : source_lines(restore)) {
    if (std::all_of(line.begin(), line.end(), [](unsigned char c) { return whitespace(c); }))
      continue;
    if (line.find_first_of(";()%\r") != std::string::npos)
      throw PlanError("Invalid internal restore prefix");
    result.code += "N0" + line + '\n';
  }
  result.prefix_lines =
      static_cast<std::size_t>(std::count(result.code.begin(), result.code.end(), '\n'));
  for (std::size_t i = 0; i < result.normalized.blocks.size(); ++i) {
    if (service && (i % 2048) == 0)
      service();
    result.code += "N" + std::to_string(result.normalized.source_lines[i]) +
                   result.normalized.blocks[i] + '\n';
  }
  result.code += "N0M5\n";
  return result;
}

std::int64_t round_ties_even(double value) {
  if (!std::isfinite(value) || value < -9223372036854775808.0 || value >= 9223372036854775808.0)
    throw PlanError("Pulse count exceeds the signed 64-bit range");
  const double lower = std::floor(value);
  const double fraction = value - lower;
  double rounded = lower;
  if (fraction > 0.5 || (fraction == 0.5 && std::fmod(std::abs(lower), 2.0) != 0.0))
    rounded += 1;
  return static_cast<std::int64_t>(rounded);
}

std::string sha256(std::string_view bytes) {
  return QCryptographicHash::hash(
             QByteArrayView(bytes.data(), static_cast<qsizetype>(bytes.size())),
             QCryptographicHash::Sha256)
      .toHex()
      .toStdString();
}

} // namespace contour::programs
