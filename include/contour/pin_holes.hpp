#pragma once
#include <contour/domain/types.hpp>

namespace contour::pins {
using namespace domain;
// One named, immutable source and its machine-space placement history. Only
// the motion service certifies completion; the UI never marks a pattern cut.
std::filesystem::path source_path(const std::filesystem::path &data, const std::string &id);
Json load(const std::filesystem::path &data, const std::string &id);
Json list(const std::filesystem::path &data);
Json create(const std::filesystem::path &data, const std::string &name,
            const std::string &source, const Json &placement);
Json begin_run(const std::filesystem::path &data, const std::string &id,
               std::uint64_t expected_revision, const std::string &source_hash,
               const Json &placement, const Json &evidence);
Json finish_run(const std::filesystem::path &data, const std::string &id,
                const std::string &token, bool completed, const Json &evidence);
const Json &display_placement(const Json &record);
std::string placement_label(const Json &record);
std::string warning(const Json &record, const MachineConfig &, const Json &context);
void validate_placement(const Json &);
} // namespace contour::pins
