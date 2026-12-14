#pragma once

#include <string_view>
#include <vector>

namespace space_command {

[[nodiscard]] std::vector<std::string_view> split_command_line(
    std::string_view input);

} // namespace space_command
