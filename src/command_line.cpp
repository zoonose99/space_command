#include "space_command/command_line.hpp"

#include <cctype>

namespace space_command {

std::vector<std::string_view> split_command_line(std::string_view input) {
    std::vector<std::string_view> tokens;
    std::size_t position = 0;
    while (position < input.size()) {
        while (position < input.size() &&
               std::isspace(static_cast<unsigned char>(input[position])) != 0) {
            ++position;
        }
        const std::size_t start = position;
        while (position < input.size() &&
               std::isspace(static_cast<unsigned char>(input[position])) == 0) {
            ++position;
        }
        if (position > start) {
            tokens.push_back(input.substr(start, position - start));
        }
    }
    return tokens;
}

} // namespace space_command
