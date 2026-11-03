#pragma once

#include <environment/action_model.hpp>

#include <cstdint>
#include <iosfwd>
#include <vector>


namespace straple {

using Operation = std::vector<ActionType>;

using Path = std::vector<uint32_t>;

std::vector<Operation> &get_operations();

uint32_t get_operation_depth(uint32_t index);

// FFF -> FFW
uint32_t get_operation_next(uint32_t index);

[[nodiscard]] std::vector<std::vector<ActionType>> expand_desires_to_action_horizon(const std::vector<uint32_t> &desires);

void init_operations();

std::ostream &operator<<(std::ostream &output, const Operation &op);

std::istream &operator>>(std::istream &input, Operation &op);

} // namespace straple
