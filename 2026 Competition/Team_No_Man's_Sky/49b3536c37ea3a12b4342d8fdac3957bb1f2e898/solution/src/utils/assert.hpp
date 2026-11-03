#pragma once

#include <string>

namespace straple {

bool my_assert_failed(const std::string &message, const std::string &filename, int line, int exit_status);

} // namespace straple

#ifdef LORR_ENABLE_ASSERT

#define FAILED_ASSERT(exit_status, message) \
    straple::my_assert_failed((message), __FILE__, __LINE__, (exit_status))

#define ASSERT(condition, exit_status, message) (!(condition) && FAILED_ASSERT((exit_status), (message)))

#else

#define FAILED_ASSERT(exit_status, message) (false)

#define ASSERT(condition, exit_status, message) (false)

#endif// LORR_ENABLE_ASSERT
