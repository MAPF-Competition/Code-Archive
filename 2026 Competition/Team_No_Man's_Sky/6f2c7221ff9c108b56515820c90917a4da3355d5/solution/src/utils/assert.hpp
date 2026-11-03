#pragma once

#include <string>


namespace straple {

bool my_assert_failed(const std::string &message, const std::string &filename, const int line);

} // namespace straple

#ifdef ENABLE_ASSERT

#define FAILED_ASSERT(message) straple::my_assert_failed((message), __FILE__, __LINE__)

#define ASSERT(condition, message) (!(condition) && FAILED_ASSERT(message))

#else

#define FAILED_ASSERT(message) (false)

#define ASSERT(condition, message) (false)

#endif// ENABLE_ASSERT
