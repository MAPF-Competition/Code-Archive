#pragma once

#include <sstream>
#include <iostream>
#include <exception>

#if defined(__GNUC__) || defined(__clang__)
#define ASH_FUNC __PRETTY_FUNCTION__
#elif defined(_MSC_VER)
#define ASH_FUNC __FUNCSIG__
#else
#define ASH_FUNC __func__
#endif

#ifdef ASH_DISABLE_SANITY_CHECKS
#define ASH_TERMINATE_UNLESS(cond, errorMessage) while (false) {}
#else
#define ASH_TERMINATE_UNLESS(cond, errorMessage) \
    do {\
        if (!(cond)) {\
            std::cerr << '[' << ASH_FUNC << "] " << errorMessage <<  " at " << __FILE__ << ", line " << __LINE__ << '\n';\
            std::terminate();\
        }\
    }\
    while (false)
#endif

#define ASH_THROW_UNLESS(cond, errorMessage) \
    do {\
        if (!(cond)) {\
            std::ostringstream oss;\
            oss << errorMessage;\
            throw ::ash::AshError(oss.str());\
        }\
    }\
    while (false)


namespace ash {
class AshError : public std::runtime_error
{
public:
    explicit AshError(const std::string& arg)
        : runtime_error(arg) {}
};
}
