#include <utils/assert.hpp>

#include <execinfo.h>
#include <unistd.h>

#include <cstdlib>
#include <iostream>


void print_assert_backtrace_stderr() {
    constexpr int k_max = 64;
    void *frames[k_max];
    const int n = ::backtrace(frames, k_max);
    if (n > 0) {
        ::backtrace_symbols_fd(frames, n, STDERR_FILENO);
    }
}

namespace straple {

bool my_assert_failed(const std::string &message, const std::string &filename, const int line,
        const int exit_status) {
    int code = exit_status;
    if (code <= 0 || code > 255) {
        std::cerr << "[straple_assert] invalid exit_status " << exit_status << "; using 2\n";
        code = 2;
    }
    std::cerr.flush();
    std::cout.flush();
    std::cerr << "assert failed at " << filename << ":" << line << '\n';
    std::cerr << "exit_status: " << code << '\n';
    std::cerr << "message: \"" << message << "\"\n";
    std::cerr << "stack trace:\n";
    std::cerr.flush();
    print_assert_backtrace_stderr();
    _exit(code);
    return true;
}

} // namespace straple
