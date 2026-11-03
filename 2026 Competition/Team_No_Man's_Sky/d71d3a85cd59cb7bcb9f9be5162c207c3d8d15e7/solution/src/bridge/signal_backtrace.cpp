#include <bridge/signal_backtrace.hpp>



// Optional: backtrace on fatal signals (LORR_CRASH_STACKTRACE in CMakeLists.txt).

#if defined(__linux__) || defined(__APPLE__) || defined(__FreeBSD__) || defined(__NetBSD__) || defined(__OpenBSD__)

#include <execinfo.h>
#include <signal.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <new>
#include <stdexcept>
#include <system_error>

namespace straple {
namespace {

void write_all(int fd, const char *s) {
    for (size_t n = std::strlen(s); n > 0;) {
        const ssize_t w = ::write(fd, s, n);
        if (w <= 0) {
            break;
        }
        s += static_cast<size_t>(w);
        n -= static_cast<size_t>(w);
    }
}

void write_dec(int fd, int v) {
    if (v < 0) {
        write_all(fd, "-");
        v = -v;
    }
    char buf[16];
    int i = 0;
    if (v == 0) {
        buf[i++] = '0';
    } else {
        while (v > 0 && i < static_cast<int>(sizeof(buf))) {
            buf[i++] = static_cast<char>('0' + (v % 10));
            v /= 10;
        }
    }
    while (i > 0) {
        --i;
        (void)::write(fd, &buf[i], 1);
    }
}

void print_backtrace_stderr() {
    constexpr int k_max = 64;
    void *frames[k_max];
    const int n = ::backtrace(frames, k_max);
    if (n > 0) {
        ::backtrace_symbols_fd(frames, n, STDERR_FILENO);
    }
}

void on_fatal_signal(int sig, siginfo_t * /*info*/, void * /*ctx*/) {
    static volatile sig_atomic_t reentered = 0;
    if (reentered != 0) {
        _exit(128 + sig);
    }
    reentered = 1;
    write_all(STDERR_FILENO, "\n[FATAL] Signal ");
    write_dec(STDERR_FILENO, sig);
    write_all(STDERR_FILENO, "; backtrace:\n");
    print_backtrace_stderr();
    ::fsync(STDERR_FILENO);
    _exit(128 + sig);
}

void register_posix_signals() {
    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_flags = SA_SIGINFO | SA_RESETHAND;
    sigemptyset(&sa.sa_mask);
    sa.sa_sigaction = on_fatal_signal;
    (void)sigaction(SIGSEGV, &sa, nullptr);
    (void)sigaction(SIGABRT, &sa, nullptr);
    (void)sigaction(SIGBUS, &sa, nullptr);
    (void)sigaction(SIGILL, &sa, nullptr);
    (void)sigaction(SIGFPE, &sa, nullptr);
}

// Класс uncaught-исключения кодируется прямо в exit code процесса, чтобы
// диагностировать падение по самому коду возврата (eval показывает реальный
// код: видели и 1, и 139). Диапазон 80–89 свободен от ASSERT exit_status
// (см. utils/assert.cpp) и от сигнальных 128+signum (см. on_fatal_signal).
enum TerminateExitCode : int {
    kExitBadAlloc     = 80,  // std::bad_alloc — нехватка памяти (operator new)
    kExitSystemError  = 81,  // std::system_error — напр. не удалось создать поток (EAGAIN)
    kExitLengthError  = 82,  // std::length_error — слишком большой размер контейнера (overflow в size)
    kExitOutOfRange   = 83,  // std::out_of_range
    kExitLogicError   = 84,  // прочие std::logic_error
    kExitRuntimeError = 85,  // прочие std::runtime_error
    kExitStdException = 86,  // прочие std::exception
    kExitNonStd       = 87,  // не-std исключение (catch ...)
    kExitNoException  = 88,  // terminate без активного исключения
};

// Достаём файл-источник OOM прямо из стектрейса: при -rdynamic (CMakeLists)
// backtrace_symbols() возвращает строки с именами функций, где имя класса/
// функции нашего кода присутствует подстрокой (даже без demangle). По первому
// «нашему» кадру (сверху вниз = ближайшему к точке аллокации) маппим в exit
// code (enum OomSiteCode). Не нашли / стек недоступен → kExitBadAlloc (80).
int classify_bad_alloc_site() {
    constexpr int k_max = 64;
    void *frames[k_max];
    const int n = ::backtrace(frames, k_max);
    char **syms = (n > 0) ? ::backtrace_symbols(frames, n) : nullptr;
    if (syms == nullptr) {
        return kExitBadAlloc;
    }
    int code = kExitBadAlloc;
    for (int i = 0; i < n && code == kExitBadAlloc; i++) {
        const char *s = syms[i];
        if (std::strstr(s, "HeuristicMatrix") != nullptr
                || std::strstr(s, "init_hm") != nullptr
                || std::strstr(s, "build_row") != nullptr) {
            code = kOomHeuristicMatrix;
        } else if (std::strstr(s, "OperationsMap") != nullptr) {
            code = kOomOperationsMap;
        } else if (std::strstr(s, "GraphGuidance") != nullptr
                || std::strstr(s, "GuidanceMap") != nullptr) {
            code = kOomGraphGuidance;
        } else if (std::strstr(s, "EPIBTX") != nullptr) {
            code = kOomEpibtx;
        }
    }
    std::free(syms);
    return code;
}

void on_terminate() {
    std::fprintf(stderr, "\n[FATAL] std::terminate (uncaught exception or explicit terminate)\n");
    int exit_code = kExitNoException;
    try {
        if (std::current_exception()) {
            std::rethrow_exception(std::current_exception());
        }
    } catch (const std::bad_alloc &e) {
        exit_code = classify_bad_alloc_site();
        std::fprintf(stderr, "type: std::bad_alloc; oom_site(file)=%d; what(): %s\n",
                exit_code, e.what());
    } catch (const std::system_error &e) {
        exit_code = kExitSystemError;
        std::fprintf(stderr, "type: std::system_error; code=%d; what(): %s\n",
                e.code().value(), e.what());
    } catch (const std::length_error &e) {
        exit_code = kExitLengthError;
        std::fprintf(stderr, "type: std::length_error; what(): %s\n", e.what());
    } catch (const std::out_of_range &e) {
        exit_code = kExitOutOfRange;
        std::fprintf(stderr, "type: std::out_of_range; what(): %s\n", e.what());
    } catch (const std::logic_error &e) {
        exit_code = kExitLogicError;
        std::fprintf(stderr, "type: std::logic_error; what(): %s\n", e.what());
    } catch (const std::runtime_error &e) {
        exit_code = kExitRuntimeError;
        std::fprintf(stderr, "type: std::runtime_error; what(): %s\n", e.what());
    } catch (const std::exception &e) {
        exit_code = kExitStdException;
        std::fprintf(stderr, "type: std::exception; what(): %s\n", e.what());
    } catch (...) {
        exit_code = kExitNonStd;
        std::fprintf(stderr, "non-std exception\n");
    }
    print_backtrace_stderr();
    std::fflush(stderr);
    _exit(exit_code);
}

} // namespace

void install_signal_backtrace() {
    // Прогрев ::backtrace ДО установки хендлеров: на glibc первый вызов лениво
    // подгружает libgcc (dlopen→malloc), что НЕ async-signal-safe — сигнал,
    // пришедший внутри первого backtrace, дал бы deadlock/повторный крэш вместо
    // трейса. Разовый холостой вызов на старте снимает эту ленивую загрузку.
    {
        void *warm_frames[1];
        (void)::backtrace(warm_frames, 1);
    }
    register_posix_signals();
    std::set_terminate(on_terminate);
}

} // namespace straple

__attribute__((constructor(101))) static void straple_signal_backtrace_ctor() {
    straple::install_signal_backtrace();
}

#else

namespace straple {

void install_signal_backtrace() {
}

} // namespace straple

#endif
