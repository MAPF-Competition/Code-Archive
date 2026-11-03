#pragma once

#include <string>
#include <thread>
#include <vector>


namespace straple {

std::vector<std::string> split(const std::string &str, char separator);

template<typename foo_t>
void launch_threads(const uint32_t threads_num, foo_t &&foo) {
    // 0 → выполняем в вызывающем потоке (foo как единственный «поток 0»), без
    // spawn/join. Вызыватель, делящий работу на чанки, считает их по max(1, N).
    if (threads_num == 0) {
        foo(0u);
        return;
    }
    std::vector<std::thread> threads(threads_num);
    for (uint32_t thr = 0; thr < threads.size(); thr++) {
        threads[thr] = std::thread(foo, thr);
    }
    for (uint32_t thr = 0; thr < threads.size(); thr++) {
        threads[thr].join();
    }
}

} // namespace straple
