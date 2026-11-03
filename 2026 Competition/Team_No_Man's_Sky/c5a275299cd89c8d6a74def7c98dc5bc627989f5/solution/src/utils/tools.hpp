#pragma once

#include <string>
#include <thread>
#include <vector>


namespace straple {

std::vector<std::string> split(const std::string &str, char separator);

// AgentBall concurrency: пометка потока, которому get_hm().get() НЕ должен читать
// agent_ball_rows_ (иначе гонка с recompute → latent heap-corruption / SEGV на iron).
// Ставится на scheduler-BG-потоке (scheduler_dispatch), читается в HeuristicMatrix::get()
// (Kind::AgentBall → он отдаёт дешёвый Manhattan/BlockPDB вместо чтения строк). Живёт
// здесь (низкий уровень), чтобы launch_threads мог пробрасывать его в свои воркеры
// (см. ниже) — иначе вложенная параллельность scheduler'а (напр. rebuild_dp) стартовала
// бы со свежим thread_local=false и читала строки БЕЗ guard'а.
inline thread_local bool g_hm_scheduler_thread = false;
inline void set_hm_scheduler_thread(bool on) {
    g_hm_scheduler_thread = on;
}
[[nodiscard]] inline bool hm_scheduler_thread() {
    return g_hm_scheduler_thread;
}

template<typename foo_t>
void launch_threads(const uint32_t threads_num, foo_t &&foo) {
    // 0 → выполняем в вызывающем потоке (foo как единственный «поток 0»), без
    // spawn/join. Вызыватель, делящий работу на чанки, считает их по max(1, N).
    if (threads_num == 0) {
        foo(0u);
        return;
    }
    // Свежие std::thread стартуют с thread_local по умолчанию (g_hm_scheduler_thread
    // = false). Наследуем флаг РОДИТЕЛЯ в каждый воркер: если родитель — scheduler-BG
    // (флаг true), его вложенные воркеры (rebuild_dp и т.п.) иначе читали бы
    // agent_ball_rows_ БЕЗ guard'а конкурентно с recompute → SEGV на iron.
    const bool parent_scheduler_thread = hm_scheduler_thread();
    std::vector<std::thread> threads(threads_num);
    for (uint32_t thr = 0; thr < threads.size(); thr++) {
        // foo захватываем ПО ЗНАЧЕНИЮ (как в исходном std::thread(foo, thr): копия
        // на поток) — поведение stateful-лямбд не меняется; добавлен только проброс флага.
        threads[thr] = std::thread([foo, parent_scheduler_thread](uint32_t worker_index) mutable {
            set_hm_scheduler_thread(parent_scheduler_thread);
            foo(worker_index);
        }, thr);
    }
    for (uint32_t thr = 0; thr < threads.size(); thr++) {
        threads[thr].join();
    }
}

} // namespace straple
