#pragma once

#include <planner/msepibtx/msepibtx.hpp>
#include <utils/randomizer.hpp>


namespace straple {

// MSEPIBTX_LNS — Per-Step Large Neighborhood Search надстройка над MSEPIBTX.
//
// АРХИТЕКТУРА
//
// LNS-цикл выполняется НА КАЖДОМ шаге внешнего цикла build phase'ы
// MSEPIBTX::solve(), а не только на последнем step. Интеграция реализована
// через protected virtual hook MSEPIBTX::on_step_after_build(step), который
// вызывается базовым solve() ровно между build-phase и tail-phase текущего
// step. Это даёт корректное состояние резерваций в [step, step+op_len-1]
// без сдвига головы окна.
//
// Алгоритм каждого step:
//   1. Базовый MSEPIBTX::solve() выполняет build-phase для всех агентов в
//      порядке `order` (то же поведение, что без LNS).
//   2. on_step_after_build(step):
//        a. step_deadline = now + (end_time - now) / (min_plan_steps - step).
//           Это равная порция оставшегося бюджета на каждый из оставшихся
//           step. step_deadline ограничивает только LNS-фазу; build-phase
//           базы остаётся на общем end_time.
//        b. Пока now < step_deadline: перемешиваем `order` и для каждого r
//           вызываем try_build(r, step) — destroy + рекурсивная repair с
//           accept-proverkoj по cur_score (hill-climbing, без ухудшений).
//   3. Базовый solve() выполняет tail-phase для текущего step (move + shift
//      desires + бронь tail_step). Изменения LNS-цикла на step попадают в
//      tail-phase через desired_op[r][step] / agent_horizon, поэтому
//      step+1 видит уже улучшенный shift.
//
// КОРРЕКТНОСТЬ КОНСИСТЕНТНОСТИ
//
// LNS на step `i` мутирует только desired_op[r][i] и agent_horizon в
// [i, i+op_len-1]. Поскольку LNS вызывается ДО построения step `i+1`,
// tail-phase шага `i` (которая использует desired_op[r][i]) и build-phase
// шага `i+1` увидят уже улучшенное окно. После того как hook вернётся,
// step `i` больше LNS не трогает (idемпотентность по step).
//
// ОТЛИЧИЯ ОТ EPIBTX_LNS
//
//   1. try_build принимает step.
//   2. Нет priority cutoff (как и в старой версии MSEPIBTX_LNS).
//   3. consider() вызывается после add_path и решает, оставить
//      перестановку или откатить.
class MSEPIBTX_LNS : public MSEPIBTX {

    uint32_t lns_step = 0;

    Randomizer rnd;

    // Локальный snapshot cur_score перед каждой LNS-итерацией. Не
    // вынесён в базу MSEPIBTX, потому что в обычном solve() он не
    // нужен — это специфика consider()-проверки в LNS.
    double old_score = 0;

    // Дедлайн текущего step внутри LNS-цикла. Считается в
    // on_step_after_build один раз в начале и используется try_build
    // для проверки таймаута.
    TimePoint step_end_time = TimePoint();

    bool consider();

    RetType try_build(uint32_t r, uint32_t step, uint32_t &counter);

    void try_build(uint32_t r, uint32_t step);

protected:
    void on_step_after_build(uint32_t step) override;

public:
    MSEPIBTX_LNS(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                 uint32_t min_plan_steps);

    // solve(seed) — инициализирует rnd и запускает MSEPIBTX::solve(),
    // который сам в каждом step сделает build-phase + on_step_after_build
    // (LNS-цикл) + tail-phase. По истечении end_time / прохождении всех
    // step возвращается.
    void solve(uint64_t seed);

    // External step-by-step API для PMSEPIBTX_LNS7.
    // run_lns_phase = вызов on_step_after_build (LNS-цикл этого step).
    // set_seed_for_lns переинициализирует rnd (без полного solve).
    // clone_state_from_lns копирует базовое state + LNS-specific (НЕ rnd —
    // diversity сохраняется).
    void run_lns_phase(uint32_t step);
    void set_seed_for_lns(uint64_t seed);
    void clone_state_from_lns(const MSEPIBTX_LNS &other);
};

} // namespace straple
