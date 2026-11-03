#pragma once

#include <string>

// Bench-only диагностика движения агентов. Вызывается из driver.cpp СРАЗУ после
// saveResults(): пере-читает только что записанный out.json, считает motion-
// метрики из actualPaths/delayIntervals прямо в C++ (без отдельного
// python-analyze) и дописывает их в тот же файл под ключом "motionMetrics".
//
// Зачем: на fulfill/iron (5-10k агентов × десятки тысяч тиков) python-analyze
// идёт минуты-часы. C++-проход — секунды. По этим метрикам видно "как ходили
// агенты" (idle, паровозики-затыки, congestion-ожидания, неравномерность).
//
// driver.cpp — unmodifiable-на-eval (затирается), поэтому хук работает только
// на нашем bench-билде; на eval метрики не пишутся (там они и не нужны).
// Логика — здесь (modifiable-файл), driver.cpp только зовёт.
//
// ПОД -DLORR_STATS (по дефолту ВКЛ; submission/compile.sh / benchmark.py --no-stats
// — OFF). БЕЗ флага вся функция — мгновенный no-op: out.json НЕ читается, метрики НЕ
// считаются и НЕ дописываются (нулевая работа, никакой статистики). Т.е. ВСЕ метрики
// (motion / planner / scheduler / executor / throughput / environment) требуют LORR_STATS.
namespace straple {

// Никогда не кидает и не валит прогон (всё в try/catch). Без -DLORR_STATS — сразу
// выходит, ничего не делая. Если out.json нет / нет actualPaths — тихо выходит.
void append_motion_metrics(const std::string &out_json_path);

} // namespace straple
