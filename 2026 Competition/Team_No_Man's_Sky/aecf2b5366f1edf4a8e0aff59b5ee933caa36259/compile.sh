#!/bin/bash

set -euo pipefail

# GG юзера для iron (авто-путь bridge): raw 113MB не влезает в git (>100MB
# GitHub-лимит) — в репе лежит .gz (665KB), распаковываем при сборке сабмита
# (gzip есть в eval-образе, Evaluation_Environment.md). Идемпотентно.
if [ -f solution/guidance_graphs/scene_mp_2p_01.txt.gz ] \
   && [ ! -f solution/guidance_graphs/scene_mp_2p_01.txt ]; then
  gunzip -kc solution/guidance_graphs/scene_mp_2p_01.txt.gz \
    > solution/guidance_graphs/scene_mp_2p_01.txt
fi

mkdir -p build

# Выбор алгоритмов (planner / scheduler / guidance / executor) — в
# solution/src/submission_config.hpp. Одно место, 4 строки. Сюда сервер
# ничего не передаёт — именно эти значения вступают в силу на eval.
#
# Python / pybind11 обязательны: src/driver.cpp (unmodifiable на тест-сервере)
# тянет <pybind11/embed.h>. На evaluation-сервере pybind11 доступен из базового
# pytorch/pytorch docker-образа (Python 3.11.9 + pybind11 2.13.6). Локально:
#   macOS: `brew install pybind11`
#   Ubuntu: `pip install pybind11` + `-Dpybind11_DIR=$(python3 -m pybind11 --cmakedir)` если CMake не находит.

# Переключатели сборки (оставшиеся compile-time; выбор планировщика /
# scheduler / graph-guidance / executor / численных параметров (включая
# size пула потоков) теперь в рантайме через env vars LORR_* — дефолты
# в solution/src/utils/config.hpp::kDefaults):
#   -DLORR_ENABLE_ASSERT=ON|OFF   — ASSERT/FAILED_ASSERT в solution/src/utils/assert.hpp.
#                                   ВСЕГДА ON (и в submission) — валидация инвариантов.
#   -DLORR_LOG_LEVEL=<0..5>       — порог логирования LOG(CAT,LVL,...)/DEBUG_LOG (utils/log.hpp):
#                                   0=OFF .. 5=TRACE. Здесь 0 = всё логирование выключено и НЕ
#                                   компилируется (тихий submission). Дефолт (не задан) = INFO(3).
#                                   Гранулярно: -DLORR_LOG_<CAT>=<0..5>
#   -DLORR_STATS=ON|OFF           — статистика «как отработал алгоритм» (per-tick серии +
#                                   агрегаты → out.json; utils/stats.hpp). OFF (здесь, submission) =
#                                   не компилируется и не вычисляется (zero overhead). По умолчанию ON.
#   -DLORR_CRASH_STACKTRACE=OFF   — убрать обработчик падений и лишние флаги (в CMake по умолчанию ON)
#   -DLORR_SANITIZE_ADDRESS=ON    — AddressSanitizer (медленно; стек при многих ошибках памяти), GCC/Clang
cmake -B build ./ \
  -DCMAKE_BUILD_TYPE=Release \
  -DLORR_ENABLE_ASSERT=ON \
  -DLORR_STATS=OFF \
  -DLORR_LOG_LEVEL=0

make -C build -j
