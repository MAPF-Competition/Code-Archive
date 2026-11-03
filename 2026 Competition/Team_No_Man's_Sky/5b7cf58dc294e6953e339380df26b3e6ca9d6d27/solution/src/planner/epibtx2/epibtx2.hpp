#pragma once

// EPIBTX2 — это ПРЯМ EPIBTX: вся рекурсия build_impl (push-chain, priority
// inheritance, backtracking, used_pos/used_edge резервации), objective и init
// наследуются ПОД КОПИРКУ. Единственное отличие — взведённый ctor-флаг
// collide_enabled, который активирует параметризуемую модель КОЛЛИЗИЙ в базовом
// EPIBTX (поля collide_* в epibtx.hpp): на глубинах horizon-шага
// depth >= collide_from_depth агент вправе занять ресурс (вершину; ребро — если
// collide_edges), уже занятый другим, БЕЗ рекурсивного push — вместо single-owner
// used_pos/used_edge слот учитывается в count-матрице, а за каждую пару-коллизию
// на слоте в score копится телескопический штраф collide_penalty. На глубинах
// < collide_from_depth поведение строго как у EPIBTX: запрет + рекурсивный push
// (выталкивание) более низкоприоритетного агента.
//
// Параметры (env, читаются ТОЛЬКО при collide_enabled=true → база EPIBTX/флагман
// байт-в-байт):
//   LORR_EPIBTX2_COLLIDE_FROM_DEPTH=K  — порог: 0 = все шаги коллизят,
//       depth-1 = только последний (DEFAULT через sentinel), >= depth = EPIBTX.
//   LORR_EPIBTX2_COLLIDE_PENALTY=x     — штраф/пара (~HM-клетки), 0 = бесплатно.
//   LORR_EPIBTX2_COLLIDE_EDGES=0|1     — коллизить ли F-рёбра на разрешённых глубинах.
//
// Header-only — без правок CMake (вся логика в уже-собираемом epibtx/*.cpp).
// Запуск: LORR_PLANNER=EPIBTX2 (STEP по умолчанию или DEFAULT). Флагман EPIBTX
// не трогает (collide_enabled там всегда false).

#include <planner/epibtx/epibtx.hpp>

#include <cstdint>
#include <vector>

namespace straple {

class EPIBTX2 : public EPIBTX {
public:
    EPIBTX2(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &seed,
            uint32_t threads)
        : EPIBTX(robots, end_time, seed, threads, /*collide_enabled=*/true) {}
};

} // namespace straple
