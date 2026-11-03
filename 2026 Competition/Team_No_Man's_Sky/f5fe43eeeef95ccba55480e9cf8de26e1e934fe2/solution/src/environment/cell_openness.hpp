#pragma once

#include <cstdint>
#include <vector>


namespace straple {

// Per-cell «узость» (constrainedness) ∈ [0,255], считается ОДИН раз по карте:
//   255 = узкое место (мало свободных клеток в радиусе R — коридор/комната),
//   0   = открытая зона (много свободных клеток вокруг — random/warehouse-проход).
// = round(255 · (1 − free_cells_in_radius / window)).
//
// Использование: connectivity-scaled penalty в follow-the-flow guide. Штраф за
// сход с русла масштабируется × constrainedness/255 → на ОТКРЫТЫХ картах (rand)
// штраф ~0 (агенты не загоняются на одно русло → нет искусственного затора),
// в УЗКИХ местах (maze/tunnel) штраф активен (русло осмысленно). Снимает
// open-коллапс равномерного штрафа (R3: penalty λ=1.0 дал rand −13..−16%).
//
// Lazy single-build (double-checked), потом lock-free чтение const-ref. radius
// фиксируется первым вызовом (это runtime-config, статичен на прогон).
[[nodiscard]] const std::vector<uint8_t> &get_cell_constrainedness(uint32_t radius);

} // namespace straple
