#pragma once


namespace straple {

class GraphGuidance;
class Map;

// Статические топологические GG-пассы поверх УЖЕ построенного/загруженного GG
// (порт TFOG/CMPP/MGGO-принципов; работает через публичный get/set GraphGuidance).
// Вызывается из bridge::ensure_backend ПОСЛЕ резолва источника GG (программный /
// файловый) и ДО построения Graph — так пассы действуют на любой источник и
// видны в LORR_DUMP_GG. Все пассы env-гейтятся, по умолчанию выключены —
// флагман байт-в-байт:
//   LORR_GG_CONTRAFLOW_BUMP (0=off) — контрфлоу-прокси TFOG f_uv·f_vu: в строгих
//     коридорах (ровно 2 противоположных свободных соседа) анти-потоковое
//     FW-направление (то, что уже дороже) дорожает ещё на bump. Тай (веса
//     равны) — пропуск: направление не выдумываем.
//   LORR_GG_VERTEX_DELAY (0=off) — vertex-delay CMPP/TFOG p_v: FW-вход в
//     junction-клетку (свободная степень ≥3) дорожает на delay·(deg−2) —
//     разгрузка merge-точек.
//   LORR_GG_BRIDGE_BUMP (0=off) — GG-03: FW по мостовым рёбрам (Tarjan)
//     дорожает на bump В ОБЕ стороны (НЕ блокируется — обхода нет).
//   LORR_GG_ONEWAY_ENABLE (0=off) — GG-09 (MGGO one-way + ERS): в строгих
//     коридорах анти-потоковое направление блокируется (BLOCKED_WEIGHT);
//     набор блоков фильтруется map_topology::ers_filter_one_way до сильной
//     связности каждой компоненты. Мостовые направления ERS отбраковывает
//     сам (нет обратного пути) — отдельного bridge-фильтра не нужно.
void apply_gg_topology_passes(GraphGuidance &gg, const Map &map);

} // namespace straple
