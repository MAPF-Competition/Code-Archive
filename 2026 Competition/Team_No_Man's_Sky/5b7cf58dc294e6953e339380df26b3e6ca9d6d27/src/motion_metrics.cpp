#include "motion_metrics.hpp"

#include <environment/environment_series.hpp>
#include <environment/info.hpp>
#include <executor/epibtx_series.hpp>
#include <executor/executor_series.hpp>
#include <planner/planner_metrics.hpp>
#include <scheduler/scheduler_metrics.hpp>
#include <scheduler/scheduler_series.hpp>
#include "nlohmann/json.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <unordered_map>
#include <utility>
#include <vector>

namespace straple {

namespace {

using ojson = nlohmann::ordered_json;

// Разворачивает строку actualPaths одного агента в по-тиковую
// последовательность действий. Формат (см. Simulator::actual_path_to_json):
//   "[(step,row,col,ori,cnt):(A d,A d,...)][(step,...):(A d,...)]..."
// где A ∈ {F,R,C,T,W}, d — длительность действия в тиках. "A d" → d копий A.
[[nodiscard]] std::vector<char> parse_agent_actions(const std::string &s) {
    std::vector<char> acts;
    size_t i = 0;
    while (i < s.size()) {
        const size_t open = s.find("):(", i);
        if (open == std::string::npos) {
            break;
        }
        const size_t start = open + 3;          // первый символ после "):("
        const size_t close = s.find(")]", start);
        if (close == std::string::npos) {
            break;
        }
        size_t p = start;
        while (p < close) {
            while (p < close && (s[p] == ' ' || s[p] == ',')) {
                p++;
            }
            if (p >= close) {
                break;
            }
            const char action = s[p];
            p++;
            while (p < close && s[p] == ' ') {
                p++;
            }
            int duration = 0;
            bool has_digit = false;
            while (p < close && s[p] >= '0' && s[p] <= '9') {
                duration = duration * 10 + (s[p] - '0');
                p++;
                has_digit = true;
            }
            if (!has_digit) {
                duration = 1;
            }
            for (int k = 0; k < duration; k++) {
                acts.push_back(action);
            }
            while (p < close && s[p] != ',') {
                p++;
            }
        }
        i = close + 2;
    }
    return acts;
}

// Парсит actualSchedule одного агента: "t:task,t:task,..." (change-log
// назначений; task=-1 → агент без задачи). См. TaskManager::actual_schedule.
[[nodiscard]] std::vector<std::pair<int, int>> parse_schedule(const std::string &s) {
    std::vector<std::pair<int, int>> out;
    size_t i = 0;
    while (i < s.size()) {
        const size_t colon = s.find(':', i);
        if (colon == std::string::npos) {
            break;
        }
        const int timestep = std::atoi(s.substr(i, colon - i).c_str());
        const size_t comma = s.find(',', colon + 1);
        const std::string tok = (comma == std::string::npos)
                ? s.substr(colon + 1)
                : s.substr(colon + 1, comma - colon - 1);
        out.emplace_back(timestep, std::atoi(tok.c_str()));
        if (comma == std::string::npos) {
            break;
        }
        i = comma + 1;
    }
    return out;
}

[[nodiscard]] double stdev_safe(const std::vector<double> &values) {
    if (values.size() < 2) {
        return 0.0;
    }
    double mean = 0.0;
    for (const double v: values) {
        mean += v;
    }
    mean /= static_cast<double>(values.size());
    double acc = 0.0;
    for (const double v: values) {
        acc += (v - mean) * (v - mean);
    }
    return std::sqrt(acc / static_cast<double>(values.size() - 1));
}

// Перцентиль (nearest-rank) по УЖЕ ОТСОРТИРОВАННОМУ по возрастанию вектору.
// q ∈ [0,1]. Пустой вход → 0. Используется для распределения времени жизни
// задачи (p50/p90/p99) — средняя его прячет (правый хвост: пара задач голодает).
[[nodiscard]] int percentile_sorted(const std::vector<int> &sorted_values, double q) {
    if (sorted_values.empty()) {
        return 0;
    }
    double rank = q * static_cast<double>(sorted_values.size() - 1);
    long idx = static_cast<long>(rank + 0.5);
    if (idx < 0) {
        idx = 0;
    }
    if (idx >= static_cast<long>(sorted_values.size())) {
        idx = static_cast<long>(sorted_values.size()) - 1;
    }
    return sorted_values[static_cast<size_t>(idx)];
}

} // namespace

void append_motion_metrics(const std::string &out_json_path) {
#ifndef LORR_STATS
    // Без -DLORR_STATS диагностика ПОЛНОСТЬЮ выключена: не читаем out.json, ничего
    // не считаем и не переписываем файл — нулевая работа (submission / --no-stats).
    (void) out_json_path;
    return;
#else
    try {
        const auto t_start = std::chrono::steady_clock::now();
        ojson js;
        {
            std::ifstream in(out_json_path);
            if (!in.is_open()) {
                return;
            }
            in >> js;
        }
        if (!js.contains("actualPaths") || !js["actualPaths"].is_array()) {
            return;  // outputScreen>2 — путей нет, считать нечего.
        }

        const auto &apaths = js["actualPaths"];
        const int n = static_cast<int>(apaths.size());
        int makespan = 0;
        if (js.contains("makespan")) {
            makespan = js["makespan"].get<int>();
        }
        if (n <= 0 || makespan <= 0) {
            return;
        }

        // delayIntervals: per-agent массив [start,end] (может отсутствовать).
        const bool has_delays = js.contains("delayIntervals") && js["delayIntervals"].is_array();
        // plannerPaths: что планер ЗАПЛАНИРОВАЛ (есть при outputScreen<=1).
        // Сравнение с actualPaths показывает "что планер решил vs что исполнилось":
        // запланированный F, ставший W в actual = rejection/паровозик на исполнении.
        const bool has_planner = js.contains("plannerPaths") && js["plannerPaths"].is_array()
                && static_cast<int>(js["plannerPaths"].size()) == n;

        // Planner-side аккумуляторы (что нарешал солвер).
        long long p_f = 0, p_r = 0, p_c = 0, p_w = 0, p_t = 0;
        long long planned_f = 0;       // тиков, где планер запланировал F
        long long planned_f_rejected = 0;  // из них actual != F (downgrade на исполнении)

        long long tot_f = 0, tot_r = 0, tot_c = 0, tot_w = 0, tot_t = 0;
        std::vector<char> any_forward(static_cast<size_t>(makespan), 0);  // на тике t хоть один агент сделал F
        std::vector<double> utils;
        utils.reserve(static_cast<size_t>(n));
        long long wait_total = 0;       // W+T тики (ожидание)
        long long wait_delay = 0;       // из них вынужденные симулятором delay
        long long stuck_agents = 0;
        const double stuck_threshold = std::min(500.0, static_cast<double>(makespan) * 0.25);

        std::vector<char> delay_mark(static_cast<size_t>(makespan), 0);

        for (int a = 0; a < n; a++) {
            if (!apaths[a].is_string()) {
                continue;
            }
            const std::vector<char> acts = parse_agent_actions(apaths[a].get<std::string>());

            // Пометить delay-тики этого агента.
            bool delay_used = false;
            if (has_delays && a < static_cast<int>(js["delayIntervals"].size())) {
                const auto &intervals = js["delayIntervals"][a];
                if (intervals.is_array()) {
                    for (const auto &iv: intervals) {
                        if (iv.is_array() && iv.size() >= 2) {
                            int lo = iv[0].get<int>();
                            int hi = iv[1].get<int>();
                            if (lo < 0) {
                                lo = 0;
                            }
                            if (hi > makespan) {
                                hi = makespan;
                            }
                            for (int t = lo; t < hi; t++) {
                                delay_mark[static_cast<size_t>(t)] = 1;
                                delay_used = true;
                            }
                        }
                    }
                }
            }

            long long active = 0;       // F+R+C тики (агент что-то делал)
            int run = 0;                // подряд тиков без успешного F (stuck-run)
            int max_run = 0;
            const int lim = std::min(static_cast<int>(acts.size()), makespan);
            for (int t = 0; t < lim; t++) {
                const char action = acts[static_cast<size_t>(t)];
                switch (action) {
                    case 'F': tot_f++; active++; any_forward[static_cast<size_t>(t)] = 1; run = 0; break;
                    case 'R': tot_r++; active++; run++; break;
                    case 'C': tot_c++; active++; run++; break;
                    case 'T':
                        tot_t++; run++;
                        wait_total++;
                        if (delay_mark[static_cast<size_t>(t)]) {
                            wait_delay++;
                        }
                        break;
                    default:  // 'W'
                        tot_w++; run++;
                        wait_total++;
                        if (delay_mark[static_cast<size_t>(t)]) {
                            wait_delay++;
                        }
                        break;
                }
                if (run > max_run) {
                    max_run = run;
                }
            }
            utils.push_back(static_cast<double>(active) / static_cast<double>(makespan));
            if (static_cast<double>(max_run) >= stuck_threshold) {
                stuck_agents++;
            }

            // Planner-side: что солвер запланировал + divergence vs actual.
            if (has_planner && js["plannerPaths"][a].is_string()) {
                const std::vector<char> pacts =
                        parse_agent_actions(js["plannerPaths"][a].get<std::string>());
                const int plim = std::min(static_cast<int>(pacts.size()), makespan);
                for (int t = 0; t < plim; t++) {
                    switch (pacts[static_cast<size_t>(t)]) {
                        case 'F':
                            p_f++;
                            planned_f++;
                            if (t >= static_cast<int>(acts.size()) ||
                                    acts[static_cast<size_t>(t)] != 'F') {
                                planned_f_rejected++;  // планировал F, исполнилось не-F
                            }
                            break;
                        case 'R': p_r++; break;
                        case 'C': p_c++; break;
                        case 'T': p_t++; break;
                        default:  p_w++; break;
                    }
                }
            }

            // Очистить delay-метки агента (reuse буфера).
            if (delay_used) {
                std::fill(delay_mark.begin(), delay_mark.end(), static_cast<char>(0));
            }
        }

        long long dead = 0;
        int first_dead_tick = -1;       // первый тик, где НИ ОДИН агент не сделал F (система замерла)
        int max_dead_run = 0;           // самая длинная непрерывная серия таких тиков
        int cur_dead_run = 0;
        for (int t = 0; t < makespan; t++) {
            if (!any_forward[static_cast<size_t>(t)]) {
                dead++;
                if (first_dead_tick < 0) {
                    first_dead_tick = t;
                }
                cur_dead_run++;
                if (cur_dead_run > max_dead_run) {
                    max_dead_run = cur_dead_run;
                }
            } else {
                cur_dead_run = 0;
            }
        }

        const long long tot_all = tot_f + tot_r + tot_c + tot_w + tot_t;
        const double nan_v = std::nan("");

        // Иерархическая структура js["metrics"] по компонентам (motion / planner /
        // ... расширяемо под scheduler / executor). benchmark.py разворачивает её
        // в CSV: motion.* → колонка <key>, остальные → <category>_<key>.
        ojson motion;
        motion["motion_ratio"] = tot_all > 0 ? static_cast<double>(tot_f) / static_cast<double>(tot_all) : 0.0;
        motion["rotation_overhead"] = tot_f > 0 ? static_cast<double>(tot_r + tot_c) / static_cast<double>(tot_f) : nan_v;
        motion["dead_tick_fraction"] = static_cast<double>(dead) / static_cast<double>(makespan);
        motion["util_std"] = stdev_safe(utils);
        motion["stuck_agent_pct_500t"] = n > 0 ? 100.0 * static_cast<double>(stuck_agents) / static_cast<double>(n) : 0.0;
        motion["congestion_share_of_wait"] =
                (has_delays && wait_total > 0)
                        ? static_cast<double>(wait_total - wait_delay) / static_cast<double>(wait_total)
                        : nan_v;
        motion["wait_total_ticks"] = wait_total;
        motion["forward_total"] = tot_f;
        motion["rotate_total"] = tot_r + tot_c;
        // Когда система впервые замерла и на сколько (per-field гейт: на здоровом
        // прогоне dead==0 → не эмитим, чтобы не плодить -1/0). dead_tick_fraction
        // даёт только суммарную долю; эти два — таймлайн застоя (где/насколько долго).
        if (dead > 0) {
            motion["first_dead_tick"] = first_dead_tick;
            motion["max_dead_run"] = max_dead_run;
        }

        ojson metrics;
        metrics["motion"] = motion;

        // Planner-side: что солвер РЕШИЛ (из plannerPaths) vs что исполнилось.
        if (has_planner) {
            const long long p_all = p_f + p_r + p_c + p_w + p_t;
            ojson planner;
            planner["motion_ratio"] = p_all > 0 ? static_cast<double>(p_f) / static_cast<double>(p_all) : nan_v;
            // Доля W/T, которые ПЛАНЕР сам поставил (не нашёл путь / паровозик).
            planner["wait_share"] = p_all > 0 ? static_cast<double>(p_w + p_t) / static_cast<double>(p_all) : nan_v;
            // Доля запланированных F, ставших не-F на исполнении (collision/executor gap).
            planner["f_reject_rate"] = planned_f > 0 ? static_cast<double>(planned_f_rejected) / static_cast<double>(planned_f) : nan_v;
            planner["forward_total"] = p_f;
            planner["wait_total"] = p_w + p_t;
            metrics["planner"] = planner;
        }

        // === Scheduler: из actualSchedule (change-log назначений) + events/tasks.
        if (js.contains("actualSchedule") && js["actualSchedule"].is_array()) {
            const auto &sched = js["actualSchedule"];
            const int ns = static_cast<int>(sched.size());
            long long idle_ticks = 0;
            const long long total_ticks = static_cast<long long>(ns) * makespan;
            long long real_assignments = 0;   // переходы агента в реальную задачу
            long long reassign_direct = 0;    // real→real без idle между (churn/preempt)
            for (int a = 0; a < ns; a++) {
                if (!sched[a].is_string()) {
                    continue;
                }
                const std::vector<std::pair<int, int>> pts = parse_schedule(sched[a].get<std::string>());
                for (size_t k = 0; k < pts.size(); k++) {
                    const int task = pts[k].second;
                    const int t0 = pts[k].first;
                    int t1 = (k + 1 < pts.size()) ? pts[k + 1].first : makespan;
                    if (t1 > makespan) {
                        t1 = makespan;
                    }
                    if (task < 0) {
                        idle_ticks += std::max(0, t1 - t0);
                    } else {
                        real_assignments++;
                        if (k > 0 && pts[k - 1].second >= 0) {
                            reassign_direct++;
                        }
                    }
                }
            }

            // Fairness: завершённые задачи на агента (последний seq задачи = финишёр).
            // tasks[]=[id, reveal_tick, [row0,col0,...]] → число локаций = len/2.
            // Задача завершена, когда max seq события == числу локаций (TaskManager).
            std::unordered_map<int, int> locs_len, reveal_tick;
            if (js.contains("tasks") && js["tasks"].is_array()) {
                for (const auto &t: js["tasks"]) {
                    if (t.is_array() && t.size() >= 3 && t[2].is_array()) {
                        const int tid = t[0].get<int>();
                        locs_len[tid] = static_cast<int>(t[2].size()) / 2;
                        reveal_tick[tid] = t[1].get<int>();
                    }
                }
            }
            std::unordered_map<int, int> last_seq, last_agent, last_t;
            if (js.contains("events") && js["events"].is_array()) {
                for (const auto &e: js["events"]) {
                    if (!e.is_array() || e.size() < 4) {
                        continue;
                    }
                    const int evt_t = e[0].get<int>();
                    const int agent = e[1].get<int>();
                    const int tid = e[2].get<int>();
                    const int seq = e[3].get<int>();
                    const auto it = last_seq.find(tid);
                    if (it == last_seq.end() || seq > it->second) {
                        last_seq[tid] = seq;
                        last_agent[tid] = agent;
                        last_t[tid] = evt_t;
                    }
                }
            }
            std::vector<int> per_agent(static_cast<size_t>(ns), 0);
            long long service_sum = 0;
            long long service_cnt = 0;
            std::vector<int> service_durations;  // reveal→finish на каждую завершённую задачу (для перцентилей)
            for (const auto &kv: last_seq) {
                const auto li = locs_len.find(kv.first);
                if (li != locs_len.end() && kv.second == li->second) {
                    const int a = last_agent[kv.first];
                    if (a >= 0 && a < ns) {
                        per_agent[static_cast<size_t>(a)]++;
                    }
                    const auto rv = reveal_tick.find(kv.first);
                    if (rv != reveal_tick.end()) {
                        const int dur = std::max(0, last_t[kv.first] - rv->second);
                        service_sum += dur;
                        service_cnt++;
                        service_durations.push_back(dur);
                    }
                }
            }
            const long long revealed = static_cast<long long>(locs_len.size());
            long long zero = 0, sum_tasks = 0;
            std::vector<double> tasks_d;
            tasks_d.reserve(static_cast<size_t>(ns));
            for (const int x: per_agent) {
                if (x == 0) {
                    zero++;
                }
                sum_tasks += x;
                tasks_d.push_back(static_cast<double>(x));
            }

            ojson scheduler;
            // Доля agent-тиков без задачи (-1). Высоко = scheduler не загружает флот.
            scheduler["idle_agent_share"] = total_ticks > 0 ? static_cast<double>(idle_ticks) / static_cast<double>(total_ticks) : nan_v;
            // Среднее число назначений реальных задач на агента (пропускная активность).
            scheduler["assignments_per_agent"] = ns > 0 ? static_cast<double>(real_assignments) / static_cast<double>(ns) : nan_v;
            // Доля назначений, где задача сменилась НА ДРУГУЮ без простоя (churn/preempt):
            // агент бросает задачу на полпути → разворот/двойной detour. Бич warehouse.
            scheduler["reassignment_rate"] = real_assignments > 0 ? static_cast<double>(reassign_direct) / static_cast<double>(real_assignments) : nan_v;
            // % агентов, не завершивших НИ ОДНОЙ задачи (starvation/несправедливость).
            scheduler["zero_task_pct"] = ns > 0 ? 100.0 * static_cast<double>(zero) / static_cast<double>(ns) : nan_v;
            // Среднее завершённых задач на агента + разброс (неравномерность загрузки).
            scheduler["tasks_per_agent_avg"] = ns > 0 ? static_cast<double>(sum_tasks) / static_cast<double>(ns) : nan_v;
            scheduler["tasks_per_agent_std"] = stdev_safe(tasks_d);
            // Среднее время «жизни» задачи: reveal → завершение (тики). Высоко =
            // задачи долго висят (медленный поток / агенты не доезжают).
            scheduler["avg_service_ticks"] = service_cnt > 0 ? static_cast<double>(service_sum) / static_cast<double>(service_cnt) : nan_v;
            // Перцентили времени жизни задачи (reveal→finish): среднее прячет правый
            // хвост (p50≪avg≪p99 = большинство быстро, единицы голодают). Тот же гейт,
            // что у avg_service_ticks (service_cnt>0).
            if (service_cnt > 0) {
                std::sort(service_durations.begin(), service_durations.end());
                scheduler["service_ticks_p50"] = percentile_sorted(service_durations, 0.50);
                scheduler["service_ticks_p90"] = percentile_sorted(service_durations, 0.90);
                scheduler["service_ticks_p99"] = percentile_sorted(service_durations, 0.99);
                scheduler["service_ticks_max"] = service_durations.back();
            }
            // % раскрытых задач, НЕ завершённых к концу прогона (backlog/затор).
            scheduler["unfinished_task_pct"] = revealed > 0 ? 100.0 * static_cast<double>(revealed - sum_tasks) / static_cast<double>(revealed) : nan_v;
            metrics["scheduler"] = scheduler;
        }

        // === Executor: время выполнения (из top-level executorTimes, мс/тик).
        if (js.contains("executorTimes") && js["executorTimes"].is_array() && !js["executorTimes"].empty()) {
            double sum = 0.0, mx = 0.0;
            long long cnt = 0;
            for (const auto &v: js["executorTimes"]) {
                if (v.is_number()) {
                    const double ms = v.get<double>();
                    sum += ms;
                    if (ms > mx) {
                        mx = ms;
                    }
                    cnt++;
                }
            }
            ojson executor;
            executor["avg_ms"] = cnt > 0 ? sum / static_cast<double>(cnt) : nan_v;
            executor["max_ms"] = mx;
            metrics["executor"] = executor;
        }

        // === Throughput: сколько задач завершено + КАК это менялось по времени.
        // Per-window rate (видно: сначала бодро, потом застряли) + cumulative +
        // q4/q1 (деградация: <1 замедлились, >1 разогнались). Из events+tasks.
        if (js.contains("events") && js["events"].is_array() &&
                js.contains("tasks") && js["tasks"].is_array()) {
            std::unordered_map<int, int> locs2;
            for (const auto &t: js["tasks"]) {
                if (t.is_array() && t.size() >= 3 && t[2].is_array()) {
                    locs2[t[0].get<int>()] = static_cast<int>(t[2].size()) / 2;
                }
            }
            std::unordered_map<int, int> mseq, mtick;
            for (const auto &e: js["events"]) {
                if (!e.is_array() || e.size() < 4) {
                    continue;
                }
                const int et = e[0].get<int>();
                const int tid = e[2].get<int>();
                const int seq = e[3].get<int>();
                const auto it = mseq.find(tid);
                if (it == mseq.end() || seq > it->second) {
                    mseq[tid] = seq;
                    mtick[tid] = et;
                }
            }
            std::vector<int> finish_ticks;
            for (const auto &kv: mseq) {
                const auto li = locs2.find(kv.first);
                // Задача завершена, когда max seq события == числу локаций L
                // (Task::is_finished: idx_next_loc==locations.size(); событие
                // финиша несёт seq=idx_next_loc=L, TaskManager.cpp:140-155). Раньше
                // тут было `== li->second - 1` → пропуск всех завершённых задач
                // (особенно одно-локационных) и finished ≪ numTaskFinished.
                if (li != locs2.end() && kv.second == li->second) {
                    finish_ticks.push_back(mtick[kv.first]);
                }
            }
            if (!finish_ticks.empty()) {
                constexpr int kWindows = 200;            // ~200 точек на графике
                const int win = std::max(1, (makespan + kWindows - 1) / kWindows);
                const int nbins = std::max(1, (makespan + win - 1) / win);
                std::vector<long long> per(static_cast<size_t>(nbins), 0);
                long long q1 = 0, q4 = 0;
                const int quarter = std::max(1, makespan / 4);
                for (const int t: finish_ticks) {
                    int b = t / win;
                    if (b >= nbins) {
                        b = nbins - 1;
                    }
                    per[static_cast<size_t>(b)]++;
                    if (t < quarter) {
                        q1++;
                    } else if (t >= makespan - quarter) {
                        q4++;
                    }
                }
                ojson tick = ojson::array(), finished = ojson::array(),
                      cumulative = ojson::array();
                long long cum = 0, peak = 0;
                for (int b = 0; b < nbins; b++) {
                    cum += per[static_cast<size_t>(b)];
                    tick.push_back((b + 1) * win);              // конец окна (sim-тик)
                    finished.push_back(per[static_cast<size_t>(b)]);  // завершено в окне (= rate)
                    cumulative.push_back(cum);                   // всего к этому тику
                    if (per[static_cast<size_t>(b)] > peak) {
                        peak = per[static_cast<size_t>(b)];
                    }
                }
                // Тик «разгона»: конец первого окна, где темп достиг ≥50% пикового —
                // после него система вышла на режим (отделяет warm-up).
                long long ramp_up_ticks = -1;
                for (int b = 0; b < nbins; b++) {
                    if (peak > 0 && 2 * per[static_cast<size_t>(b)] >= peak) {
                        ramp_up_ticks = static_cast<long long>(b + 1) * win;
                        break;
                    }
                }
                ojson series;
                series["tick"] = tick;
                series["finished"] = finished;        // завершено за окно (динамика темпа)
                series["cumulative"] = cumulative;    // накопительно (рост total)
                ojson thr;
                const long long finished_total = static_cast<long long>(finish_ticks.size());
                thr["finished"] = finished_total;     // всего завершено
                // q4/q1: деградация темпа (<1 замедлились, >1 разогнались). На коротких
                // прогонах q1≈0 (warm-up) → шум; гейтим: эмитим только если первая
                // четверть набрала ≥5% всех финишей, иначе nan (артефакт разгона).
                if (q1 > 0 && static_cast<double>(q1) >= 0.05 * static_cast<double>(finished_total)) {
                    thr["q4_q1_ratio"] = static_cast<double>(q4) / static_cast<double>(q1);
                } else {
                    thr["q4_q1_ratio"] = nan_v;
                }
                if (ramp_up_ticks >= 0) {
                    thr["ramp_up_ticks"] = ramp_up_ticks;
                }
                thr["window_ticks"] = win;
                thr["series"] = series;
                metrics["throughput"] = thr;
            }
        }

        // === Planner-агрегат за прогон → metrics.planner.<тип_планера> (под -DLORR_STATS;
        // без флага epibtx_observe — no-op → calls==0 → блок пропускается).
        // Namespace = ТОЧНЫЙ тип активного планера в lowercase: EPIBTX_LNS → planner.epibtx_lns,
        // PIBT → planner.pibt, CAUSAL_PIBT → planner.causal_pibt, PEPIBTX_LNS2 →
        // planner.pepibtx_lns2 и т.д. (один планер на прогон). Каждое поле гейтится по
        // НАЛИЧИЮ данных у этого солвера: op_* — у EPIBT/EPIBTX/MSEPIBTX(+_TICK)/EPIBTX_TICK;
        // recursion/lns/build/push-chain/phase — у EPIBTX-цепочки; mt_* — у PEPIBTX_LNS2;
        // solve_ms/planned_* — у всех (worker меряет). Дубль в planner.active.* — стабильный
        // mirror для CSV-колонок независимо от типа.
        {
            std::lock_guard<std::mutex> lk(epibtx_series_mutex());
            const auto &agg = epibtx_aggregate();
            if (agg.calls > 0) {
                std::string planner_ns = planner_type_to_string(
                        static_cast<PlannerType>(agg.planner_type));
                std::transform(planner_ns.begin(), planner_ns.end(), planner_ns.begin(),
                               [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
                const double calls = static_cast<double>(agg.calls);
                ojson ep;
                // Ядро (у всех): worker меряет solve_ms и считает planned_* из horizon.
                ep["calls"] = agg.calls;
                ep["solve_ms_avg"] = agg.solve_ms_sum / calls;
                ep["solve_ms_max"] = agg.solve_ms_max;
                const long long planned = agg.planned_forward_sum + agg.planned_wait_sum;
                ep["planned_wait_share"] = planned > 0 ? static_cast<double>(agg.planned_wait_sum) / static_cast<double>(planned) : nan_v;
                // Перебор операций (EPIBT/EPIBTX/MSEPIBTX(+_TICK)/EPIBTX_TICK).
                if (agg.op_considered_sum > 0) {
                    ep["op_considered_avg"] = static_cast<double>(agg.op_considered_sum) / calls;
                    ep["op_accepted_avg"] = static_cast<double>(agg.op_accepted_sum) / calls;
                    ep["op_accept_rate"] = static_cast<double>(agg.op_accepted_sum) / static_cast<double>(agg.op_considered_sum);
                }
                // Рекурсия build (EPIBTX-цепочка).
                if (agg.recursion_sum > 0) {
                    ep["recursion_avg"] = static_cast<double>(agg.recursion_sum) / calls;
                    ep["recursion_max"] = agg.recursion_max;
                }
                // LNS-свипы (EPIBTX_LNS / PEPIBTX_LNS; plain EPIBTX без LNS → нет).
                if (agg.lns_sweeps_sum > 0) {
                    ep["lns_sweeps_avg"] = static_cast<double>(agg.lns_sweeps_sum) / calls;
                    ep["lns_sweeps_max"] = agg.lns_sweeps_max;
                }
                // Build-исходы + push-chain (EPIBTX-цепочка).
                if (agg.build_total_sum > 0) {
                    ep["chain_depth_max"] = agg.chain_depth_max;
                    const double bt = static_cast<double>(agg.build_total_sum);
                    ep["build_total_avg"] = bt / calls;
                    ep["build_reject_share"] = static_cast<double>(agg.build_rejected_sum) / bt;
                    ep["build_timeout_share"] = static_cast<double>(agg.build_timeout_sum) / bt;
                    ep["accept_first_try_share"] = static_cast<double>(agg.build_accept_first_try_sum) / bt;
                    ep["accept_via_chain_share"] = static_cast<double>(agg.build_accept_via_chain_sum) / bt;
                }
                if (agg.push_chain_count_sum > 0) {
                    ep["push_chain_depth_avg"] = static_cast<double>(agg.push_chain_depth_sum_sum) / static_cast<double>(agg.push_chain_count_sum);
                }
                const long long final_total = agg.agents_wait_final_sum + agg.agents_move_final_sum;
                if (final_total > 0) {
                    ep["agents_wait_final_share"] = static_cast<double>(agg.agents_wait_final_sum) / static_cast<double>(final_total);
                    // Агентов, брошенных солвером на init (forced-F не зарезервировался):
                    // средн. на boundary. Всплеск = локальный gridlock, который планер
                    // не разрулил (≠ agents_wait_final: те выбрали W, эти пропущены).
                    ep["agents_skipped_init_avg"] = static_cast<double>(agg.agents_skipped_init_sum) / calls;
                }
                // Фазовые тайминги solve (EPIBTX-цепочка).
                if (agg.phase_solve_loop_us_sum > 0.0) {
                    ep["phase_solve_loop_ms_avg"] = agg.phase_solve_loop_us_sum / calls / 1000.0;
                    ep["phase_solve_loop_ms_max"] = static_cast<double>(agg.phase_solve_loop_us_max) / 1000.0;
                    ep["phase_cleanup_ms_avg"] = agg.phase_cleanup_us_sum / calls / 1000.0;
                    ep["phase_init_smart_dist_ms_avg"] = agg.phase_init_smart_dist_us_sum / calls / 1000.0;
                }
                // MT-LNS (PEPIBTX_LNS2): суммарная работа воркеров.
                if (agg.mt_iterations_sum > 0) {
                    ep["mt_iterations_avg"] = static_cast<double>(agg.mt_iterations_sum) / calls;
                    ep["mt_chains_accepted_avg"] = static_cast<double>(agg.mt_chains_accepted_sum) / calls;
                    ep["mt_committed_delta_avg"] = agg.mt_committed_delta_sum / calls;
                }
                if (!metrics.contains("planner")) {
                    metrics["planner"] = ojson::object();
                }
                metrics["planner"][planner_ns] = ep;
                metrics["planner"]["active"] = ep;  // стабильный mirror для CSV
            }
        }

        // === Scheduler-агрегат за прогон → metrics.scheduler.<тип_шедулера> (под
        // -DLORR_STATS; calls==0 → блок пропускается). Namespace = ТОЧНЫЙ тип шедулера
        // в lowercase: topk_hungarian_greedy / greedy / multi_greedy / hungarian_greedy /
        // ssp_greedy / lns / lns2 / default. Поле гейтится по наличию данных у этого
        // шедулера: free_*/fixed_taken/budget — у DpScheduler-семейства; mode/refine/
        // topk_unique — у TOPK; lns_* — у LNS/LNS2; calls/solve_ms/assigned — у всех.
        // Дубль в scheduler.active.* — стабильный mirror для CSV-колонок.
        {
            std::lock_guard<std::mutex> lk(scheduler_series_mutex());
            const auto &agg = scheduler_aggregate();
            if (agg.calls > 0) {
                std::string sched_ns = scheduler_type_to_string(
                        static_cast<SchedulerType>(agg.scheduler_type));
                std::transform(sched_ns.begin(), sched_ns.end(), sched_ns.begin(),
                               [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
                const double calls = static_cast<double>(agg.calls);
                ojson sa;
                // Ядро (у всех шедулеров).
                sa["calls"] = agg.calls;
                sa["solve_ms_avg"] = agg.solve_ms_sum / calls;
                sa["solve_ms_max"] = agg.solve_ms_max;
                sa["assigned_agents_avg"] = static_cast<double>(agg.assigned_agents_sum) / calls;
                sa["assigned_agents_max"] = agg.assigned_agents_max;
                sa["n_agents_max"] = agg.n_agents_max;
                // dp-common (DpScheduler-семейство): затор очереди + дефицит бюджета.
                if (agg.free_tasks_max > 0 || agg.free_robots_max > 0) {
                    sa["free_tasks_avg"] = static_cast<double>(agg.free_tasks_sum) / calls;
                    sa["free_tasks_max"] = agg.free_tasks_max;
                    sa["free_robots_avg"] = static_cast<double>(agg.free_robots_sum) / calls;
                    sa["free_robots_max"] = agg.free_robots_max;
                    sa["fixed_taken_avg"] = static_cast<double>(agg.fixed_taken_sum) / calls;
                    // avg/min бюджета — по run'ам с реальной DP-работой (budget_runs),
                    // без tick0 DEFAULT-нуля (см. scheduler_series.hpp).
                    sa["solve_budget_remaining_us_avg"] = agg.budget_runs > 0 ? agg.solve_budget_remaining_us_sum / static_cast<double>(agg.budget_runs) : nan_v;
                    if (agg.budget_seen) {
                        sa["solve_budget_remaining_us_min"] = agg.solve_budget_remaining_us_min;
                    }
                }
                // TOPK-специфика: сполз ли в greedy-fallback (hungarian_share) + объём
                // кандидат-задач (topk_unique). refine_churn гейтим ОТДЕЛЬНО по своей
                // сумме — refine выключен по умолчанию, иначе вечный 0-столбец.
                if (agg.mode_known_runs > 0) {
                    sa["hungarian_share"] = static_cast<double>(agg.hungarian_runs) / static_cast<double>(agg.mode_known_runs);
                    sa["topk_unique_tasks_avg"] = static_cast<double>(agg.topk_unique_tasks_sum) / calls;
                }
                if (agg.refine_churn_sum > 0) {
                    sa["refine_churn_avg"] = static_cast<double>(agg.refine_churn_sum) / calls;
                }
                // LNS-специфика (объём оптимизации).
                if (agg.lns_iters_sum > 0) {
                    sa["lns_iters_avg"] = static_cast<double>(agg.lns_iters_sum) / calls;
                    sa["lns_accepted_avg"] = static_cast<double>(agg.lns_accepted_sum) / calls;
                }
                // rebuild_dp starvation (DpScheduler-семейство): rdp_exit_deadline>0 =
                // воркер бросил пересборку dp[r] по дедлайну → назначения на устаревших
                // дистанциях. coverage = processed/free_robots (на флагмане deadline=0 = здоров).
                if (agg.rdp_robots_processed_sum > 0) {
                    sa["rdp_exit_deadline_sum"] = agg.rdp_exit_deadline_sum;
                    sa["rdp_exit_deadline_avg"] = static_cast<double>(agg.rdp_exit_deadline_sum) / calls;
                    sa["rdp_robots_processed_avg"] = static_cast<double>(agg.rdp_robots_processed_sum) / calls;
                }
                // TOPK Hungarian real/dummy + тайминги. dummy_share растёт = matcher не
                // находит реальных top-K задач → greedy step-4 (ТИХИЙ сполз в greedy при
                // mode_used==1, чего mode_used не видит). build vs JV = где «горит» solve_ms.
                const long long hungarian_total = agg.hungarian_assigned_real_sum + agg.hungarian_assigned_dummy_sum;
                if (hungarian_total > 0) {
                    sa["hungarian_assigned_real_avg"] = static_cast<double>(agg.hungarian_assigned_real_sum) / calls;
                    sa["hungarian_assigned_dummy_avg"] = static_cast<double>(agg.hungarian_assigned_dummy_sum) / calls;
                    sa["hungarian_dummy_share"] = static_cast<double>(agg.hungarian_assigned_dummy_sum) / static_cast<double>(hungarian_total);
                    sa["topk_build_ms_avg"] = agg.topk_build_ms_sum / calls;
                    sa["hungarian_ms_avg"] = agg.hungarian_ms_sum / calls;
                }
                if (!metrics.contains("scheduler")) {
                    metrics["scheduler"] = ojson::object();
                }
                metrics["scheduler"][sched_ns] = sa;
                metrics["scheduler"]["active"] = sa;  // стабильный mirror для CSV
            }
        }

        // === Executor-агрегат за прогон → metrics.executor.<тип_executor'а> (под
        // -DLORR_STATS; calls==0 → блок пропускается). Namespace = ТОЧНЫЙ тип executor'а
        // в lowercase: priority_tpg / rolling / chain_push / smart / default. + executor.active
        // (стабильный mirror для CSV). avg_ms/max_ms (из executorTimes, выше) остаются плоско
        // на metrics.executor (универсальный wall-time, не из этого канала). ВАЖНО: диагностика
        // считается на уровне диспатча next_command (поведение флота: go/stop/stuck/delay/
        // headguard) — одинаковая по форме для всех executor-политик; namespace по типу — для
        // консистентности с planner.<тип>/scheduler.<тип>. В STEP-режиме политика executor'а
        // обходится (EPIBTX отдаёт horizon напрямую), тип = сконфигурированный.
        {
            std::lock_guard<std::mutex> lk(executor_series_mutex());
            const auto &agg = executor_aggregate();
            if (agg.calls > 0) {
                std::string exec_ns = executor_type_to_string(
                        static_cast<ExecutorType>(agg.executor_type));
                std::transform(exec_ns.begin(), exec_ns.end(), exec_ns.begin(),
                               [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
                const double calls = static_cast<double>(agg.calls);
                ojson ex;
                ex["calls"] = agg.calls;
                ex["agents_go_avg"] = static_cast<double>(agg.agents_go_sum) / calls;
                ex["agents_go_max"] = agg.agents_go_max;
                ex["agents_stop_avg"] = static_cast<double>(agg.agents_stop_sum) / calls;
                ex["agents_stop_max"] = agg.agents_stop_max;
                ex["n_agents_max"] = agg.n_agents_max;
                // Диагностика давления/застоя по тикам (head-conflict, delay, soft-deadlock).
                ex["headguard_rewrites_avg"] = static_cast<double>(agg.headguard_rewrites_sum) / calls;
                ex["headguard_rewrites_max"] = agg.headguard_rewrites_max;
                ex["agents_in_delay_avg"] = static_cast<double>(agg.agents_in_delay_sum) / calls;
                ex["agents_in_delay_max"] = agg.agents_in_delay_max;
                ex["agents_stuck_avg"] = static_cast<double>(agg.agents_stuck_sum) / calls;
                ex["agents_stuck_max"] = agg.agents_stuck_max;
                if (!metrics.contains("executor")) {
                    metrics["executor"] = ojson::object();
                }
                metrics["executor"][exec_ns] = ex;
                metrics["executor"]["active"] = ex;  // стабильный mirror для CSV
            }
        }

        // === Environment per-tick агрегат → metrics.environment.* (под -DLORR_STATS;
        // без флага environment_observe — no-op → calls==0 → блок пропускается).
        // Физическое состояние карты по тикам: агентов в движении / в ожидании
        // (снимок env->system_states, не executor-команды). occupied_cells убрана:
        // == n_agents всегда (агенты не делят клетку), нулевая диагностичность.
        {
            std::lock_guard<std::mutex> lk(environment_series_mutex());
            const auto &agg = environment_aggregate();
            if (agg.calls > 0) {
                ojson env;
                env["calls"] = agg.calls;
                env["agents_moving_avg"] = static_cast<double>(agg.agents_moving_sum) / static_cast<double>(agg.calls);
                env["agents_moving_max"] = agg.agents_moving_max;
                env["agents_waiting_avg"] = static_cast<double>(agg.agents_waiting_sum) / static_cast<double>(agg.calls);
                env["agents_waiting_max"] = agg.agents_waiting_max;
                metrics["environment"] = env;
            }
        }

        // === Planner dispatch-агрегат → metrics.planner.dispatch. Собирается ВНУТРИ
        // straple::bridge::detail::Planner (planner_dispatch.cpp) на каждый solver-run.
        // Наполняется только в PlannerMode::DEFAULT (bridge-driven); в STEP/TICK calls==0.
        {
            const auto &pm = straple::bridge::detail::active_planner_metrics();
            if (pm.calls > 0) {
                ojson dp;
                dp["calls"] = static_cast<long long>(pm.calls);
                dp["solve_ms_avg"] = pm.solve_ms_sum / static_cast<double>(pm.calls);
                dp["solve_ms_max"] = pm.solve_ms_max;
                dp["horizon_cells_avg"] =
                        static_cast<double>(pm.horizon_cells_sum) / static_cast<double>(pm.calls);
                dp["empty_share"] =
                        static_cast<double>(pm.empty_runs) / static_cast<double>(pm.calls);
                if (!metrics.contains("planner")) {
                    metrics["planner"] = ojson::object();
                }
                metrics["planner"]["dispatch"] = dp;
            }
        }

        // === Scheduler dispatch-агрегат → metrics.scheduler.dispatch. Собирается ВНУТРИ
        // straple::bridge::detail::Scheduler (scheduler_dispatch.cpp) на каждый scheduler-run.
        // В отличие от planner.dispatch.* (0 в STEP-режиме), scheduler гоняется на S-треке
        // каждый scheduler-tick, поэтому наполняется и в стандартном smoke.
        {
            const auto &sm = straple::bridge::detail::active_scheduler_metrics();
            if (sm.calls > 0) {
                ojson sd;
                sd["calls"] = static_cast<long long>(sm.calls);
                sd["solve_ms_avg"] = sm.solve_ms_sum / static_cast<double>(sm.calls);
                sd["solve_ms_max"] = sm.solve_ms_max;
                sd["assigned_agents_avg"] =
                        static_cast<double>(sm.assigned_agents_sum) / static_cast<double>(sm.calls);
                sd["update_ms_avg"] = sm.update_ms_sum / static_cast<double>(sm.calls);
                sd["rebuild_dp_ms_avg"] = sm.rebuild_dp_ms_sum / static_cast<double>(sm.calls);
                sd["solve_phase_ms_avg"] = sm.solve_phase_ms_sum / static_cast<double>(sm.calls);
                if (!metrics.contains("scheduler")) {
                    metrics["scheduler"] = ojson::object();
                }
                metrics["scheduler"]["dispatch"] = sd;
            }
        }

        // === EPIBTX per-boundary серии (под -DLORR_STATS, т.е. по дефолту вкл.,
        // submission/compile.sh OFF): рекурсия (число+глубина), LNS-свипы, planned
        // F/W, solve_ms ПО ТИКАМ — кривые «как работал планер» для
        // scripts/metrics_viewer.html.
#ifdef LORR_STATS
        {
            std::lock_guard<std::mutex> lk(epibtx_series_mutex());
            const auto &data = epibtx_series_data();
            if (!data.empty()) {
                ojson tk = ojson::array(), rec = ojson::array(), pf = ojson::array(),
                      pw = ojson::array(), na = ojson::array(), sm = ojson::array(),
                      cd = ojson::array(), ls = ojson::array(), brj = ojson::array(),
                      bto = ojson::array(), opc = ojson::array(), opa = ojson::array(),
                      awf = ojson::array(), psl = ojson::array(), ski = ojson::array();
                for (const auto &s: data) {
                    tk.push_back(s.tick);
                    rec.push_back(s.recursion);
                    pf.push_back(s.planned_forward);
                    pw.push_back(s.planned_wait);
                    na.push_back(s.n_agents);
                    sm.push_back(s.solve_ms);
                    cd.push_back(s.max_chain_depth);
                    ls.push_back(s.lns_sweeps);
                    brj.push_back(s.build_rejected);
                    bto.push_back(s.build_timeout);
                    opc.push_back(s.op_considered);
                    opa.push_back(s.op_accepted);
                    awf.push_back(s.agents_wait_final);
                    ski.push_back(s.agents_skipped_init);
                    psl.push_back(s.phase_solve_loop_us);
                }
                ojson series;
                series["tick"] = tk;
                series["recursion"] = rec;
                series["chain_depth"] = cd;
                series["lns_sweeps"] = ls;
                series["planned_forward"] = pf;
                series["planned_wait"] = pw;
                series["n_agents"] = na;
                series["solve_ms"] = sm;
                series["build_rejected"] = brj;
                series["build_timeout"] = bto;
                series["op_considered"] = opc;
                series["op_accepted"] = opa;
                series["agents_wait_final"] = awf;
                series["agents_skipped_init"] = ski;
                series["phase_solve_loop_us"] = psl;
                if (!metrics.contains("planner")) {
                    metrics["planner"] = ojson::object();
                }
                metrics["planner"]["series"] = series;
            }
        }
#endif

        // === Scheduler per-tick серии → metrics.scheduler.series (под -DLORR_STATS):
        // solve_ms, назначенные/всего агентов ПО scheduler-run'ам — кривые «как
        // работал шедулер» для scripts/metrics_viewer.html.
#ifdef LORR_STATS
        {
            std::lock_guard<std::mutex> lk(scheduler_series_mutex());
            const auto &data = scheduler_series_data();
            if (!data.empty()) {
                ojson tk = ojson::array(), sm = ojson::array(), aa = ojson::array(),
                      na = ojson::array(), mu = ojson::array(), rc = ojson::array(),
                      ft = ojson::array(), br = ojson::array();
                for (const auto &s: data) {
                    tk.push_back(s.tick);
                    sm.push_back(s.solve_ms);
                    aa.push_back(s.assigned_agents);
                    na.push_back(s.n_agents);
                    mu.push_back(s.mode_used);
                    rc.push_back(s.refine_churn);
                    ft.push_back(s.free_tasks);
                    br.push_back(s.solve_budget_remaining_us);
                }
                ojson series;
                series["tick"] = tk;
                series["solve_ms"] = sm;
                series["assigned_agents"] = aa;
                series["n_agents"] = na;
                series["mode_used"] = mu;
                series["refine_churn"] = rc;
                series["free_tasks"] = ft;
                series["solve_budget_remaining_us"] = br;
                if (!metrics.contains("scheduler")) {
                    metrics["scheduler"] = ojson::object();
                }
                metrics["scheduler"]["series"] = series;
            }
        }
#endif

        // === Executor per-tick серии → metrics.executor.series (под -DLORR_STATS):
        // агентов поехало/встало ПО sim-тикам — кривые поведения диспатча для
        // scripts/metrics_viewer.html.
#ifdef LORR_STATS
        {
            std::lock_guard<std::mutex> lk(executor_series_mutex());
            const auto &data = executor_series_data();
            if (!data.empty()) {
                ojson tk = ojson::array(), go = ojson::array(), st = ojson::array(),
                      na = ojson::array(), hg = ojson::array(), idl = ojson::array(),
                      stk = ojson::array();
                for (const auto &s: data) {
                    tk.push_back(s.tick);
                    go.push_back(s.agents_go);
                    st.push_back(s.agents_stop);
                    na.push_back(s.n_agents);
                    hg.push_back(s.headguard_rewrites);
                    idl.push_back(s.agents_in_delay);
                    stk.push_back(s.agents_stuck);
                }
                ojson series;
                series["tick"] = tk;
                series["agents_go"] = go;
                series["agents_stop"] = st;
                series["n_agents"] = na;
                series["headguard_rewrites"] = hg;
                series["agents_in_delay"] = idl;
                series["agents_stuck"] = stk;
                if (!metrics.contains("executor")) {
                    metrics["executor"] = ojson::object();
                }
                metrics["executor"]["series"] = series;
            }
        }
#endif

        // === Environment per-tick серии → metrics.environment.series (под
        // -DLORR_STATS): агентов в движении / в ожидании ПО sim-тикам — кривые
        // физического состояния карты для scripts/metrics_viewer.html.
#ifdef LORR_STATS
        {
            std::lock_guard<std::mutex> lk(environment_series_mutex());
            const auto &data = environment_series_data();
            if (!data.empty()) {
                ojson tk = ojson::array(), mv = ojson::array(), wt = ojson::array();
                for (const auto &s: data) {
                    tk.push_back(s.tick);
                    mv.push_back(s.agents_moving);
                    wt.push_back(s.agents_waiting);
                }
                ojson series;
                series["tick"] = tk;
                series["agents_moving"] = mv;
                series["agents_waiting"] = wt;
                if (!metrics.contains("environment")) {
                    metrics["environment"] = ojson::object();
                }
                metrics["environment"]["series"] = series;
            }
        }
#endif

        js["metrics"] = metrics;

        {
            std::ofstream out(out_json_path);
            if (out.is_open()) {
                out << js.dump();
            }
        }

        const auto t_end = std::chrono::steady_clock::now();
        const long ms = std::chrono::duration_cast<std::chrono::milliseconds>(t_end - t_start).count();
        std::fprintf(stderr, "[motion_metrics] n=%d makespan=%d planner=%d computed+written in %ld ms\n",
                n, makespan, has_planner ? 1 : 0, ms);
    } catch (...) {
        // Диагностика не должна валить прогон.
    }
#endif
}

} // namespace straple
