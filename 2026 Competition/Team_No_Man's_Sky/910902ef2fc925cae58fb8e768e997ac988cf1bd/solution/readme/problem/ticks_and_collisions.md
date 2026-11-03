# Система тиков и коллизий в LORR

> Низкоуровневое описание того, как симулятор LORR (см. `inc/Counter.h`,
> `src/ActionModel.cpp`, `inc/States.h`) работает с тиками, как один
> primitive (F/R/C) растягивается на несколько тиков, и какие физические
> ограничения это накладывает на планировщик.

---

## 1. Базовые понятия

### 1.1. Тик (tick)

Тик — атомарная единица времени симуляции. На каждый тик каждый
агент исполняет ровно одно из:
- `F` (FORWARD) — намерение шагнуть вперёд
- `R` (CR) — намерение повернуть по часовой
- `C` (CCR) — намерение повернуть против часовой
- `W` (WAIT) — стоять

«Намерение» потому что симулятор может его отвергнуть и заменить на W
(если другой агент конфликтует и т.п. — см. §6).

### 1.2. Primitive (action)

Primitive = логическое атомарное действие агента: «один шаг F», «один
поворот на 90° R», «один поворот на 90° C», «вейт W». В терминах
robots в нашем коде это `Robot::primitive_phase`.

**Один primitive занимает Δ = `action_cost` тиков** (Δ обычно 10 для
warehouse, 1 для simple). На каждом из этих Δ тиков симулятор должен
получить **одну и ту же команду** (или `W`, который пауза). Δ — это
свойство map'а / config'а, не агента.

WAIT — особенный: его длительность 1 тик (можно прервать каждый тик).

### 1.3. Counter (счётчик внутри primitive)

`Counter.count` = номер текущего тика внутри текущего primitive,
counting from 0. `Counter.maxCount = Δ`.

```cpp
// inc/Counter.h:9-22
bool tick() {
    count++;
    if (count >= maxCount) {
        count = 0;
        return true;        // primitive завершён
    }
    return false;            // primitive продолжается
}
```

Сразу после старта primitive: count=0 → tick() → count=1 (или сброс
если Δ=1: count=1 ≥ 1 → возврат true и сброс count=0).

В **момент между тиками** (когда planner работает!) count имеет смысл:
**сколько тиков уже прошло с начала current primitive** (0..Δ-1).

| count    | смысл                                          |
|----------|------------------------------------------------|
| 0        | primitive не активен (free) или только начал  |
| 1..Δ-2   | primitive в процессе, ещё несколько тиков     |
| Δ-1      | следующий tick() добьёт primitive до конца    |

> count=Δ невозможен: если бы достиг — tick() уже сбросил его в 0.

---

## 2. Семантика F (FORWARD)

См. `src/ActionModel.cpp:472-483`, `inc/Counter.h`, `src/Simulator.cpp`.

### 2.1. Где находится агент во время F

Допустим агент в начале primitive стоит на cell `prev` с ориентацией
`dir`, и primitive это FORWARD. Цель — `next = prev + moves[dir]`.

**На тиках с count=0..Δ-2 (то есть в течение Δ-1 первых тиков):**
`location` = `prev`. Агент **физически в prev**. Visualisation
интерполирует положение между prev и next (см. `get_real_locations` —
`x += frac` где `frac = count/maxCount`), но в дискретном grid он на prev.

**На тике count=Δ-1 (последний):**
- В начале tick'а: `location = prev`, `count = Δ-1`.
- Симулятор вызывает `result_state` → `tick()` → возвращает true.
- В конце тика: `location = next`, `count = 0`, `current_action = NA`.

Значит **переход между cell происходит в самом конце тика count=Δ-1**.
Со следующего тика `count=0` агент уже в next и primitive завершён.

### 2.2. Какие cell заняты во время F

| тик внутри F  | location | edge prev→next         | next  |
|---------------|----------|------------------------|-------|
| 0             | prev     | в процессе (transit)   | свободен |
| 1             | prev     | в процессе             | свободен |
| ...           | prev     | в процессе             | свободен |
| Δ-2           | prev     | в процессе             | свободен |
| Δ-1 (момент перехода) | prev → next | финализируется    | занимается в конце |

### 2.3. Что это значит для других агентов

Чтобы **никто не пересёкся с агентом A, делающим F prev → next**,
другие агенты в течение всего primitive (Δ тиков) НЕ должны:
- стоять / находиться на `prev` (A там)
- стоять / находиться на `next` (A туда придёт в конце последнего тика)
- проходить через тот же edge `prev → next` (A на нём)
- проходить через встречный edge `next → prev` (head-on swap)
- въезжать в `prev` сбоку (`prev_left → prev`, `prev_right → prev`) —
  potentially overlap при interpolation
- выезжать из `next` сбоку (`next → next_left`, `next → next_right`) —
  potentially overlap

Это **6 directed edges**, которые EPIBTX/EPIBTX_TICK блокирует.

### 2.4. Sanity check (`ActionModel::sanity_check_states`)

Симулятор сам проверяет: после финального движения не должно быть
двух агентов в overlapping bounding box. Если planner допустит
конфликт — симулятор выкинет runtime_error при попытке применить
actions.

---

## 3. Семантика R / C (rotate)

См. `src/ActionModel.cpp:484-510`.

### 3.1. Где находится агент во время R / C

`location` НЕ меняется на протяжении всего primitive. Меняется только
`orientation`, и только в конце последнего тика (count=Δ-1):
```cpp
if (next.counter.tick())  // count=Δ-1 → tick=true
{
    new_orientation = (prev.orientation + 1) % 4;  // R
    next.current_action = Action::NA;
}
```

Все Δ тиков агент стоит на `prev` cell. Никаких edges не использует.

### 3.2. Что это значит для других агентов

Cell `prev` занята агентом A на **все** Δ тиков. Никто не может туда
ни въехать, ни через неё пройти. Edges из/в prev НЕ блокируются
агентом A напрямую (он не на edge), но другие агенты не могут
«пройти через prev» — это уже vertex collision.

---

## 4. Семантика W (wait)

`W` — особый primitive длительностью 1 тик. Если агент получил W, его
state не меняется (location, orientation, count, primitive_phase
сохраняются). На следующем тике planner может выбрать другое действие.

См. `ActionModel.cpp:511-514`:
```cpp
else  // executed_action == W
{
    next.current_action = prev.counter.count > 0 ? prev.current_action : Action::NA;
}
```

### 4.1. W и in-progress primitive

**Если агент уже в середине F/R/C (count > 0)** и planner подаёт `W`:
агент просто пропускает этот тик, primitive **замораживается**
(`count` не растёт). `prev.current_action` сохраняется. На следующем
тике planner может снова подать F/R/C и primitive продолжится.

Это значит W — **единственный** способ приостановить in-progress
primitive (см. ActionModel:461-470: любая команда кроме W трактуется
как продолжение текущего primitive).

### 4.2. W у free агента

Если count=0 (агент free), W = просто стоять 1 тик. Никаких
side-effects.

### 4.3. Где находится агент во время W

Точно там же, где был — на prev cell. Cell prev занят, edges нет.

---

## 5. Что значит «in-progress агент» для planner'а

В нашем коде `Robot::primitive_phase` сохраняет, что агент сейчас делает:
- `WAIT` ⇔ count=0, агент free, planner может выбрать любой next primitive.
- `FORWARD` ⇔ count>0, агент в середине F prev→next. Planner **обязан**
  подать F (или W) на следующий tick.
- `ROTATE` ⇔ count>0, агент в середине R. Planner обязан подать R или W.
- `COUNTER_ROTATE` ⇔ count>0, агент в середине C. Planner обязан подать C или W.

Planner НЕ может «отменить» in-progress F и заменить его на R: симулятор
проигнорирует команду R и доделает F. Это и есть инвариант, который
кодирует `primitive_lock_allows` в EPIBTX.

---

## 6. Resolve order: ActionModel `step()`

Когда все агенты подали свои intentions (на текущий тик), `ActionModel::step`
их разрешает (`src/ActionModel.cpp:670-794`):

1. Для каждого агента вычисляется `requested_state` (если intention
   будет успешно применён) и `wait_state` (если будет W).
2. Считаются bounding box overlap: какие другие агенты могут быть
   физически рядом.
3. Для каждой пары (i, j) проверяется `moving_boxes_collide` — не
   пересекаются ли swept volumes движений.
4. Если конфликт → resolve_agent_recursive выбирает кому уступить.
   Поверженному агенту intention заменяется на W.
5. Если есть directed cycle (A ждёт B, B ждёт A) — оба waitят и
   логируется warning.

**Ключевое следствие:** если planner подаст конфликтные intentions —
симулятор не выкинет ошибку, но просто **некоторых агентов отправит в W**.
Это снижает throughput. Цель planner'а — минимизировать такие случаи
(резервации EPIBTX_TICK именно для этого).

---

## 7. Таблица «робот делает X → другие НЕ могут делать Y»

Допустим, **робот A** в данный тик `t` (где t лежит в его primitive):
- prev = его текущая cell в начале тика
- next = куда он перейдёт по завершении (для F)
- prev_perp_l, prev_perp_r = клетки слева/справа от prev по оси движения
- next_perp_l, next_perp_r = клетки слева/справа от next

| Действие A в тик t | Cell prev | Cell next | Cell prev_perp_l/r | Cell next_perp_l/r |
|--------------------|-----------|-----------|---------------------|---------------------|
| F (любой тик primitive) | OCC (кто-то ещё в prev → conflict)            | OCC только в момент перехода (последний тик primitive) | NO entry into prev (perp F → prev) | NO exit from next (F next → perp) |
| R / C              | OCC (кто-то въезжающий в prev → conflict)    | —             | OCC (никаких въездов в prev допустимы) | — |
| W                  | OCC                                            | —             | OCC                                    | — |

«OCC» = «робот B не может ОДНОВРЕМЕННО находиться в этой cell» (физический conflict).

### 7.1. Конкретные запреты для робота B

Если **A делает F prev_A → next_A в окне тиков `[ts, te]`**:

| B хочет ...                                    | Когда конфликт                          |
|-------------------------------------------------|-----------------------------------------|
| Стоять (W) на `prev_A`                          | в любой тик из `[ts, te-1]`             |
| Стоять (W) на `next_A`                          | в тик `te` (момент перехода A)          |
| F с `prev_A` как prev (тоже двигается из prev_A)| невозможно — в prev только один агент   |
| F в `next_A` (т.е. B хочет тоже придти в next_A)| тик `te` (оба придут в одну cell)       |
| F с `next_A → prev_A` (head-on)                 | тик пересечения swept volumes (typically `te`) |
| F перпендикулярно: `prev_perp → prev_A`         | тик пересечения (cross-flow into prev)  |
| F перпендикулярно: `next_A → next_perp`         | тик пересечения (cross-flow out of next)|
| R / C в `prev_A`                                 | в любой тик из `[ts, te-1]`             |
| R / C в `next_A`                                 | в тик `te`                               |

Все эти запреты модель EPIBTX_TICK кодирует через **vertex tick reservations**
(`prev_A` на `[ts, te-1]`, `next_A` на тик `te`) и **directed edge tick reservations**
(6 edges на тик `te`).

Если **A делает R / C / W на `prev_A` в окне `[ts, te]`**:

| B хочет ...                                    | Когда конфликт                  |
|------------------------------------------------|---------------------------------|
| Стоять (W) на `prev_A`                         | в любой тик из `[ts, te]`       |
| F в `prev_A` (B приходит в prev_A)              | в тик прибытия B в prev_A       |
| F из `prev_A` (невозможно — там только A)       | always, но B и не сможет        |

EPIBTX_TICK: только vertex `prev_A` на `[ts, te]`. Никаких edges.

---

## 8. Δ-зависимые особенности

### 8.1. Δ = 1 (simple map, action_cost=1)

Каждый primitive занимает 1 тик. Все Δ-зависимые таблицы выше
вырождаются: `[ts, te] = [t, t]`, момент перехода = тот же тик.

Это **в точности** EPIBTX-семантика (per-action depth = per-tick depth).

### 8.2. Δ = 10 (warehouse_small, action_cost=10)

Один primitive 10 тиков. Один полный horizon depth=3 = 30 тиков. Cell
prev_A занят 9 тиков (count=0..8), cell next_A занят 1 тик (count=9).

Это окно 9 тиков на prev_A — **много** места для другого агента
просочиться: если робот B сзади приехал в prev_A в тик 9 (когда A
там в свой 9-й тик count=8 → ещё 1 до перехода), B уже late, А ушёл.
Если B приедет в prev_A в тик 10 — там уже свободно. Это и есть
паровозик.

### 8.3. In-progress F с count=Δ-1 (одно osталось)

Примитив завершится в тек тике (Δ_d=1). prev_A занят 1 тик, next_A
занят тот же тик. После этого тика A уже в next_A — может начать новый
primitive (например R или F).

EPIBTX_TICK для такого in-progress robota:
- Δ_0 = 1
- На тике 0: prev_A резерв + next_A резерв + 6 edges резерв
- На тике 1+ : A уже в next_A, который становится новым prev для op[1]

---

## 9. Резюме практических правил для planner'а

1. **Cell-conflict prevention**: для каждой cell c и каждого тика t —
   максимум один агент может туда «приходить» в этот тик и максимум один
   «находиться» в этот тик. Если cell-сидение и cell-приход совпадают —
   конфликт (хотя в самом краешке тика «приходящий» вытесняет «сидящего»;
   в строгой модели per-tick это конфликт всегда).

2. **Edge-conflict prevention**: для каждого directed edge e и каждого
   тика t — максимум один агент может его использовать в этот тик
   (момент перехода F).

3. **In-progress invariant**: если у агента count>0, его op[0]
   обязан совпадать с его primitive_phase (F/R/C). Любая другая команда
   будет проигнорирована.

4. **W-special**: W единственный способ приостановить in-progress, но
   это «теряет» тик и потом всё равно надо доделать primitive. EPIBTX_TICK
   не использует W в плане: wait выражается как пустая op "" (стоять весь
   горизонт).

5. **Адаптивность через перепланирование**: каждый тик planner
   запускается заново. Если он на этом такте zaplanned hold, но через
   тик ситуация изменилась — на следующем тике он может zaplanned
   движение. Поэтому «стоять весь горизонт» не значит «стоять 30 тиков»
   физически — значит «не двигайся в этом окне planner'а».
