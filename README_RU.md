# gpib-core

[English](README.md) | [Русский](README_RU.md)

Переносимое ядро протокола IEEE 488.1/488.2 (GPIB) для микроконтроллеров.

**[Quickstart (EN)](QUICKSTART.md) | [Quickstart (RU)](QUICKSTART_RU.md)**

- **Язык:** C11, без кучи, один статический контекст (2200/1328 байт full/min)
- **Роли:** Контроллер и Прибор из одной кодовой базы (`GPIB_CFG_ROLE`)
- **Стандарты:** IEEE 488.1-1987 (все интерфейсные функции) + IEEE 488.2-1992 (протоколы контроллера, Module E)
- **Верификация:** 877 427 проверок, 0 отказов; независимый wire-оракул + chaos-стресс + мутационные регрессии

[Диагностика автоматов и аварийные снимки](docs/GPIB_MONITOR_RU.md) · [Ревизия 27. Транзакции, очереди, владение буферами и ACK](docs/GPIB_RESOURCES_RU.md)

[Настройки роли и профиля](include/gpib/gpib_config.h) · [R28. Диагностика IEEE 488.2 и ошибки SCPI](docs/GPIB_4882_DIAG_RU.md)

## Быстрый старт

```
powershell -ExecutionPolicy Bypass -File build.ps1
```

Семь бинарников, все должны выйти с кодом 0:

| Бинарник | Проверок | Назначение |
|---|---|---|
| `test_s1` | 644 041 | Роль контроллера: 48 наборов (lifecycle, ledger, FSM, E2E, оракул, chaos-стресс) |
| `test_device` | 233 209 | Роль прибора: E2E против симулированного контроллера |
| `matrix_c/d_full/min` | 2 × 35 + 2 × 33 | CI-матрица роль x профиль с отчётом RAM |
| `test_bigcfg` | 41 | Граничная конфигурация compile-time |

Один сюит: `build\test_s1.exe --suite oracle` (или `stress`, `lineexec` и т.д.)

[Матрица соответствия SH и AH](docs/IEEE488_SH_AH_RU.md) · [Матрица T, TE, L и LE](docs/IEEE488_T_TE_L_LE_RU.md) · [Матрица SR, RL, DC и DT](docs/IEEE488_SR_RL_DC_DT_RU.md) · [Матрица PP](docs/IEEE488_PP_RU.md) · [Матрица C](docs/IEEE488_C_RU.md) · [Асинхронные события](docs/IEEE488_ASYNC_RU.md) · [IEEE 488.2 §16](docs/IEEE488_2_16_RU.md) · [IEEE 488.2 §17](docs/IEEE488_2_17_RU.md) · [IEEE 488.2 §§6–9](docs/IEEE488_2_6_9_RU.md) · [IEEE 488.2 §10](docs/IEEE488_2_10_RU.md) · [IEEE 488.2 §11](docs/IEEE488_2_11_RU.md) · [IEEE 488.2 §12](docs/IEEE488_2_12_RU.md) · [IEEE 488.1 §2.13 и буферы 4 КиБ](docs/IEEE488_1_2_13_RU.md) · [C6 → C5, tcs, 1/4 KiB](docs/IEEE488_C5_RU.md) · [IEEE 488.1 §3.8, T1–T10](docs/IEEE488_1_TIMING_RU.md) · [IEEE 488.2 §13](docs/IEEE488_2_13_RU.md) · [IEEE 488.2 §§14–15](docs/IEEE488_2_14_15_RU.md) · [IEEE 488.2 §§4–5](docs/IEEE488_2_4_5_RU.md) · [IEEE 488.2 Annex D](docs/IEEE488_2_ANNEX_D_RU.md) · [Endurance](docs/GPIB_STRESS_RU.md)

По умолчанию оба массива Module E занимают по 1024 байта. Для двух буферов по 4096 байт соберите все модули с `GPIB_CFG_4882_4K`. Указатель на буфер данных GPIB и предел списка команд ATN от этой настройки не зависят. Число проверок зависит от профилей буфера и диагностики.

После приёма в режиме линий ядро само выполняет синхронный захват перед командой. Для отдельного захвата без командного байта используйте `gpib_take_control_sync()`. При переходе на ревизию 24 полностью пересоберите приложение и ядро. Размер `gpib_4882_t` на Cortex-M4 по умолчанию составляет 2188 байт.

Linux/CMake: `cmake -S . -B build && cmake --build build && ctest`

## Архитектура

```
Приложение
    │
    ▼
┌─────────────────────────────────────────┐
│  gpib.h — публичный API (submit/process/│
│  ack/peek/cancel/lifecycle)             │
├─────────────────────────────────────────┤
│  submit.c    │  executor.c  │  ledger.c │
│  (валидация, │  (жизненный  │  (txn/block│
│   стейджинг) │   цикл)      │   записи)  │
├──────────────┴──────────────┴───────────┤
│  lineexec.c — линейный секвенсор        │
│  (фазы, композер drive, детач)          │
├─────────────────────────────────────────┤
│  proto.c — интерфейсные FSM IEEE 488.1  │
│  (SH AH T/TE L/LE SR RL DC DT C PP)     │
├─────────────────────────────────────────┤
│  ПОРТ (gpib_port.h) — ЕДИНСТВЕННАЯ      │
│  точка контакта с железом:              │
│  read_lines/drive/drive_data/           │
│  poll_event/now_us + гарантии G1-G5     │
└─────────────────────────────────────────┘
```

Ядро не касается GPIO напрямую. Всё аппаратно-зависимое идёт через
интерфейс колбэков порта. Реальный адаптер (STM32, ESP32, bit-bang)
реализует пять колбэков; ядро — платформонезависимый C11.

## Структура файлов

| Путь | Назначение |
|---|---|
| `include/gpib/gpib.h` | Публичный API (Doxygen) |
| `include/gpib/gpib_port.h` | Контракт порта + гарантии G1-G5 |
| `include/gpib/gpib_types.h` | Коды статусов, enum'ы, хэндлы, результаты |
| `include/gpib/gpib_config.h` | Роль, профиль памяти, размеры очередей, тайминги |
| `include/gpib/gpib_proto.h` | Типы FSM + encode-хелперы |
| `include/gpib/gpib_storage.h` | Layout контекста + fingerprint |
| `include/gpib/gpib_4882.h` | Module E: API helper'а |
| `src/` | 11 файлов реализации (см. @file) |
| `include/gpib/gpib_4882_codec.h` | Строки, блоки и двоичные поля |
| `tests/` | 48 наборов, 45+ файлов |
| `docs/norms/` | Проверенные нормативные экстракты |
| `doc/html/` | Сгенерированная Doxygen-документация |

## Обзор API

```c
#include "gpib/gpib.h"

GPIB_CONTEXT_STORAGE_DEFINE(ctx);     /* статическое размещение */
gpib_init(&ctx, &(gpib_init_params_t){
    .system_controller = true,
    .own_address = { .primary = 5 },
});
gpib_start(&ctx);

/* Запись */
gpib_handle_t t, b;
gpib_request_t r = { .kind = GPIB_REQ_WRITE,
                     .address = { .primary = 6 },
                     .tx_data = "*IDN?\n", .tx_len = 6 };
gpib_submit(&ctx, &r, &t, &b);

/* Прокачка */
gpib_result_t res;
while (gpib_result_peek(&ctx, t, &res) != GPIB_OK)
    gpib_process(&ctx);

/* Результат */
if (res.reason == GPIB_TERM_COMPLETED)
    /* res.bytes_confirmed == 6 */;

/* ACK (владение возвращается) */
gpib_result_ack(&ctx, b);
gpib_result_ack(&ctx, t);

gpib_request_shutdown(&ctx);
gpib_process(&ctx);
gpib_deinit(&ctx);
```

## Слои верификации

1. **FSM-векторы** — направленные тесты из нормативных экстрактов (`docs/norms/`)
2. **S2-оракул** — исчерпывающая перекрёстная проверка таблиц переходов И выходов SH/AH
3. **E2E мок-приборы** — интеграционные тесты с FSM-shared партнёрами
4. **Core-to-core** — два реальных инстанса обмениваются TCT на одной шине
5. **Независимый wire-оракул** (`tests/oracle_peer.c`) — ноль общего кода протокола; нашёл 3 реальных бага, невидимых для FSM-shared тестов
6. **Chaos-стресс** — враждебная шина (случайные IFC/ATN-угон/SRQ) + сидированный workload + двусторонняя сверка байтов

## Конфигурация для слабых МК

```c
/* В gpib_config.h или через -D: */
#define GPIB_CFG_PROCESS_BUDGET 1     /* один обмен на process() */
#define GPIB_CFG_TRACE_EVENTS 0      /* трасса выключена: экономия кода и RAM */
#define GPIB_CFG_MAX_OPERATIONS 2    /* 2 слота транзакций для простого прибора */
#define GPIB_CFG_MAX_BLOCKS 2       /* 1 блок на операцию */
```

Даёт ~800 байт контекста, ~6-8 КБ flash (device-role min).

## Документация

```
tools\doxygen\doxygen.exe Doxyfile
```

Генерирует `doc/html/index.html` (173 страницы) по всем публичным заголовкам,
API-функциям и внутренней реализации.

## Статус

Обе роли проходят программные проверки выбранных профилей. Для полной
верификации остаются в том числе следующие задачи.

- Синхронный захват управления C5 и аудит требований к контроллеру

- Level-2 порт-адаптеры (STM32H743, ESP32, bit-bang)
- Валидация на стенде (реальные тайминги трансивера T1-T10)
- Независимое тестирование мультиконтроллерного takeover

## Нормативная база

`docs/norms/` содержит проверенные инженерные экстракты из IEEE 488.1-1987
и IEEE 488.2-1992, использованные как эталон для всех FSM.
См. таблицу в каталоге norms для деталей покрытия.

## Лицензия

TBD
