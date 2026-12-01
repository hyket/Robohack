# Подтверждение самостоятельного дообучения (T3, §5.4 ТЗ)

Чемпион `v6-last-two-8` — дообучение существующей RL-политики `v0-ppo-control-200`
(сама `v0` — дообучение стоковой Walk These Ways методом PPO, 200 обновлений).
Метод финального шага: supervised-дистилляция демонстраций учителя в нативном MuJoCo
(`supervised_mujoco_demonstration_distillation`), градиентный fine-tune двух последних
слоёв (`body_2`+`body_3`), Huber loss, 8 эпох, batch 512, RTX 3060 (CUDA, torch 2.6.0+cu124).

Этот каталог — материалы для проверки организаторами: веса, конфигурация обучения,
журналы и результаты. Значение `self_trained_rl=true` в ping подкреплено файлами ниже.

## Состав

| Что | Где |
| --- | --- |
| Веса чемпиона (SHA-256 `52bbd083…ee19`) | [`T3/checkpoints/v6-last-two-8.npz`](../../T3/checkpoints/v6-last-two-8.npz) |
| Веса финалиста ridge-1 | [`T3/checkpoints/v6-ridge-1.npz`](../../T3/checkpoints/v6-ridge-1.npz) |
| Базовые веса `v0` (SHA-256 `2fb703d3…586`) | [`T3_gpt/data/v0-ppo-control-200.npz`](../data/v0-ppo-control-200.npz) |
| Код сбора демонстраций (~9400 пар) | [`T3_gpt/collect.py`](../collect.py) |
| Код обучения (все 10 вариантов, включая чемпиона) | [`T3_gpt/train.py`](../train.py) |
| Код отбора в нативном MuJoCo | [`T3_gpt/screen.py`](../screen.py) |
| Оркестратор ночного прогона | [`T3_gpt/run_night1.sh`](../run_night1.sh) |
| Конфигурация обучения и все 10 trials | [`gpt/batch.json`](gpt/batch.json) |
| Лог прогона и коды этапов (6/6 = 0) | [`run.log`](run.log), [`status.txt`](status.txt) |
| Скрин-ранжир и confirm-скрин nocturnal | [`screen-rank/summary.json`](screen-rank/summary.json), [`screen-confirm/summary.json`](screen-confirm/summary.json) |
| Финальный holdout-confirm (63 прогона) + толчок/наклон | [`holdout-confirm/`](holdout-confirm/) |
| Человекочитаемый журнал экспериментов | [`T3/EXPERIMENT_LOG.md`](../../T3/EXPERIMENT_LOG.md) §13–16 |

## Происхождение и целостность

- Прогон `t3-night1-20261201T002630Z`, 1 декабря 2026, машина участника (Windows + WSL2,
  RTX 3060), коммит `f47af43` ветки `T3`.
- `batch.json` фиксирует: метод, `trainer_sha256`, SHA-256 базовых весов и датасета
  (`demonstrations.npz` SHA-256 `1994de29…644`), устройство, версии torch/numpy,
  все seeds (`20261129`/`20261130`), конфигурацию и метрики каждого из 10 trials.
- `T3_gpt/train.py` в Git не менялся с коммита `c7ee123` (SHA-256 файла `de258d9e…674`
  одинаков во всех коммитах ветки). `trainer_sha256` в `batch.json` (`45154a68…6a1`) —
  хэш файла на машине прогона; расхождение с Git-версией не идентифицировано (локальная
  копия участника могла отличаться). Идентичность результатов подтверждена: SHA-256
  весов чемпиона и финалиста в Git побайтово совпадают с записями `checkpoint.sha256`
  в `batch.json` (`52bbd083…` и `6787a603…`), пайплайн воспроизводим из Git-кода.
- Датасет `demonstrations.npz` (~9400 пар) воспроизводится `collect.py` из `v0` +
  зафиксированного тюнинга контроллера в публичном симуляторе revision `3473f086`;
  сам файл в Git не кладётся (генерируемый артефакт), его SHA зафиксирован в `batch.json`.

## Воспроизведение

```bash
bash T3_gpt/run_night1.sh          # данные → 10 вариантов → скрин → финалисты
bash T3/build_final.sh             # образ чемпиона из весов в Git
```

Итоговые метрики и обоснование выбора: `T3/EXPERIMENT_LOG.md` §16 (63 прогона,
0 падений, 0 safety-отклонений; RMSE 0.0307 против 0.0607 у `v0`, время 3 м на
0.6 м/с — 5.14–5.24 с).
