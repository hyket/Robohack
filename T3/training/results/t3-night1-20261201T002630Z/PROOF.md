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
| Веса чемпиона (SHA-256 `52bbd083…ee19`) | [`T3/checkpoints/B.R.U.T.npz`](../../../checkpoints/B.R.U.T.npz) |
| Веса финалиста ridge-1 | [`T3/checkpoints/v6-ridge-1.npz`](../../../checkpoints/v6-ridge-1.npz) |
| Базовые веса `v0` (SHA-256 `2fb703d3…586`) | [`T3/training/data/v0-ppo-control-200.npz`](../../data/v0-ppo-control-200.npz) |
| Код сбора демонстраций (~9400 кадров) | [`T3/training/collect.py`](../../collect.py) |
| Текущая реализация обучения (все 10 вариантов, включая чемпиона) | [`T3/training/train.py`](../../train.py) |
| Код отбора в нативном MuJoCo | [`T3/training/screen.py`](../../screen.py) |
| Оркестратор ночного прогона | [`T3/training/run_night1.sh`](../../run_night1.sh) |
| Конфигурация обучения и все 10 trials | [`gpt/batch.json`](gpt/batch.json) |
| Лог прогона и коды этапов (6/6 = 0) | [`run.log`](run.log), [`status.txt`](status.txt) |
| Скрин-ранжир и confirm-скрин nocturnal | [`screen-rank/summary.json`](screen-rank/summary.json), [`screen-confirm/summary.json`](screen-confirm/summary.json) |
| Финальный holdout-confirm (63 прогона) + толчок/наклон | [`holdout-confirm/`](holdout-confirm/) |
| Человекочитаемый журнал экспериментов | [`T3/EXPERIMENT_LOG.md`](../../../EXPERIMENT_LOG.md) §13–16 |

## Происхождение и целостность

- Прогон `t3-night1-20261201T002630Z`, 1 декабря 2026, машина участника (Windows + WSL2,
  RTX 3060), коммит `f47af43` ветки `T3`.
- `batch.json` фиксирует: метод, `trainer_sha256`, SHA-256 базовых весов и датасета
  (`demonstrations.npz` SHA-256 `1994de29…644`), устройство, версии torch/numpy,
  все seeds (`20261129`/`20261130`), конфигурацию и метрики каждого из 10 trials.
- SHA-256 весов чемпиона и финалиста в Git совпадают с записями
  `checkpoint.sha256` в `batch.json` (`52bbd083…ee19` и `6787a603…b054`).
- В исходном строгом `screen-confirm` программа завершилась с кодом 0. Все кандидаты
  получили вето, поэтому в отчёте `winner: null`. Более поздний `holdout-confirm`
  сравнивает три политики с подобранными для каждой настройками контроллера.
- Для точного повторения нужны исходные `train.py` и `demonstrations.npz` с машины обучения.
  Проверенные копии с хешами из `batch.json` пока отсутствуют. Исходный тренер должен иметь
  SHA-256 `45154a6891d74d15a66eb704300e16d57cf44d58564e1115f049100d9cc676a1`,
  исходный датасет — `1994de29e86efa265579d3e78a9024dc3ace5c89476a23bd62935cdd4ef25644`.
  Перед добавлением ссылок на оригиналы проверь оба файла через `sha256sum`.
- Тренер в Git на ревизии `92e28e2` имеет SHA-256 `de258d9e…674`, а сохранённый
  датасет — `13b58b2f…35c`. Через `collect.py` можно собрать новый набор из `v0`
  в публичном симуляторе `3473f086`.

## Воспроизведение

```bash
bash T3/training/run_night1.sh          # текущий код и данные → 10 вариантов → отбор
bash T3/build_final.sh             # образ чемпиона из весов в Git
```

Итоговые метрики и обоснование выбора: `T3/EXPERIMENT_LOG.md` §16 (63 прогона,
0 падений, 0 safety-отклонений; RMSE 0.0307 против 0.0607 у `v0`, время 3 м на
0.6 м/с — 5.14–5.24 с).
