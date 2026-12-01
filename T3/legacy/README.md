# Легаси T3

Здесь собраны скрипты и инструкции ноябрьского этапа PPO. Финальный образ описан в [документации T3](../README.md), дообучение B.R.U.T. — в [T3/training](../training/README.md).

## Сборка образов PPO

Для сборки образа из PPO-прогона подготовьте отдельную рабочую копию [ревизии `32f34a2`](https://github.com/hyket/Robohack/tree/32f34a2fe9992736b9e45bb458e4edc81e23e011) со своим Dockerfile.

```bash
ppo_repo="$(pwd)/../Robohack-ppo"
git worktree add --detach "$ppo_repo" 32f34a2fe9992736b9e45bb458e4edc81e23e011
bash "$ppo_repo/T3/build_trained.sh" /path/to/ppo-run
```

Для пакетной оценки передайте каталог этой копии в `bash T3/legacy/evaluate_night.sh --ppo-checkout "$ppo_repo" …`. В объединённом образе выбор `v0-ppo-control-200` выполняет `bash T3/build_final.sh v0`.

## Скрипты и материалы

- `train.sh`, `train_night.sh`, `train_straight.sh`, `train_pilot_v2.sh` — PPO в Isaac Gym на NVIDIA (WSL/Windows).
- Рецепты для матрицы из 31 прогона задают [варианты K](train_matrix_knobs.sh) и [варианты D](train_matrix_design.sh). Запуск и проверку выполняют [run_matrix.sh](run_matrix.sh) и [screen_matrix.py](screen_matrix.py). Результаты описаны в секции 13 [журнала](../EXPERIMENT_LOG.md).
- `train_mujoco.py` — подбор поправок в нативном MuJoCo (v2/v3, секции 5–7 журнала).
- `evaluate_night.sh` — пакетная оценка PPO-прогонов.
- `gpt_run_all.sh` — очередь обучения по демонстрациям и матриц PPO.
- [Тесты пилота v2 против патча Walk These Ways](https://github.com/hyket/Robohack/blob/32f34a2fe9992736b9e45bb458e4edc81e23e011/T3/test_pilot_v2.py) доступны в исходной ревизии PPO.
- `training/` — патч и constraints для Isaac Gym. Лицензии исходников патча: [MIT Walk These Ways](../checkpoints/LICENSE-walk-these-ways.txt) и [BSD-3-Clause legged_gym](training/LICENSE-legged-gym.txt).
- `EXPERIMENTS.md`, `TRAINING.md`, `ML_SPEC.md` — планы, инструкции и спека PPO-этапа (исторические).
