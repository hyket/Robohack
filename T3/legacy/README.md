# Легаси T3

Сюда перенесены материалы PPO-этапа (ноябрь): оркестраторы обучения, матрицы вариантов, старые планы и инструкции. Для сборки и запуска финального образа **не нужны** — боевой путь описан в [../README.md](../README.md), обучение чемпиона — в [../../T3_gpt/](../../T3_gpt/).

Журнал экспериментов ссылается на эти архивные исходники. Для запуска старых
скриптов используйте [ревизию `32f34a2`](https://github.com/hyket/Robohack/tree/32f34a2fe9992736b9e45bb458e4edc81e23e011),
где пути скриптов и Dockerfile соответствуют PPO-процессу. В объединённом образе
откат к `v0-ppo-control-200` выполняет `bash T3/build_final.sh v0`.

- `train.sh`, `train_night.sh`, `train_straight.sh`, `train_pilot_v2.sh` — PPO в Isaac Gym на NVIDIA (WSL/Windows).
- `run_matrix.sh`, `train_matrix_knobs.sh`, `train_matrix_design.sh`, `matrix_variants.tsv`, `screen_matrix.py` — матрица 31 прогона (секция 13 журнала).
- `train_mujoco.py` — подбор поправок в нативном MuJoCo (v2/v3, секции 5–7 журнала).
- `evaluate_night.sh` — пакетная оценка PPO-прогонов.
- `build_trained.sh` — архивный сборщик образа из PPO-прогона.
- [Тесты пилота v2 против патча Walk These Ways](https://github.com/hyket/Robohack/blob/32f34a2fe9992736b9e45bb458e4edc81e23e011/T3/test_pilot_v2.py) доступны в исходной ревизии PPO.
- `training/` — патч и constraints для Isaac Gym-окружения.
- `EXPERIMENTS.md`, `TRAINING.md`, `ML_SPEC.md` — планы, инструкции и спека PPO-этапа (исторические).
