# Легаси T3

Сюда перенесены материалы PPO-этапа (ноябрь): оркестраторы обучения, матрицы вариантов, старые планы и инструкции. Для сборки и запуска финального образа **не нужны** — боевой путь описан в [../README.md](../README.md), обучение чемпиона — в [../../T3_gpt/](../../T3_gpt/).

Хранится для воспроизведения истории из [../EXPERIMENT_LOG.md](../EXPERIMENT_LOG.md): ссылки журнала на скрипты и планы ведут сюда.

- `train.sh`, `train_night.sh`, `train_straight.sh`, `train_pilot_v2.sh` — PPO в Isaac Gym на NVIDIA (WSL/Windows).
- `run_matrix.sh`, `train_matrix_knobs.sh`, `train_matrix_design.sh`, `matrix_variants.tsv`, `screen_matrix.py` — матрица 31 прогона (секция 13 журнала).
- `train_mujoco.py` — подбор поправок в нативном MuJoCo (v2/v3, секции 5–7 журнала).
- `evaluate_night.sh` — пакетная оценка PPO-прогонов.
- `build_trained.sh` — сборка образа из PPO-прогона; **страховка-откат на `v0`** (`bash T3/legacy/build_trained.sh <каталог прогона>`).
- `test_pilot_v2.py` — тесты пилота v2 против патча Walk These Ways.
- `training/` — патч и constraints для Isaac Gym-окружения.
- `EXPERIMENTS.md`, `TRAINING.md`, `ML_SPEC.md` — планы, инструкции и спека PPO-этапа (исторические).