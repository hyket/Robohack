# T3. Ходьба Unitree Go1 · нейронка B.R.U.T.

`/entrypoint.sh T3` запускает RL-политику **B.R.U.T.** и Safety Block из T2. Образ `linux/amd64`, инференс на CPU в NumPy. [Каталог моделей](MODELS.md) · [Журнал экспериментов](EXPERIMENT_LOG.md) · [Учебник](../Docs/T3-HANDBOOK.html)

## Финальный образ

**B.R.U.T.** — рабочее имя чемпиона `v6-last-two-8`: дистиллят `v0-ppo-control-200` (fine-tune двух последних слоёв, Huber, 8 эпох, учитель — `v0` с проверенным тюнингом в публичном MuJoCo). Имя файла весов и `model_id` в артефактах обучения остаются `v6-last-two-8` — это идентификатор для сверки SHA-256 с журналами, B.R.U.T. — имя модели в доках и образе. Базовая походка — [Walk These Ways](https://github.com/Improbable-AI/walk-these-ways) (MIT), [происхождение стоковых весов](checkpoints/README.md).

```bash
bash T3/build_final.sh          # образ t3:latest, чемпион B.R.U.T. (v6-last-two-8)
bash T3/build_final.sh ridge    # образ t3:ridge, запасной v6-ridge-1
```

Скрипт проверяет SHA-256 весов из [checkpoints/](checkpoints/), пинит ENV чемпиона внутри образа и самопроверяется offline-ping'ом (`self_trained_rl: true` за <10 с). Конфигурация чемпиона: `T3_FORWARD_BOOST_MPS=0.10`, `T3_START_RAMP_S=0.65`, `T3_LATERAL_BIAS_MPS=0`, `T3_HEADING_GAIN=2.4`. Меньший boost и нулевой bias против боевых `v0`-шных подобраны свипом: дистиллят уже компенсирует недобор скорости, боевые надстройки поверх дают перехлёст.

Финальный confirm (3 holdout-сценария × 6 скоростей + профиль, 21 прогон): падений 0, safety-отклонений 0, время 3 м на 0,6 м/с — 5,14–5,24 с, худший снос 0,453 м (у `v0` — 0,742). [Журнал, разделы 13–16](EXPERIMENT_LOG.md) · [Карточки v6](MODELS.md#v6-last-two-8) · [Разбор метода](../Docs/T3-HANDBOOK.html#distill)

Дефолты контроллера в коде остались `v0`-шными (boost `0,24`, ramp `0,65`, bias `+0,06`) для воспроизведения старых замеров и страховки-отката на `v0` через [legacy/build_trained.sh](legacy/build_trained.sh). Образ чемпиона перекрывает их через ENV. Боковая поправка `v0` подобрана под знак сноса публичного стенда, на скрытой трассе знак может отличаться — у чемпиона bias обнулён, этот риск снят.

## Как это работает

```mermaid
flowchart LR
    Judge -->|/cmd_vel| Policy[t3_policy]
    MuJoCo -->|/lowstate| Policy
    MuJoCo -->|/clock| Policy
    MuJoCo -->|/clock| Safety[safety_block]
    Policy -->|/lowcmd_bare| Safety
    Safety -->|/lowcmd| MuJoCo
```

[`participant.py`](participant.py) читает `/cmd_vel` и `/lowstate`, запускает инференс по `/clock`. [`policy.py`](policy.py) формирует 70 признаков, хранит историю 30 шагов и выдаёт 12 целей суставов на 50 Гц. [`controller.py`](controller.py) — коррекция курса по IMU и шейпинг команды (boost/ramp/bias через ENV `T3_*`). Safety Block ограничивает шаг каждого угла до 5° и проверяет самоколлизии. Порядок суставов в ROS — `FR`, `FL`, `RR`, `RL`, по `hip`, `thigh`, `calf`.

## Карта файлов

| Задача | Файлы |
| --- | --- |
| Боевой путь | [participant.py](participant.py) · [controller.py](controller.py) · [policy.py](policy.py) · [checkpoints/](checkpoints/) |
| Сборка финального образа | [build_final.sh](build_final.sh) |
| Замеры и запись эпизодов | [demo.py](demo.py) (публичный ROS/MuJoCo) · [speed_report.py](speed_report.py) · [straight_metrics.py](straight_metrics.py) |
| Стресс-проверки | [stress_native.py](stress_native.py) (нативный MuJoCo) · [stress_cases.json](stress_cases.json) · [stress_report.py](stress_report.py) |
| Тесты | [test_controller.py](test_controller.py) |
| Результаты и доки | [EXPERIMENT_LOG.md](EXPERIMENT_LOG.md) · [MODELS.md](MODELS.md) · [../Docs/T3-HANDBOOK.html](../Docs/T3-HANDBOOK.html) · [../Docs/T3-HANDOFF.md](../Docs/T3-HANDOFF.md) |
| Обучение (дистилляция) | [../T3_gpt/](../T3_gpt/) — данные, тренер, скрины; [пакет подтверждения для организаторов](../T3_gpt/results/t3-night1-20261201T002630Z/PROOF.md) |
| Легаси (PPO-матрица, старые планы) | [legacy/](legacy/) — не нужно для сборки и запуска, хранится для воспроизведения истории |

## Пощупать руками

Регрессионные тесты контроллера без ROS 2 (нужны NumPy и MuJoCo 3.3.7):

```bash
PYTHONPATH=T2/t2_checked python3 T3/test_controller.py -v
```

Один эпизод на публичном симуляторе (Docker; симулятор распакован в `output/simulator/`, ревизия `3473f086fd8a111592b4b9d822500c79f20c811a`, [исходники](https://github.com/Urika000/go1-simulator-public/tree/3473f086fd8a111592b4b9d822500c79f20c811a)):

```bash
sim_dir="$PWD/output/simulator/go1-simulator-public-3473f086fd8a111592b4b9d822500c79f20c811a"
sim_image=registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0
python3 T3/demo.py series "$sim_dir/run_local.py" --sim-image "$sim_image" \
  --participant-image t3:latest --speed 0.6 --count 1 \
  --output output/t3-training/brut-check-$(date +%s)
```

`series` создаёт новую пару контейнеров на каждый эпизод. Наблюдатель пишет траекторию `/odom/ground_truth` и углы `/lowstate`, меряет снос после 1,5 с прогрева; критерий успеха — 3 м за 90 с без падения. Судейские сценарии — в [ТЗ T3](../Docs/HACKATHON.md#source-4).

Стресс-прогон в нативном MuJoCo без Docker (толчки, наклоны, трение; см. `--help`):

```bash
MUJOCO_GL=egl T3_FORWARD_BOOST_MPS=0.10 T3_LATERAL_BIAS_MPS=0 \
  python3 T3/stress_native.py \
  --weights T3/checkpoints/v6-last-two-8.npz --tuning validated \
  --output output/t3-training/brut-stress-$(date +%s)
```

ENV `T3_*` при `--tuning validated` уважаются — так задаётся конфигурация чемпиона. Для стокового сравнения обнулите все четыре: `T3_HEADING_GAIN=0 T3_FORWARD_BOOST_MPS=0 T3_START_RAMP_S=0 T3_LATERAL_BIAS_MPS=0`.

Видео из записанного эпизода — `demo.py render` + FFmpeg:

```bash
docker run --rm --pull never --platform linux/amd64 --network none -e MUJOCO_GL=egl \
  -v "$PWD/T3/demo.py:/tmp/demo.py:ro" \
  -v "$PWD/$episode_dir/episode-01.json:/tmp/episode.json:ro" \
  --entrypoint python3 t3:latest \
  /tmp/demo.py render /tmp/episode.json /opt/t2/model/scene.xml \
  | ffmpeg -n -f rawvideo -pixel_format rgb24 -video_size 960x540 -framerate 30 -i pipe:0 \
      -c:v libx264 -pix_fmt yuv420p -movflags +faststart "$episode_dir/demo.mp4"
```

## Результаты в Git

[Стоковая серия](../output/t3-results.json) · [сравнение скоростей](../output/t3-speed-sweep.json) · [пример видео](../output/robohack-t3-walk-these-ways.mp4) · [пакет подтверждения обучения](../T3_gpt/results/t3-night1-20261201T002630Z/PROOF.md). Сырые прогоны обучения и каталог моделей лежат в `output/t3-training/` (вне Git).