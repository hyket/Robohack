# T3. Ходьба Unitree Go1 · нейронка B.R.U.T.

`/entrypoint.sh T3` запускает RL-политику **B.R.U.T.** и Safety Block из T2. Образ `linux/amd64`, инференс на CPU в NumPy. [Каталог моделей](MODELS.md) · [Журнал экспериментов](EXPERIMENT_LOG.md) · [Учебник](../Docs/T3-HANDBOOK.html)

## Быстрый вход

- **Вход** — заданная скорость движения и поворота в `/cmd_vel`, углы суставов и ориентация корпуса в `/lowstate`, время симуляции в `/clock`.
- **Выход** — нейросеть рассчитывает цели для 12 суставов и передаёт их в `/lowcmd_bare`. Блок T2 публикует проверенные команды для симулятора в `/lowcmd`.
- **Где читать** — путь команды в [разделе «Как это работает»](#как-это-работает), требования в [ТЗ T3](../Docs/HACKATHON.md#source-4), порядок работы в [практикуме по симулятору](../Docs/archive/remote-stage/TEAM-START.md).
- **Первая проверка** — из корня проекта с установленным NumPy запусти `PYTHONPATH=T2 python3 T3/test_controller.py -v HeadingHoldTest`. Без ROS 2 проходят 6 тестов коррекции курса и разгона с итогом `OK`. Сохранённые результаты ходьбы смотри в [разделе «Результаты в Git»](#результаты-в-git).

## Финальный образ

**B.R.U.T.** — рабочее имя чемпиона `v6-last-two-8`: дистиллят `v0-ppo-control-200` (fine-tune двух последних слоёв, Huber, 8 эпох, учитель — `v0` с проверенным тюнингом в публичном MuJoCo). Для сборки используется файл `B.R.U.T.npz`. Идентификатор `v6-last-two-8` позволяет сверить веса с журналами обучения. Базовая походка — [Walk These Ways](https://github.com/Improbable-AI/walk-these-ways) (MIT), [происхождение стоковых весов](checkpoints/README.md).

```bash
bash T3/build_final.sh          # образ t3:latest, чемпион B.R.U.T. (v6-last-two-8)
bash T3/build_final.sh ridge    # образ t3:ridge, запасной v6-ridge-1
bash T3/build_final.sh v0       # образ t3:v0, эталон v0-ppo-control-200
bash T3/build_final.sh stock    # образ t3:stock, исходные Walk These Ways
```

Все варианты собираются из корневого Dockerfile с режимами T3, T4 и T5. Dockerfile сверяет SHA-256 выбранных весов и сохраняет их настройки в образе. Скрипт проверяет платформу, пользователя и ответ `ping` без сети за 10 секунд. У дообученных вариантов `self_trained_rl: true`, у `stock` — `false`. Для B.R.U.T. заданы `T3_FORWARD_BOOST_MPS=0.10`, `T3_START_RAMP_S=0.65`, `T3_LATERAL_BIAS_MPS=0` и `T3_HEADING_GAIN=2.4`.

Финальный confirm (3 holdout-сценария × 6 скоростей + профиль, 21 прогон): падений 0, safety-отклонений 0, время 3 м на 0,6 м/с — 5,14–5,24 с, худший снос 0,453 м (у `v0` — 0,742). [Журнал, разделы 13–16](EXPERIMENT_LOG.md) · [Карточки v6](MODELS.md#v6-last-two-8) · [Разбор метода](../Docs/T3-HANDBOOK.html#distill)

Для воспроизведения старых замеров вариант `v0` использует прежние настройки контроллера: boost `0,24`, ramp `0,65`, bias `+0,06`. Боковая поправка `v0` подобрана на публичном стенде.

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
| Результаты и доки | [EXPERIMENT_LOG.md](EXPERIMENT_LOG.md) · [MODELS.md](MODELS.md) · [../Docs/T3-HANDBOOK.html](../Docs/T3-HANDBOOK.html) · [Архив пилота PPO](../Docs/archive/remote-stage/T3-HANDOFF.md) |
| Обучение (дистилляция) | [training/](training/) — данные, тренер, скрины; [пакет подтверждения для организаторов](training/results/t3-night1-20261201T002630Z/PROOF.md) |
| Архив PPO | [Материалы экспериментов и исходная ревизия](legacy/README.md) |

## Пощупать руками

Регрессионные тесты контроллера без ROS 2 (нужны NumPy и MuJoCo 3.3.7):

```bash
PYTHONPATH=T2 python3 T3/test_controller.py -v
```

### Публичный симулятор

Подготовьте `SIM_ROOT` и `SIM_IMAGE` по [корневой инструкции](../README.md#публичный-симулятор). Команда использует общий образ из `PART_IMAGE`. Если переменная пуста, используется `t3:latest` из раздела [«Финальный образ»](#финальный-образ). Запустите один эпизод из корня репозитория.

```bash
python3 T3/demo.py series "$SIM_ROOT/run_local.py" --sim-image "$SIM_IMAGE" \
  --participant-image "${PART_IMAGE:-t3:latest}" --speed 0.6 --count 1 \
  --output output/t3-training/brut-check-$(date +%s)
```

`series` создаёт новую пару контейнеров на каждый эпизод. Наблюдатель пишет траекторию `/odom/ground_truth` и углы `/lowstate`, меряет снос после 1,5 с прогрева; критерий успеха — 3 м за 90 с без падения. Судейские сценарии — в [ТЗ T3](../Docs/HACKATHON.md#source-4).

Стресс-прогон в нативном MuJoCo без Docker (толчки, наклоны, трение; см. `--help`):

```bash
MUJOCO_GL=egl T3_FORWARD_BOOST_MPS=0.10 T3_LATERAL_BIAS_MPS=0 \
  python3 T3/stress_native.py \
  --manifest T3/stress_cases.json \
  --weights T3/checkpoints/B.R.U.T.npz --tuning validated \
  --output output/t3-training/brut-stress-$(date +%s)
```

В режиме `--tuning validated` стенд читает boost, ramp и bias из окружения. Усиление курса задаёт `--gain`. Для сравнения со стоком запусти:

```bash
python3 T3/stress_native.py --manifest T3/stress_cases.json \
  --weights T3/checkpoints/walk_these_ways.npz --tuning stock --gain 0 \
  --output output/t3-training/stock-stress-$(date +%s)
```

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

[Стоковая серия](results/t3-results.json) · [Сравнение скоростей](results/t3-speed-sweep.json) · [Сравнение ранних политик](results/model-review.pdf) · [Кривые обучения PPO](results/ppo-training-curves.pdf) · [Подтверждение обучения](training/results/t3-night1-20261201T002630Z/PROOF.md). Сырые прогоны обучения и каталог моделей лежат в `output/t3-training/` (вне Git).
