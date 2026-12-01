# T3. Ходьба Unitree Go1 с RL-политикой

`/entrypoint.sh T3` запускает политику Walk These Ways и Safety Block из T2. Образ `linux/amd64` по умолчанию содержит опубликованные авторами веса. Инференс выполняется на CPU в NumPy. Рабочую дообученную политику `v0-ppo-control-200` собирают отдельно. [Walk These Ways](https://github.com/Improbable-AI/walk-these-ways) · [Происхождение стоковых весов](checkpoints/README.md) · [Каталог моделей](MODELS.md)

**Финальный образ на 1 декабря 2026** — `go1-participant:t3-final-last-two-8` с чемпионом `v6-last-two-8`, дистиллятом `v0` из ветки `T3_gpt`. Собирается командой `bash T3/build_final.sh` из весов [checkpoints/v6-last-two-8.npz](checkpoints/v6-last-two-8.npz) (SHA-256 проверяется скриптом); финалист `v6-ridge-1` — `bash T3/build_final.sh ridge`. Важная деталь: дефолты контроллера в коде остались `v0`-шными (boost `0,24` м/с, ramp `0,65` с, bias `+0,06` м/с) — они нужны для воспроизведения старых замеров и страховки-отката на `v0` через `build_trained.sh`. Образ чемпиона пинит свою конфигурацию через ENV внутри контейнера: `T3_FORWARD_BOOST_MPS=0.10`, `T3_START_RAMP_S=0.65`, `T3_LATERAL_BIAS_MPS=0`, `T3_HEADING_GAIN=2.4`. Меньший boost и нулевой bias подобраны свипом: веса дистиллята уже компенсируют недобор скорости, боевые надстройки поверх них дают перехлёст. В финальном confirm (3 holdout-сценария, 21 прогон) — падений 0, отклонений 0, время 3 м на 0,6 м/с — 5,14–5,24 с, худший снос 0,453 м. [Журнал, разделы 13–16](EXPERIMENT_LOG.md) · [Карточки v6](MODELS.md#v6-last-two-8) · [Разбор метода](../Docs/T3-HANDBOOK.html#distill)

```mermaid
flowchart LR
    Judge -->|/cmd_vel| Policy[t3_policy]
    MuJoCo -->|/lowstate| Policy
    MuJoCo -->|/clock| Policy
    MuJoCo -->|/clock| Safety[safety_block]
    Policy -->|/lowcmd_bare| Safety
    Safety -->|/lowcmd| MuJoCo
```

[`participant.py`](participant.py) читает `/cmd_vel` и `/lowstate` и запускает инференс по `/clock`. [`policy.py`](policy.py) формирует 70 признаков на шаге, хранит историю из 30 шагов и вычисляет 12 целей суставов с номинальной частотой 50 Гц. Защита ограничивает изменение каждого угла относительно последней принятой цели до 5° и проверяет траекторию перехода на самоколлизии. Порядок суставов в ROS — `FR`, `FL`, `RR`, `RL`, по `hip`, `thigh`, `calf` на ногу.

Для сравнения разгона контроллер принимает `T3_FORWARD_BOOST_MPS`, `T3_START_RAMP_S` и `T3_LATERAL_BIAS_MPS`. Это прибавка к внутренней продольной команде на 0,6 м/с, время разгона и боковая поправка на той же скорости. Поправка нарастает между командами 0,4 и 0,6 м/с. Проверенные на публичном стенде значения вшиты в код как дефолты: усиление IMU `2.4`, прибавка `0,24` м/с, разгон `0,65` с и поправка `+0,06` м/с, поэтому контроллерные дефолты вшиты в образ без внешних ENV. Но Dockerfile копирует стоковые веса, а раздел 10 журнала мерился с обученными весами `v0-ppo-control-200`: для полного воспроизведения замеров нужны обученные веса — `bash T3/build_trained.sh <каталог прогона из output/t3-training>` (вне git) собирает образ `go1-participant:t3-trained`. Пакетная оценка по умолчанию вшивает в образы кандидатов IMU `2.4` и нули boost/ramp/bias. Режим `--validated` использует настройки контроллера для замеров раздела 10. Для [приёмки пилота v2](EXPERIMENTS.md#пилот-v2-скорость-вдоль-курса-без-ручных-надстроек) нужен образ `v0-ppo-control-200` с теми же параметрами внутри контейнера. Для стокового сравнения обнули переменные внутри Participant: `T3_HEADING_GAIN=0 T3_FORWARD_BOOST_MPS=0 T3_START_RAMP_S=0 T3_LATERAL_BIAS_MPS=0`. Боковая поправка `+0,06` подобрана под знак сноса публичного стенда; на скрытой трассе направление сноса может отличаться, там поправку проверяют отдельно или обнуляют. Разгон стартует при первой команде, где шейпинг реально активен (команда ≥ 0,4 м/с), отсчёт сбрасывается после остановки или команды поворота. [Сравнение настроек](EXPERIMENT_LOG.md#10-время-до-3-м-при-сохранении-прямолинейности--29-ноября)

## Карта файлов

| Задача | Файлы |
| --- | --- |
| Запуск Participant | [ROS-узел](participant.py), [контроллер и коррекция курса](controller.py), [инференс](policy.py), [стоковые веса и конвертация](checkpoints/README.md) |
| Обучение и сборка | [PPO на NVIDIA](train.sh), [подбор поправок к суставам и входным командам в MuJoCo](train_mujoco.py), [сборка образа из PPO-прогона](build_trained.sh) |
| Оценка и запись эпизодов | [Публичный ROS/MuJoCo](demo.py), [пакетное сравнение PPO-прогонов](evaluate_night.sh), [метрики скорости](speed_report.py) и [сноса](straight_metrics.py) |
| Парная проверка устойчивости | [Нативный MuJoCo](stress_native.py), [сценарии](stress_cases.json), [сводка](stress_report.py), [команда повтора](EXPERIMENTS.md#проверка-устойчивости-29-ноября) |
| Повтор ранних серий на Windows/WSL | [Перебор PPO по времени](train_night.sh), [A/B со штрафом за снос и продолжениями](train_straight.sh), [рецепты запуска](TRAINING.md#пакет-экспериментов-на-ночь) |

[Инструкция по обучению](TRAINING.md) содержит подготовку среды и команды сборки. [План экспериментов](EXPERIMENTS.md) задаёт критерии сравнения, а [журнал](EXPERIMENT_LOG.md) хранит результаты и решения. Архитектуру и принципы RL объясняет [учебник T3](../Docs/T3-HANDBOOK.html).

## Куда сохраняются результаты

- `output/t3-training/` содержит исходные прогоны обучения, импортированные архивы и оценки. `train.sh` создаёт `run-*`, а пакетная проверка по умолчанию создаёт `evaluation-*`. Для новых серий `demo.py` и `stress_native.py` указывайте отдельный `--output`.
- `output/t3-training/model-catalog/` содержит именованные веса в `weights/`, исходные прогоны и архивы в `runs/` и `source-archives/`, подтверждённые сравнения в `evaluations/`, материалы в `reports/` и комплект рабочей модели в `releases/`. Эти файлы доступны в рабочей копии или исходном архиве. Папка `output/t3-training/` игнорируется Git. [Локальный каталог](../output/t3-training/model-catalog/README.md)
- Старые разовые экспорты патчей лежат в `output/t3-training/archive/patch-exports/` с исходными именами и контрольными суммами.
- В Git сохранены [стоковая серия](../output/t3-results.json), [сравнение скоростей](../output/t3-speed-sweep.json) и [пример видео](../output/robohack-t3-walk-these-ways.mp4).

## Локальный запуск

На Linux выполняйте команды из корня Robohack. На Mac используйте виртуальную машину Lima с Docker и поддержкой образов `linux/amd64`. Первый блок открывает оболочку в настроенном профиле.

```bash
limactl start robohack
limactl shell --workdir "$PWD" robohack sg docker -c bash
```

Соберите Participant и проверьте `ping` без сети по [корневому README](../README.md#сборка-и-проверка). Распакуйте публичный симулятор организаторов версии `3473f086fd8a111592b4b9d822500c79f20c811a` в `output/simulator/`. Команды также находят прежнюю распаковку в `T3/`. [Исходники симулятора на закреплённом коммите](https://github.com/Urika000/go1-simulator-public/tree/3473f086fd8a111592b4b9d822500c79f20c811a)

```bash
sim_snapshot=go1-simulator-public-3473f086fd8a111592b4b9d822500c79f20c811a
sim_dir="$PWD/output/simulator/$sim_snapshot"
if [ ! -f "$sim_dir/run_local.py" ]; then
  sim_dir="$PWD/T3/$sim_snapshot"
fi
sim_image=registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0
docker pull --platform linux/amd64 "$sim_image"
```

Можно подставить в `sim_image` локальный `robohack-t2-sim-source:local`, если он уже собран из публичных исходников.

```bash
episode_dir="output/t3-training/stock-evaluation-$(date +%s)"
python3 T3/demo.py series "$sim_dir/run_local.py" --sim-image "$sim_image" \
  --participant-image go1-participant:t3 --speed 0.6 --count 10 \
  --output "$episode_dir"
```

`series` создаёт новую пару контейнеров для каждого эпизода. `--count 1` запускает один пример. Используйте значение `preferred_speed_mps` из `ping` и новый выходной каталог для каждой серии.

Наблюдатель посылает команду скорости и сохраняет траекторию из `/odom/ground_truth` и углы из `/lowstate`. Он измеряет смещение по исходному направлению после 1,5 с прогрева. Критерий успеха — 3 м за 90 с зачёта без падения. Наблюдатель также сохраняет частоту и максимальный интервал команд. Ground truth доступен в публичном симуляторе и используется только скриптом проверки. Судейские сценарии описаны в [ТЗ T3](../Docs/HACKATHON.md#source-4).

Образ со стоковыми весами прошёл 10 из 10 эпизодов при команде 0,6 м/с. Путь в 3 м занял от 7,998 до 9,342 с после прогрева. [Метрики серии](../output/t3-results.json)

Регрессионную проверку очереди команд можно запустить без ROS 2 из корня проекта с установленными NumPy и MuJoCo 3.3.7.

```bash
PYTHONPATH=T2/t2_checked python3 T3/test_controller.py -v
```

## Видео из записи эпизода

[Запись первого эпизода итоговой серии](../output/robohack-t3-walk-these-ways.mp4) показывает 3,002 м за 8,284 с зачёта. Видео включает 1,5 с прогрева.

`render` восстанавливает записанные кадры корпуса и суставов на модели MuJoCo. Команда ниже рассчитана на Linux с Docker и FFmpeg. Используйте `episode_dir` из предыдущей команды или подставьте путь к записанной серии относительно корня проекта.

```bash
docker run --rm --pull never --platform linux/amd64 --network none -e MUJOCO_GL=egl \
  -v "$PWD/T3/demo.py:/tmp/demo.py:ro" \
  -v "$PWD/$episode_dir/episode-01.json:/tmp/episode.json:ro" \
  --entrypoint python3 go1-participant:t3 \
  /tmp/demo.py render /tmp/episode.json /opt/t2/model/scene.xml \
  | ffmpeg -n -f rawvideo -pixel_format rgb24 -video_size 960x540 -framerate 30 -i pipe:0 \
      -c:v libx264 -pix_fmt yuv420p -movflags +faststart "$episode_dir/demo.mp4"
```

На Mac можно выполнить часть `docker run` внутри Lima, а поток кадров передать в FFmpeg на хосте.

## Обучение

`bash T3/train.sh` запускает PPO в Isaac Gym на NVIDIA и экспортирует веса для Participant. `T3/train_mujoco.py` подбирает поправки к выходам суставов или входным командам в нативном MuJoCo. Для сборки образа из завершённого PPO-прогона используйте `bash T3/build_trained.sh`. Готовый образ со стоковыми весами сообщает `self_trained_rl: false` в `ping`. [Подготовка, обучение и сборка](TRAINING.md) · [Каталог моделей](MODELS.md)
