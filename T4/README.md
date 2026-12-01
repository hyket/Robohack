# T4 · Одометрия Unitree Go1

Режим `/entrypoint.sh T4` общего образа запускает одометрию по лидару и IMU. Judge управляет CHAMP, а Participant публикует `/odom` и TF `odom → trunk`. В T5 используется тот же узел. [Архитектура](../architecture.md) · [Требования T4](../Docs/HACKATHON.md#source-5)

[Ядро](core.py) интерполирует ориентацию IMU к метке скана, компенсирует крен и тангаж и оценивает XY сопоставлением с опорным сканом. [ROS-узел](node.py) синхронизирует `/scan` и `/imu/data` и публикует оцениваемую позу по `/clock` с целевой частотой 50 Гц. При устаревании данных узел прекращает публикацию одометрии и сообщает `stale_odometry` в `/t4/status`.

## Проверки

Из этого каталога на хосте с NumPy и SciPy:

```bash
OPENBLAS_NUM_THREADS=1 python3 -m unittest discover -s tests -v
```

Синтетическая проверка в Humble отправляет `/clock`, IMU и лидар, сверяет частоту и каждую пару `/odom` и TF. Следующая команда предполагает, что `PART_IMAGE` задан при [сборке общего образа](../README.md#сборка-и-проверка).

```bash
docker run --rm --pull never --platform linux/amd64 --network none \
  --cap-drop ALL --security-opt no-new-privileges -e ROS_DOMAIN_ID=217 \
  -v "$PWD:/tests:ro" --entrypoint bash "$PART_IMAGE" \
  -ec 'source /opt/ros/humble/setup.bash; python3 /tests/test_tf_receive_ros.py; python3 /tests/ros_smoke.py'
```

Два сохранённых публичных прогона дали около 50 Гц симуляционного времени по обоим выходам, RPE около 1,23% и дрейф до 0,003 м и 0,14°. В более ранних прогонах измеритель фиксировал потери TF. Сохранённые результаты относятся к публичному стенду. Во втором прогоне CSV одометрии и TF совпадают побайтово, поэтому `tf.csv` ссылается на `odom.csv`. [Первый прогон](results/20261122-085857/metrics.json) · [Второй прогон](results/20261122-090938/metrics.json)

## Публичный заезд

Подготовьте `SIM_ROOT`, `SIM_IMAGE` и `PART_IMAGE` по [корневому README](../README.md#публичный-симулятор). В первом терминале запустите Gazebo Highlevel и Participant:

```bash
python3 "$SIM_ROOT/run_local.py" --task T4 --headless --logs \
  --sim-image "$SIM_IMAGE" --participant-image "$PART_IMAGE" --domain 151
```

Во втором терминале из корня Robohack задайте те же `SIM_ROOT` и `PART_IMAGE` и запустите измеритель. Он ждёт готовности и данных, затем задаёт квадрат из четырёх прямых со скоростью 0,2 м/с и четырёх поворотов со скоростью 0,3 рад/с. Для этого локального заезда измеритель должен быть единственным источником `/cmd_vel`. В официальном испытании движением управляет Judge.

```bash
T4_RESULTS_DIR=$(mktemp -d)
printf '%s\n' "$T4_RESULTS_DIR"
T4_RESULTS_DIR="$T4_RESULTS_DIR" SIM_ROOT="$SIM_ROOT" PART_IMAGE="$PART_IMAGE" ROS_DOMAIN_ID=151 \
  bash T4/run_trial.sh
```

Результат включает CSV траекторий и `metrics.json`. [Расчёт метрик](metrics.py) сравнивает относительные перемещения на отрезках истинного пути около метра. Для полной оценки проверьте `/odom` и TF ≥20 Гц симуляционного времени, RPE ≤20%, дрейф за 10 с ≤0,10 м и ≤5°. Короткий замер частоты не заменяет весь квадрат. [Испытатель](record_trial.py)

При подозрении на потери TF запустите [пассивный наблюдатель](tf_probe.py). Он считает доставку и совпадение временных меток. [Фильтр](tf_receive.py) сохраняет сообщения `odom → trunk` из смешанного потока `/tf`. Для GUI можно запускать Simulator с `--gui` или использовать [диагностику клиента Gazebo](gazebo_window.sh).
