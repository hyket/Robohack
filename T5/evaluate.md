# Локальная оценка T5 на публичной трассе

Проверка отправляет одну цель через action `/navigate_to_pose` и записывает фактическую позу, обнаружения ArUco и физические контакты. Измеритель запускается в контейнере Simulator. В Docker-образ Participant входят только узлы решения.

| Трасса | Цель в `map` (x, y, yaw) | Меток | Для 5 баллов за ArUco | Для 12 баллов за ArUco |
| --- | --- | ---: | ---: | ---: |
| 1 м | (22.7, 0.0, 0.0) | 19 | 10 | 16 |
| 2 м | (22.7, 0.35, 0.0) | 21 | 11 | 17 |

Координаты целей взяты из `goal_sender.launch.py` публичного симулятора, идентификаторы сверены с мирами Gazebo и файлами `course_w*_markers.yaml`. Для трассы 2 м в таблице указана цель публичного launch-файла.

## Запуск

На Linux-хосте с Docker и уже загруженными образами задайте абсолютные пути к двум репозиториям. Для каждого эпизода запускаются новые контейнеры с исходным стартом `(0, 0, 0)`.

```bash
SIM_ROOT=/absolute/path/to/go1-simulator-public
ROBOHACK_ROOT=/absolute/path/to/Robohack
SIM_IMAGE=registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0
PART_IMAGE=go1-participant:t5
DOMAIN=151
WIDTH=1.0
GOAL_Y=0.0
SIM=robohack-t5-eval-sim
PART=robohack-t5-eval-part
DDS_XML="$(cat "$SIM_ROOT/user_data/ros2_custom_config_setup/cyclonedds_local.xml")"

OBSERVER_DIR="$(mktemp -d)"
WORLD="course_w${WIDTH/./}"
WORLD_DIR=/home/ros/go1_ws/install/go1_simulation/share/go1_simulation/worlds
docker run --rm --pull never --network none --platform linux/amd64 \
  -v "$ROBOHACK_ROOT/T5:/src:ro" -v "$OBSERVER_DIR:/out" \
  --entrypoint bash "$SIM_IMAGE" /src/contact_overlay.sh

cd "$SIM_ROOT"
SIM_IMAGE="$SIM_IMAGE" ROS_DOMAIN_ID="$DOMAIN" GO1_DDS_LOCAL=1 \
GO1_SIM_CYCLONEDDS_URI=file:///home/ros/ros2_custom_config_setup/cyclonedds_local.xml \
docker compose -p robohack-t5-eval -f docker-compose.yml -f docker-compose.headless.yml \
  run --rm --no-deps --pull never -d --name "$SIM" \
  -v "$OBSERVER_DIR/libt5_contact_observer.so:/t5-observer/libt5_contact_observer.so:ro" \
  -v "$OBSERVER_DIR/$WORLD.world:$WORLD_DIR/$WORLD.world:ro" \
  -v "$ROBOHACK_ROOT/T5/evaluate.py:/tmp/t5-judge/evaluate.py:ro" \
  -v "$ROBOHACK_ROOT/T5/contact_journal.py:/tmp/t5-judge/contact_journal.py:ro" course \
  ros2 launch go1_simulation scenario.launch.py scenario:=course width:="$WIDTH" \
  gui:=false lockstep:=true cameras:=true auto_goal:=false

docker run --rm --pull never --platform linux/amd64 --network host --cap-drop ALL \
  --security-opt no-new-privileges --name "$PART" -e ROS_DOMAIN_ID="$DOMAIN" \
  -e CYCLONEDDS_URI="$DDS_XML" -d "$PART_IMAGE" T5
```

Для трассы шириной 2 м установите `WIDTH=2.0` и `GOAL_Y=0.35`. При использовании общего изолированного сетевого пространства вместо сети хоста укажите `--network "container:$SIM"` для Participant и клиента action.

Дождитесь готовности CHAMP и перехода управляемых узлов Nav2 в состояние active. В отдельном терминале с теми же переменными запустите измеритель.

```bash
docker exec "$SIM" bash -c 'source /etc/go1_sim_env.sh
  exec python3 /tmp/t5-judge/evaluate.py --width "$1" --until-action-end \
    --contact-log /tmp/t5-contact-steps.tsv' _ "$WIDTH" | tee "t5-$WIDTH-evaluation.jsonl"
```

После строки `"event": "ready"` отправьте ровно одну цель. Клиент action запускается отдельным процессом и использует ROS-пакеты из локального образа Participant.

```bash
docker run --rm --pull never --platform linux/amd64 --network host --cap-drop ALL \
  --security-opt no-new-privileges -e ROS_DOMAIN_ID="$DOMAIN" \
  -e CYCLONEDDS_URI="$DDS_XML" --entrypoint /bin/bash "$PART_IMAGE" \
  -c 'source /opt/ros/humble/setup.bash; exec ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "$1"' \
  _ "{pose: {header: {frame_id: map}, pose: {position: {x: 22.7, y: $GOAL_Y}, orientation: {w: 1.0}}}}"
```

После строки `"event": "summary"` сохраните журнал и остановите оба контейнера.

```bash
docker cp "$SIM:/tmp/t5-contact-steps.tsv" "t5-$WIDTH-contacts.tsv"
docker stop --timeout 5 "$PART" "$SIM"
```

## Как читать результат

- `goal_reached` определяется по `/odom/ground_truth` с частотой 20 Гц. Один отсчёт должен одновременно уложиться в 0,5 м и 30°. Поле `action_status` хранит отдельный статус Nav2.
- `action_started.sim_ns` задаёт начало окна по метке принятия цели `accepted_sim_ns`. Если метка отсутствует или равна нулю, используется время измерителя `observed_sim_ns`.
- `markers` показывает долю уникальных опубликованных ID из списка текущей сцены. Измеритель записывает время получения сообщений и учитывает их начиная с принятия цели. `points_before_visibility_check` показывает баллы по этим ID до судейской проверки видимости.
- Плагин Simulator читает `ContactManager` в `WorldUpdateEnd` на каждом шаге физики. Для каждой неупорядоченной пары он суммирует модули сил всех точек со стороны робота. Нарушение фиксируется от 5 Н в течение 20 последовательных шагов по 1 мс. Исключаются самоколлизии и контакт стоп с разрешённым полом. В журнале сохраняются время каждого шага и число нагруженных пар с участием робота, включая стопы. Пропуск, повреждённый отсчёт или отсутствие силовой обратной связи за весь интервал дают `unverified`, если нарушение ещё не доказано.
- Без `--contact-log` измеритель читает резервный поток `gz topic`. Он сообщает зафиксированные нарушения, а в остальных случаях возвращает `unverified`. Для подтверждения отсутствия столкновений нужен журнал плагина.
- С опцией `--until-action-end` поле `contacts_at_physical_goal` охватывает интервал от принятия цели до первого попадания в допуск, а `contacts` — интервал до получения конечного статуса action (или до тайм-аута). Оба окна можно пересчитать по сохранённому журналу командой `python3 T5/contact_journal.py t5-1.0-contacts.tsv --world course_w10 --start-ns START --end-ns END`. Границы берутся из полей `start_ns`, `goal_pose.sim_ns` и `end_ns` сводки.
- При разрывах телеметрии `null` в полях баллов означает, что измеритель не смог проверить критерий. Локальные лимиты `--max-sim-seconds` (360) и `--max-wall-seconds` (5400) ограничивают время записи. Итог относится к указанной причине завершения и конкретному публичному прогону.

Структурные проверки расчётов запускаются на хосте командой `python3 -m unittest T5.test_evaluate -v`.
