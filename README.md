# Robohack · Unitree Go1

На очном этапе команда демонстрирует походку на физическом Go1 (40 баллов) и автономную навигацию с Nav2 и ArUco (60 баллов). В репозитории есть симуляционная реализация походки B.R.U.T., одометрии и навигации. Первый шаг на площадке — войти с ноутбука в VLAN команды, проверить время на головном Jetson `dog_hat` и получить от него данные суставов и IMU через FreeDog. За боковые камеры отвечают две одинаковые платы Jetson Orin Nano. [Первое подключение, адреса сервисов и Docker-образы](Docs/GO1-SETUP.md)

- [Требования очного этапа](Docs/ONSITE.md) — задания, баллы, правила попыток и состав сдачи.
- [План на пятерых](Docs/TEAM-START.md#задачи-на-пятерых) — задачи по именам, что подготовить до выезда и что каждому показать на роботе.
- [Структура очного решения](architecture.md#структура-очного-решения) — куда добавлять драйвер, походку, навигацию и камеры, кто собирает образы и какие части T2–T5 можно использовать повторно.

## Заочный этап и симулятор

Код команды работает в контейнере **Participant**. Отдельный **Simulator** моделирует Go1 и запускает испытание. Контейнеры обмениваются сообщениями через ROS 2.

| Испытание | Что делает код | С чего начать |
| --- | --- | --- |
| [T1 · Допуск](T1/README.md) | Сообщает судье, какие режимы поддерживает образ | [`entrypoint.sh`](entrypoint.sh) в режиме `ping` |
| [T2 · Защита суставов](T2/README.md) | Проверяет команды суставов перед исполнением | [`safety_block.py`](T2/safety_block.py) |
| [T3 · Ходьба](T3/README.md) | Превращает заданную скорость в движения суставов с помощью B.R.U.T. | [`participant.py`](T3/participant.py) |
| [T4 · Одометрия](T4/README.md) | Оценивает положение корпуса по лидару и IMU | [`node.py`](T4/node.py) |
| [T5 · Навигация](T5/README.md) | Строит карту, ведёт Go1 к цели и распознаёт метки ArUco | [`t5.launch.py`](T5/t5.launch.py) |

Общий образ из корня запускает `ping`, `T3`, `T4` и `T5`. T2 можно проверить в отдельном образе. Его Safety Block также работает внутри T3. [Регламент заочного этапа](Docs/HACKATHON.md) · [Архив заочного этапа](Docs/archive/remote-stage/)

## Сборка и проверка

Из корня репозитория соберите образ Participant для симулятора и запустите `ping`. Нужны запущенный Docker, Buildx и доступ к репозиториям пакетов при сборке. Команда берёт исходники из последнего коммита `main`. Для проверки другой ревизии задайте её в `COMMIT` и используйте соответствующий тег. Во время `ping` сеть отключена.

```bash
COMMIT=$(git rev-parse --verify main)
PART_IMAGE="go1-participant:main-$(git rev-parse --short=12 "$COMMIT")"
BUILD_ROOT=$(mktemp -d)
git worktree add --detach "$BUILD_ROOT" "$COMMIT"
docker buildx build \
  --platform linux/amd64 --provenance=false --load \
  --label "org.opencontainers.image.revision=$COMMIT" --tag "$PART_IMAGE" "$BUILD_ROOT"
git worktree remove "$BUILD_ROOT"
docker image inspect --format '{{.Os}}/{{.Architecture}} {{.Config.User}}' "$PART_IMAGE"
time docker run --rm --pull never --platform linux/amd64 --network none \
  --cap-drop ALL --security-opt no-new-privileges \
  --entrypoint /entrypoint.sh "$PART_IMAGE" ping
```

Ожидаются `linux/amd64 participant`, код завершения `0` и один JSON за 10 секунд или быстрее.

```json
{"protocol_version":"1.0","supported_tasks":["T3","T4","T5"],"self_trained_rl":true,"preferred_speed_mps":0.6}
```

### Публичный симулятор

После проверки `ping` подготовьте исходники и образ Simulator в том же терминале, чтобы сохранилось значение `PART_IMAGE`. Если запускаете в другом терминале, задайте в нём `PART_IMAGE`, `SIM_ROOT` и `SIM_IMAGE`.

```bash
SIM_REV=3473f086fd8a111592b4b9d822500c79f20c811a
SIM_ROOT="$PWD/output/simulator/go1-simulator-public-$SIM_REV"
SIM_IMAGE=registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0
if [ ! -f "$SIM_ROOT/run_local.py" ]; then
  mkdir -p "$SIM_ROOT"
  git init "$SIM_ROOT" &&
    git -C "$SIM_ROOT" fetch --depth 1 https://github.com/Urika000/go1-simulator-public.git "$SIM_REV" &&
    git -C "$SIM_ROOT" checkout --detach FETCH_HEAD
fi
docker pull --platform linux/amd64 "$SIM_IMAGE"
```

Выберите режим. Завершите текущий запуск перед переходом к следующему.

- [T3 · Один эпизод ходьбы](T3/README.md#публичный-симулятор)
- [T4 · Заезд по квадрату с замером одометрии](T4/README.md#публичный-заезд)
- [T5 · Запуск курса](T5/README.md) и [замер цели, меток и контактов](T5/evaluate.md)

## Публикация

Для очного этапа до зачёта фиксируем код и образы модулей в локальном Registry. После зачёта сдаём запись принятой навигационной попытки в локальный Nextcloud. [Состав сдачи очного этапа](Docs/ONSITE.md#сдача-решения)

Порядок отправки коммита и проверенного образа заочного этапа находится в [инструкции T1](T1/README.md#публикация).

## Камеры и ArUco на физическом Go1

### Где читать код

1. `side_camera.cpp` получает стереокадр от SDK, сохраняет время съёмки и отправляет JPEG в топик левой или правой камеры. [Драйвер боковых камер](onsite/src/go1_cameras/src/side_camera.cpp)
2. `detector.hpp` декодирует JPEG в изображение в оттенках серого, ищет метки через OpenCV и возвращает список ID кадра. [Распознавание меток](onsite/src/go1_aruco/src/detector.hpp)
3. `aruco_node.cpp` слушает обе боковые камеры и D435. Узел публикует ID каждого кадра. В итог попытки ID попадает после подтверждения на двух последовательных кадрах одной камеры. [Узел ROS 2](onsite/src/go1_aruco/src/aruco_node.cpp)

### Запуск и запись

На обеих корпусных Jetson Orin Nano используется один образ `robohack/go1-cameras:onsite`. Передайте `GO1_CAMERA_SIDE=left` или `right`, номер `GO1_CAMERA_DEVICE` для соответствующего `/dev/videoN` и назначенный `ROS_DOMAIN_ID`. [Сборка образа, команда запуска и проверка на стенде](onsite/src/go1_cameras/README.md)

На головном Jetson соберите детектор и установите для драйвера D435 плагин `compressed_image_transport`. Запустите оба узла в отдельных терминалах с тем же `ROS_DOMAIN_ID`. [Драйвер D435](https://github.com/realsenseai/realsense-ros) · [Сборка детектора](onsite/src/go1_aruco/README.md)

```bash
ros2 launch realsense2_camera rs_launch.py camera_namespace:=camera camera_name:=front
ros2 run go1_aruco aruco_node
```

| Источник | Топик | Тип |
| --- | --- | --- |
| Левая Jetson Orin Nano | `/camera/left/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` |
| Правая Jetson Orin Nano | `/camera/right/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` |
| Передняя D435 на головном Jetson | `/camera/front/color/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` |
| Детектор на головном Jetson | `/aruco/detections`, `/aruco/unique_ids` | `std_msgs/msg/String` |

На ноутбуке установите плагин `compressed_image_transport` и добавьте в RViz2 Humble три отображения **Image**. В поле **Topic** укажите полные имена из таблицы с суффиксом `/compressed`. По этому суффиксу RViz2 выбирает транспорт. Для боковых потоков выберите **Best Effort**. [Выбор транспорта в RViz2 Humble](https://github.com/ros2/rviz/blob/humble/rviz_default_plugins/src/rviz_default_plugins/displays/image/get_transport_from_topic.cpp)

Для пробной записи камер выполните:

```bash
ros2 bag record -o go1_video_check \
  /camera/left/image_raw/compressed /camera/right/image_raw/compressed \
  /camera/front/color/image_raw/compressed /aruco/detections /aruco/unique_ids
```

Проведите [пробную попытку с ArUco](onsite/src/go1_aruco/README.md#учёт-за-попытку), остановите запись, проверьте количество сообщений через `ros2 bag info go1_video_check` и откройте три видео в RViz2 при `ros2 bag play go1_video_check`. Для зачётной записи добавьте все [обязательные навигационные топики](Docs/ONSITE.md#сдача-решения).
