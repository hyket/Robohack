# Просмотр камеры Go1 с ArUco

Окно показывает последний RGB-кадр выбранной камеры. Зелёный контур и ID
соответствуют меткам, найденным в этом кадре тем же детектором OpenCV, который
использует T5.

```text
Gazebo RGB → подписка ROS 2 → DICT_4X4_50 → JPEG → окно GTK 3
```

Для захвата нужны ROS 2 Humble, OpenCV с `cv2.aruco` и NumPy. Они уже есть в
образе Participant из [штатной сборки](../README.md#сборка-и-проверка). Запускайте захват отдельным локальным
процессом после старта Gazebo Course. Диагностический скрипт остаётся вне
сборки Participant. Кадр и разметка сохраняются в локальный JPEG.

| Значение `--camera` | RGB-топик |
| --- | --- |
| `camera` (по умолчанию) | `/camera/image_raw` |
| `camera_chin` | `/camera_chin/image_raw` |
| `camera_left` | `/camera_left/image_raw` |
| `camera_right` | `/camera_right/image_raw` |
| `camera_rearDown` | `/camera_rearDown/image_raw` |

Укажите `--fps`, чтобы изменить лимит в 5 обновлений за секунду реального
времени. Для единственного JPEG добавьте `--once`. Каталог `--output` должен
существовать. Файл заменяется целиком после кодирования каждого кадра.

## Linux с обычным Gazebo Course

Пример для Simulator в сети хоста. Задайте домен и XML из его запуска.
Если запуск использует отдельное сетевое пространство, укажите
`--network "container:$SIM"` с именем контейнера Simulator.

```bash
ROBOHACK_ROOT=/absolute/path/to/Robohack
SIM_ROOT=/absolute/path/to/go1-simulator-public
DOMAIN=151
PART_IMAGE="${PART_IMAGE:?Set PART_IMAGE to the image from the root build}"
DDS_XML="$(cat "$SIM_ROOT/user_data/ros2_custom_config_setup/cyclonedds_local.xml")"
FRAMES="$(mktemp -d)"
printf 'FRAMES=%s\n' "$FRAMES"

docker run --rm --pull never --network host --user "$(id -u):$(id -g)" \
  -e ROS_DOMAIN_ID="$DOMAIN" -e CYCLONEDDS_URI="$DDS_XML" -e ROS_LOG_DIR=/preview/ros-log \
  -v "$ROBOHACK_ROOT/T5:/src:ro" -v "$FRAMES:/preview" \
  --entrypoint bash "$PART_IMAGE" \
  -c 'source /opt/ros/humble/setup.bash
    exec python3 /src/aruco_preview.py capture --camera camera --output /preview/frame.jpg'
```

Если ROS 2 и OpenCV уже установлены на Linux-хосте, запустите тот же
`capture` из оболочки с окружением Simulator и укажите локальный путь
`--output "$FRAMES/frame.jpg"`.

## Ubuntu в Parallels

Запускайте окно нативным `/usr/bin/python3` внутри графического сеанса Ubuntu.
Второй процесс, `capture`, использует Humble и OpenCV из образа Participant.
Для стенда Podman с `--rootfs` выполните команды в госте, пока Simulator
запущен. Переменные ниже соответствуют стенду B2.

```bash
ROBOHACK_ROOT=/absolute/path/to/Robohack
SIM=simulator-container-name
PART_ROOT=/absolute/path/to/participant/rootfs
DDS_CONFIG=/absolute/path/to/cyclonedds.xml
DDS_XML="$(cat "$DDS_CONFIG")"
DOMAIN=181
FRAMES="$(mktemp -d)"
install -m 644 "$ROBOHACK_ROOT/T5/"{aruco_preview,aruco_node,marker_detector}.py "$FRAMES/"
printf 'FRAMES=%s\n' "$FRAMES"

sudo podman run --rm --read-only --network "container:$SIM" --user "$(id -u):$(id -g)" \
  -e ROS_DOMAIN_ID="$DOMAIN" -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e CYCLONEDDS_URI="$DDS_XML" -e ROS_LOG_DIR=/mnt/ros-log \
  -v "$FRAMES:/mnt" \
  --rootfs "$PART_ROOT" bash -c 'source /opt/ros/humble/setup.bash
    exec python3 /mnt/aruco_preview.py capture --camera camera --output /mnt/frame.jpg'
```

## Окно и проверка

Откройте второй терминал графического сеанса на машине с каталогом `FRAMES`.
Для окна нужны системные пакеты `python3-gi` и `gir1.2-gtk-3.0`.
Укажите путь к репозиторию и каталог, выведенный командой запуска захвата.

```bash
ROBOHACK_ROOT=/absolute/path/to/Robohack
FRAMES=/absolute/path/from/capture
/usr/bin/python3 "$ROBOHACK_ROOT/T5/aruco_preview.py" view "$FRAMES/frame.jpg"
```

1. Убедитесь, что окно получает кадры выбранной камеры. После 5 секунд без
   обновления окно показывает статус «Кадры не обновляются».
2. При появлении метки проверьте, что контур лежит на её границе, а ID
   отображается на том же кадре. Когда камера теряет метку, контур исчезает.
3. Перезапустите захват с `--camera camera_left` и проверьте боковой ракурс.
   Закройте окно и завершите захват через Ctrl+C.
