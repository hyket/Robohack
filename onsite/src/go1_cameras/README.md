# go1_cameras

Один узел для левой и правой камер Go1. Каждая камера публикует полный стереокадр Unitree как один `sensor_msgs/msg/CompressedImage`. Захват выполняется через Unitree Camera SDK и OpenCV 4.1.1 из камерной базы площадки. Метка времени JPEG берётся из кадра SDK. Часы камерных Jetson, головного модуля и ноутбука должны быть синхронизированы.

| Параметр `side` | ROS-топик |
| --- | --- |
| `left` | `/camera_left/image_raw/compressed` |
| `right` | `/camera_right/image_raw/compressed` |

Эти имена использует [детектор ArUco](../go1_aruco/README.md), а также [конфигурация RViz2 и записи попытки](../go1_bringup/README.md).

## Сборка и запуск образа

Соберите образ из корня репозитория на ARM64 или на сборщике с поддержкой `linux/arm64`. На обеих платах сверяйте версию Jetson Linux командой `head -n 1 /etc/nv_tegra_release` и уточняйте совместимость камерной базы с этой версией. При наличии доступа к локальному Harbor можно передать полный адрес той же базы через `--build-arg CAMERA_BASE=...`. После проверки обеих плат зафиксируйте один digest образа команды. [Образы и оборудование площадки](../../../Docs/GO1-SETUP.md#какие-docker-образы-брать)

```bash
docker buildx build --platform linux/arm64 --load \
  -f onsite/deploy/cameras.Dockerfile -t robohack/go1-cameras:onsite onsite/src/go1_cameras
```

На каждом Orin Nano задайте выделенный команде `ROS_DOMAIN_ID`, свою сторону и номер устройства. Ниже пример для левой платы с `/dev/video0`. Сопоставление платы, камеры и номера устройства проверьте на стенде по изображению. Узел при старте выводит номер позиции из SDK.

```bash
SIDE=left
DEVICE=0
VIDEO="/dev/video${DEVICE}"
docker run --rm --runtime nvidia --network host --ipc host \
  --device "$VIDEO" \
  -e HOST_UID="$(id -u)" -e HOST_GID="$(id -g)" -e ROS_DOMAIN_ID \
  -e GO1_CAMERA_SIDE="$SIDE" -e GO1_CAMERA_DEVICE="$DEVICE" \
  robohack/go1-cameras:onsite
```

Штатный entrypoint камерной базы добавляет пользователя `ros` в группу переданного видеоустройства. Если на площадке выдали конфигурацию DDS, подключите её каталог в `/home/ros/ros2_custom_config_setup`. Скрипт запуска загрузит `setup.sh` из него.

Сборка из исходников внутри камерной базы выполняется из каталога `onsite`.

```bash
source /opt/ros/humble/install/setup.bash
if [ -r /opt/cyclonedds_ws/install/setup.bash ]; then
  source /opt/cyclonedds_ws/install/setup.bash
fi
colcon build --packages-select go1_cameras
source install/setup.bash
ros2 run go1_cameras side_camera --ros-args -p side:=left -p device:=0
```

Параметры запуска `publish_fps` и `jpeg_quality` задают целевую частоту публикации и качество JPEG, по умолчанию 10 Гц и 85. У каждой стороны свой `frame_id`, по умолчанию `left_side_camera` или `right_side_camera`. В потоковом режиме используется Best Effort / Volatile с очередью на один кадр.

Если SDK возвращается без свежего кадра пять секунд, драйвер пробует штатно остановить захват. При зависании запуска, чтения или остановки SDK отдельный поток завершает процесс камеры с ошибкой через десять секунд без прогресса. В режиме одиночного снимка этот контроль заканчивается после освобождения камеры.

## Проверка на стенде

1. Запустите один образ на обеих платах, подставив `SIDE=right` на правой. На ноутбуке откройте оба потока в RViz2 и по очереди закройте объектив каждой камеры, чтобы проверить привязку стороны.
2. Проверьте обновление кадров и заголовки на обоих топиках через `ros2 topic hz` и `ros2 topic echo --field header` с параметром `--qos-reliability best_effort` у `echo`. Сверьте `header.stamp` с системным временем головного Jetson. Детектор пропускает кадры старше 200 мс.
3. Подключите D435 к головному модулю, покажите известную метку каждой боковой камере и проверьте все три потока вместе с записью. [Просмотр и запись попытки](../go1_bringup/README.md#запись-одной-попытки)

Для диагностики одного снимка добавьте `-p snapshot_mode:=true` к запуску `side_camera`. Узел освобождает устройство после публикации и хранит этот кадр для позднего подписчика (Reliable / Transient Local).
