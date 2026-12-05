# go1_aruco

Детектор запускается на головном Jetson. Для сборки нужны ROS 2 Humble и OpenCV с ArUco. Для системного OpenCV установите `libopencv-dev` и `libopencv-contrib-dev` в головном образе. Для несистемного OpenCV с ArUco укажите `-DOpenCV_DIR=...` через `colcon build --cmake-args`.

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select go1_aruco
source install/setup.bash
ros2 run go1_aruco aruco_node
```

Детектор подписывается на сжатые кадры левой, правой и передней камеры. Входы перечислены в [корневом README](../../../README.md#камеры-и-aruco-на-физическом-go1). Их можно переименовать обычным ROS remap. Каждый вход принимает новые кадры с Best Effort и очередью на один кадр. Перед зачётом сверьте словарь с организаторами. По умолчанию используется `DICT_4X4_50` из T5. При необходимости укажите `--ros-args -p dictionary:=DICT_5X5_100` с нужным именем. Поддерживаются словари от `DICT_4X4_*` до `DICT_7X7_*`, где `*` равно 50, 100, 250 или 1000, и `DICT_ARUCO_ORIGINAL`.

## Учёт за попытку

Выходы имеют тип `std_msgs/msg/String` и формат `{"ids":[3,42]}`. В `/aruco/detections` поступают ID каждого кадра с метками. В `/aruco/unique_ids` хранится отсортированный набор ID попытки, доступный поздним подписчикам через Reliable / Transient Local.

1. Запустите запись rosbag, затем вызовите `ros2 service call /aruco/start_attempt std_srvs/srv/Trigger '{}'` непосредственно перед подачей цели в RViz2. Узел очищает итог предыдущей попытки и добавляет только метки из кадров со временем съёмки от начала новой попытки.
2. После финиша или остановки вызовите `ros2 service call /aruco/finish_attempt std_srvs/srv/Trigger '{}'`. Ответ содержит итоговые ID. Сервис повторно публикует список для записи в bag. Остановите запись после получения ответа.
3. Просмотреть последний итог можно командой `ros2 topic echo /aruco/unique_ids std_msgs/msg/String --qos-durability transient_local --once`. Запускайте новую попытку через сервис начала.

## Проверка

Проверка декодирования JPEG и распознавания после сборки выполняется через `colcon test --packages-select go1_aruco && colcon test-result --verbose`.

Для отладки сохранённого кадра запустите боковой драйвер и детектор с `--ros-args -p snapshot_mode:=true`. В этом режиме детектор ждёт Reliable / Transient Local с боковых камер и собирает ID снимков сразу после запуска. Для проверки потоков на стенде поднесите одну и ту же метку по очереди к боковым камерам и D435. Она должна появляться в текущих детекциях с каждого входа и один раз в итоге попытки. Затем начните новую попытку с другой меткой и сверьте список.
