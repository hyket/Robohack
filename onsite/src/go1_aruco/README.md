# go1_aruco

ROS 2 Humble, C++17, OpenCV 4 с ArUco. Пакет предназначен для головного компьютера. На Ubuntu 22.04 зависимости OpenCV ставятся командой `sudo apt install libopencv-dev libopencv-contrib-dev`.

Поместите пакет в `onsite/src/go1_aruco`. В корне workspace выполните:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select go1_aruco
source install/setup.bash
ros2 run go1_aruco aruco_node
```

Входы — `/camera/left/image_raw/compressed` и `/camera/right/image_raw/compressed` типа sensor_msgs/msg/CompressedImage. Имена меняются обычным ROS remap. Подписчик принимает новые кадры в режиме best effort с очередью на один кадр для каждой стороны. Камеры и детектор должны использовать общий ROS_DOMAIN_ID. Для непрерывного источника порядок запуска произвольный. Для однокадровой отладки с go1_snapshot запустите детектор первым. При пропуске единственного кадра во время обнаружения узлов DDS можно воспроизвести сохранённый снимок командой из следующего раздела.

## Проверка одного сохранённого снимка

Если go1_snapshot уже запущен и хранит кадр, запустите детектор с отдельным профилем для обоих входов, добавив параметры ROS:

```bash
ros2 run go1_aruco aruco_node --ros-args -p snapshot_mode:=true
```

Этот режим требует reliable/transient_local на источниках, как в go1_snapshot. При новой попытке в потоковом режиме перезапустите детектор, чтобы очистить список ID.

Выход `/aruco/detections` повторяет формат T5: std_msgs/msg/String с JSON вида `{"ids":[3,42]}`. Сообщение публикуется для каждого кадра с метками. Выход `/aruco/unique_ids` хранит отсортированные ID за время работы процесса. Для просмотра выполните `ros2 topic echo /aruco/unique_ids std_msgs/msg/String --qos-durability transient_local --once`. По умолчанию используется DICT_4X4_50 из T5. Сверьте словарь с комплектом на стенде.

Проверка алгоритма после сборки: `colcon test --packages-select go1_aruco && colcon test-result --verbose`.
