# Репетиция и сдача навигационной попытки Go1

## Запуск

На головном Jetson поднимите согласованные источники `/scan` и `/imu/data`, драйвер движения FreeDog и передний видеопоток. На двух Orin Nano запустите драйвер боковых камер. Пакет `go1_bringup` запускает T4, AMCL, Nav2, защиту `/cmd_vel` и `go1_aruco`. Все устройства используют выданный `ROS_DOMAIN_ID` и синхронизированные часы. [Подключение Jetson](../../../Docs/GO1-SETUP.md) · [Драйвер боковых камер](../go1_cameras/README.md) · [Топики камер](../go1_aruco/README.md)

Соберите пакет из `onsite` и подключите окружение.

```bash
colcon build --packages-up-to go1_bringup
source install/local_setup.bash
```

Задайте `map_yaml` абсолютным путём к сохранённой карте, `lidar_offset` измеренным массивом XYZ, `robot_radius` измеренным радиусом, `survey_csv` путём к маршруту обзора и `aruco_dictionary` словарём организаторов. [Карта и параметры](../go1_navigation/README.md)

```bash
ros2 launch go1_bringup navigation_attempt.launch.py \
  "map:=$map_yaml" "laser_offset:=$lidar_offset" "robot_radius:=$robot_radius" \
  "survey_route:=$survey_csv" "dictionary:=$aruco_dictionary"
```

На ноутбуке откройте RViz2. Для отображения видеопотоков нужен `compressed_image_transport`.

```bash
rviz2 -d "$(ros2 pkg prefix --share go1_bringup)/config/attempt.rviz"
```

Задайте начальную позу через **2D Pose Estimate**. Проверьте карту, локализацию, обе карты стоимости, маршрут при движении и все три видеопотока. Дождитесь сообщения `Managed nodes are active` от `lifecycle_manager_navigation`.

## Запись одной попытки

1. В отдельном терминале на ноутбуке запустите `ros2 run go1_bringup attempt_bag record "$bag_path"`, указав новый путь к каталогу записи. Дождитесь подписок регистратора.
2. Откройте список меток командой `ros2 service call /go1_aruco/start_attempt std_srvs/srv/Trigger '{}'`. Задайте одну конечную позу через **2D Goal Pose** в RViz2.
3. После финиша или остановки вызовите `ros2 service call /go1_aruco/finish_attempt std_srvs/srv/Trigger '{}'`, сохраните итоговые ID и закройте запись через `Ctrl+C`.
4. Выполните `ros2 run go1_bringup attempt_bag check "$bag_path"`. Проверка читает метаданные записи и подтверждает наличие итогового списка ID. На ноутбуке в отдельном изолированном ROS-домене воспроизведите `ros2 bag play "$bag_path" --clock` и проверьте отображение в RViz2 с `use_sim_time:=true`.

| Данные | Топики |
| --- | --- |
| Движение и координаты | `/cmd_vel`, `/odom`, `/tf`, `/tf_static` |
| Карта и лидар | `/map`, `/scan` |
| Карты стоимости | `/global_costmap/costmap`, `/local_costmap/costmap` и их `costmap_updates` |
| Сжатые видеопотоки | `/camera_left/image_raw/compressed`, `/camera_right/image_raw/compressed`, `/camera_front/image_raw/compressed` |
| Метки | `/aruco/attempt_ids`, `/aruco/detections` при обнаружениях |
| Диагностика заезда | `/amcl_pose`, `/plan`, `/goal_pose` при отправке через топик |

## Сдача на площадке

До зачёта фиксируем коммит Git и digest командного образа для каждого модуля. Головному Jetson нужен образ с FreeDog, драйверами лидара и D435, а также `go1_bringup`. Двум боковым Orin Nano нужен образ с драйвером Unitree Camera SDK и параметром стороны. Для каждого модуля в README указываем тег или digest в Harbor, параметры запуска и ROS-топики. Напарник повторяет запуск по этой инструкции и проверяет воспроизведение. Полную запись попытки, принятой к зачёту, загружаем в Nextcloud площадки. [Требования ТЗ](../../../Docs/ONSITE.md#сдача-решения)
