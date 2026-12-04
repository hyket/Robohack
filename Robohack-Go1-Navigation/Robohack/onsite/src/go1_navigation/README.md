# Очная навигация Go1

Пакет использует одометрию T4, настройки SLAM и Nav2 из T5 и расчёт нормалей лидара на C++. Один файл запуска поддерживает публичную трассу Gazebo и физический Go1 под ROS 2 Humble.

## Проверка в Gazebo

На Linux с Docker выполните из корня репозитория с **применёнными** изменениями:

```bash
docker build --platform linux/amd64 --target onsite-sim -t go1-onsite-nav:local .
git clone https://github.com/Urika000/go1-simulator-public.git ../go1-simulator-public
export SIM_ROOT="$(realpath ../go1-simulator-public)"
git -C "$SIM_ROOT" checkout --detach 3473f086fd8a111592b4b9d822500c79f20c811a
docker pull --platform linux/amd64 registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0
bash onsite/src/go1_navigation/tests/run_gazebo.sh short
```

Если checkout симулятора уже есть, используйте его в `SIM_ROOT` и пропустите клонирование. Скрипт запускает оба контейнера без доступа к сети робота, ждёт подъёма виртуального Go1 и готовности измерителя, отправляет одну цель на 1,2 м по прямой и показывает путь к журналам. Короткий запуск работает без окна и камер, чтобы проверить движение с меньшей нагрузкой. При необходимости включите камеры через `TEST_CAMERAS=true`. В `result.jsonl` ищите итоговое событие `summary`. Успех короткого теста — `goal_reached: true` по истинной позе Gazebo и `action_status: 4` от Nav2. В `navigation.log` должно быть `scan normals backend: C++`.

Для полного полигона с измерением физических контактов:

```bash
CONTACT_JOURNAL=1 bash onsite/src/go1_navigation/tests/run_gazebo.sh full
```

Для менее узкой трассы добавьте `COURSE_WIDTH=2.0`. Проверьте `contacts.status` и `markers` в сводке. Без `CONTACT_JOURNAL=1` отсутствие столкновений может остаться неподтверждённым. Публичная сцена содержит другой набор меток и оценивается по правилам T5, поэтому её результат нельзя пересчитать напрямую в 60 баллов очного этапа. Истинная поза Gazebo используется только измерителем.

Для проверки прохождения промежуточной точки перед финишем:

```bash
SURVEY_CSV="$PWD/onsite/src/go1_navigation/tests/survey_short.csv" \
  bash onsite/src/go1_navigation/tests/run_gazebo.sh short
```

Короткий тест проверяет `mode:=course`, где карта строится на ходу. Для отдельной проверки сохранённой карты на тех же данных переключите запуск на `mode:=mapping use_sim_time:=true`, сохраните карту командой ниже, перезапустите Gazebo в исходной позе и используйте `mode:=navigate use_sim_time:=true map:=...`. Папка карты должна быть доступна контейнерам картирования и навигации. Начальную позу задайте в RViz2 либо отправьте эквивалентное сообщение в `/initialpose`.

## Картирование и зачётный запуск на Go1

Драйверы движения, лидара и IMU запускаются отдельно с тем же командным `ROS_DOMAIN_ID`.

Из корня Robohack, в окружении ROS 2 Humble с зависимостями Nav2 и SLAM Toolbox:

```bash
colcon build --base-paths onsite/src T5/path_progress_critic --packages-up-to go1_navigation \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Лидар публикует `sensor_msgs/LaserScan` в `/scan` с кадром `base_scan`. IMU публикует `sensor_msgs/Imu` с ориентацией в `/imu/data` с кадром `imu_link`. Статический TF от `trunk` к `base_scan` публикуется по измеренной установке лидара. Параметр `laser_offset` содержит те же XYZ в метрах. T4 предполагает согласованные оси лидара, IMU и корпуса, поэтому ориентацию датчиков нужно проверить до движения. T4 — единственный источник `/odom` и TF `odom → trunk`. Метки датчиков должны использовать синхронизированное системное время.

В командах ниже задайте переменную `LIDAR_XYZ` измеренным массивом `[x,y,z]`.

```bash
ros2 launch go1_navigation onsite.launch.py mode:=mapping laser_offset:="$LIDAR_XYZ"
```

Проведите робота по полигону штатным драйвером вручную, проверьте карту в RViz2 и сохраните её командой `ros2 run nav2_map_server map_saver_cli -f "$PWD/polygon"`. Остановите картирование и ручную подачу скорости перед запуском автономного режима.

```bash
ros2 launch go1_navigation onsite.launch.py mode:=navigate \
  map:="$PWD/polygon.yaml" laser_offset:="$LIDAR_XYZ"
```

AMCL публикует TF `map → odom` на сохранённой карте. Укажите фактическую стартовую позу через **2D Pose Estimate** и проверьте совпадение скана со стенами. Задайте цель через Nav2 в RViz2. Драйвер движения подписывается на `/cmd_vel` (`geometry_msgs/msg/Twist`). В автономном режиме единственным издателем команд для драйвера должен быть сторожевой узел T5. Перед поездкой проверьте на стенде остановку при потере скана, одометрии или команд.

Для обзора стен подберите проходимые позы с нужным направлением камеры по тренировочной карте. Сохраните их по порядку в CSV с заголовком `x,y,yaw`, координатами в `map` и yaw в радианах. Перед попыткой передайте `survey_route:=/абсолютный/путь/route.csv` в запуск. После одной конечной цели из RViz2 робот автоматически попытается пройти промежуточные позы. Он ждёт по две секунды в достигнутых позах, пропускает недостижимые и затем идёт к финишу. Для трассы командные точки выбираются заранее, а объезд препятствий на каждом участке рассчитывает Nav2.

Драйверы реальных камер, распознавание их сжатого видео, запись ROS bag и образы Jetson подключаются при общей сборке команды.
