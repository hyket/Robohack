# Стыковка `go1_driver` и `go1_gait`

Проверенная версия драйвера — `Mantsurov` на `3bd88aa113f018a35c240b56dba776c74e81e22e`. На реальном Go1 начинаем с `read_only` и пассивного приёма `LowState`. В этой версии `highlevel` и `lowlevel` доступны на имитаторе. [Режимы драйвера](https://github.com/hyket/Robohack/blob/3bd88aa113f018a35c240b56dba776c74e81e22e/onsite/src/go1_driver/README.md#стендовые-режимы-управления) · [Контракт](GO1-ROS-INTERFACE.md)

## 1. Первый запуск на `dog_hat`

Вадим проверяет доступ в VLAN, одинаковый командный `ROS_DOMAIN_ID` на Jetson и ноутбуке, `chronyc sources -n -v` и `chronyc tracking` на хостах. Мансуров подтверждает ревизию FreeDog, источник уже идущего `LowState`, локальный IPv4 и порт приёма и IPv4 отправителя. Установите Python-часть согласованной ревизии в среду узла. Ветка проверена с Beta 3 и требует Python 3.10 или новее. [Подключение и часы](GO1-SETUP.md#проверка-времени-и-телеметрии) · [Зависимости и запуск драйвера](https://github.com/hyket/Robohack/blob/3bd88aa113f018a35c240b56dba776c74e81e22e/onsite/src/go1_driver/README.md#пассивный-приём-freedog-на-dog_hat)

В копии с `go1_driver` из корня репозитория выполните команды ниже. Переменные задаются по выданным параметрам.

```bash
source /opt/ros/humble/setup.bash
(cd onsite && colcon build --packages-select go1_driver)
source onsite/install/local_setup.bash
python3 onsite/src/go1_driver/tools/check_environment.py
export ROS_DOMAIN_ID="${TEAM_ROS_DOMAIN_ID:?задайте домен команды}" ROS_LOCALHOST_ONLY=0

ros2 run go1_driver go1_driver --ros-args \
  -p mode:=read_only -p telemetry_source:=freedog_udp -p use_sim_time:=false \
  -p "freedog_bind_ip:=${GO1_RX_IP:?задайте локальный IP приёма}" \
  -p "freedog_port:=${GO1_RX_PORT:?задайте локальный порт приёма}" \
  -p "freedog_peer_ip:=${GO1_TX_IP:?задайте IP отправителя}"
```

На первом слоте Go1 стоит неподвижно, запущен один драйвер для телеметрии. При пустых топиках проверьте наличие `LowState`, адрес отправителя и параметры приёма. После перезапуска контроллера перезапустите пассивный узел, чтобы сбросить сохранённый счётчик кадров. [Приём LowState и счётчик кадров](https://github.com/hyket/Robohack/blob/3bd88aa113f018a35c240b56dba776c74e81e22e/onsite/src/go1_driver/go1_driver/freedog_udp.py#L37-L61)

## 2. Принять телеметрию

На ноутбуке в том же командном домене и с `ROS_LOCALHOST_ONLY=0` проверьте предлагаемый QoS, затем запишите 10–15 секунд после появления обоих потоков. Завершите запись через `Ctrl+C`.

```bash
ros2 topic info /joint_states --verbose
ros2 topic info /imu/data --verbose
ros2 bag record -s sqlite3 -o go1-first-slot /joint_states /imu/data
ros2 bag info go1-first-slot
python3 onsite/tools/check_go1_telemetry.py go1-first-slot
```

- Подписчик на ноутбуке видит `BEST_EFFORT`, `VOLATILE` у обоих топиков. Смотрим частоту уникальных пар около 50 Гц и интервалы между свежими парами меньше 100 мс. Два отдельных `topic echo --once` могут поймать разные кадры. Повтор SDK-кадра сохраняет старую метку, поэтому частота публикаций сама по себе недостаточна.
- Проверка записи сравнивает точные метки пары, порядок 12 имён `FR → FL → RR → RL` по `hip, thigh, calf`, конечность данных, `imu_link` и норму кватерниона. Скрипт также выводит повторы, регрессии и максимальные разрывы. Ненулевой код означает ошибку формата, меток или разрыв от 100 мс.
- На площадке Мансуров и Марченко отдельно сверяют с роботом знаки углов, радианы и рад/с, оси IMU и направление гравитации. Декодер переносит значения SDK напрямую. Запись отдаём Марченко для прогона `go1_gait` на данных Go1. [Поля контракта](GO1-ROS-INTERFACE.md#поля-сообщений) · [Отображение полей SDK](https://github.com/hyket/Robohack/blob/3bd88aa113f018a35c240b56dba776c74e81e22e/onsite/src/go1_driver/go1_driver/freedog_udp.py#L63-L71)

## 3. Проверить остановку

Чтобы повторить проверки драйвера с подставными входами, из корня ветки Мансурова в изолированном ROS 2 Humble запустите два набора тестов управления.

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=56
PYTHONPATH="$PWD/onsite/src/go1_driver${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m unittest discover -s onsite/src/go1_driver/test -p 'test_control*.py' -v
```

На изолированном стенде запускаем два пакета вместе. Драйвер в `mode:=lowlevel`, `telemetry_source:=mock`, узел походки обычным `ros2 run go1_gait go1_gait`. Тестовый издатель начинает с нулевого `/cmd_vel`, затем повторяет ненулевую скорость. По счётчику принятия команд в MockSdk подтверждаем, что цели B.R.U.T. дошли до драйвера. Каждый защитный сценарий начинаем с нового экземпляра драйвера.

| Сценарий | Что делаем на стенде | Что проверяем у драйвера |
| --- | --- | --- |
| Штатная остановка | Подаём нулевой `Twist` | `zero_velocity`, с новой командой и свежими целями снова принимает цели |
| Обрыв целей | Останавливаем `go1_gait`, сохраняем скорость и телеметрию | `joint_targets_timeout` при истечении 100 мс |
| Обрыв скорости | Останавливаем издателя `/cmd_vel`, сохраняем телеметрию | `cmd_vel_timeout` при истечении 250 мс |
| Обрыв телеметрии | Прекращаем выдачу кадров тестовым SDK | `telemetry_timeout` при истечении 100 мс |

После каждого защитного стопа возвращаем потоки и подаём нулевую, затем новую ненулевую скорость. Счётчик команд должен оставаться прежним до явного перезапуска. Интервалы считаются от последнего валидного входа. Защитный запрос выполняется на очередной проверке, цикл драйвера составляет 20 мс. [Логика стопа](https://github.com/hyket/Robohack/blob/3bd88aa113f018a35c240b56dba776c74e81e22e/onsite/src/go1_driver/go1_driver/control.py#L102-L150)

**Физическая остановка — отдельная проверка после готовности транспорта.** На Jetson проверьте `LD_BIND_NOW=1 python3 onsite/src/go1_driver/tools/check_environment.py --native-sdk`, фактическое применение ограничений суставов и проверки самоколлизий, действие остановки при завершении узла и потере связи. В текущей ветке при завершении узла закрываются сокеты. Живой путь FreeDog и реакцию контроллера Go1 проверяем отдельно с Мансуровым. [Проверка среды Jetson](https://github.com/hyket/Robohack/blob/3bd88aa113f018a35c240b56dba776c74e81e22e/onsite/src/go1_driver/README.md#проверка-среды-dog_hat) · [Завершение узла](https://github.com/hyket/Robohack/blob/3bd88aa113f018a35c240b56dba776c74e81e22e/onsite/src/go1_driver/go1_driver/node.py#L119-L131)

## Что проверено на стенде

В ROS 2 Humble x86-64 в контейнере без внешней сети прошёл 21 тест драйвера с FreeDog Beta 3 и закреплённым офлайн-ядром походки. С текущим узлом `go1_gait` отдельно прошли все четыре сценария из таблицы. Проверка rosbag приняла запись из 124 пар с частотой 49,58 Гц и вернула ошибку на записях с несовпадающими метками и с разрывом 100 мс. Старый `test_gait_loopback.py` при запуске с текущим `go1_gait` падает на импорте `CHECKPOINT`. Для общей ветки этот тест нужно перевести на запуск текущего узла. [Стендовый тест из ветки драйвера](https://github.com/hyket/Robohack/blob/3bd88aa113f018a35c240b56dba776c74e81e22e/onsite/src/go1_driver/test/test_gait_loopback.py#L33-L38)
