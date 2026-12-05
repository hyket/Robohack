# Стендовая телеметрия Go1

[Команды сборки и запуска](../../../README.md#головной-jetson--драйвер-go1) рассчитаны на Linux с ROS 2 Humble и colcon. По умолчанию `mode=read_only` и `telemetry_source=mock`. Имитатор выдаёт 12 различимых значений суставов. Для уже доступного потока UDP можно выбрать декодер FreeDog.

[Как устроен драйвер и как он обрабатывает кадры](HOW-IT-WORKS.md)

## Пассивный приём FreeDog на dog_hat

Сверьте с организаторами ревизию SDK и источник, который подаёт `LowState` на головной Jetson. `GO1_RX_IP` и `GO1_RX_PORT` задают локальный адрес и порт приёма, а `GO1_TX_IP` задаёт адрес отправителя. Перед публикацией в VLAN проверьте часы хоста и используйте выделенный команде `ROS_DOMAIN_ID`. [Подключение и проверка времени](../../../Docs/GO1-SETUP.md#проверка-времени-и-телеметрии)

Адаптер использует Free-Dog Unitree Safety `v0.1.0-beta.3` (`e7cc5b99d1da85399a36a6f103a8ff40b10e9afa`). Для пассивного декодера достаточно Python-части SDK. Установите её в Python-среду узла с Python 3.10 или новее. [Релиз Beta 3](https://github.com/Urika000/free-dog-unitree-safety/releases/tag/v0.1.0-beta.3)

```bash
python3 -m pip install 'free-dog-unitree-safety @ git+https://github.com/Urika000/free-dog-unitree-safety.git@e7cc5b99d1da85399a36a6f103a8ff40b10e9afa'
```

Для запуска на площадке используйте подтверждённую ревизию и переменные с выданными параметрами. После сборки и загрузки окружения ROS 2 выполните на `dog_hat`.

```bash
export ROS_LOCALHOST_ONLY=0
ros2 run go1_driver go1_driver --ros-args \
  -p telemetry_source:=freedog_udp \
  -p "freedog_bind_ip:=${GO1_RX_IP}" \
  -p "freedog_port:=${GO1_RX_PORT}" \
  -p "freedog_peer_ip:=${GO1_TX_IP}"
```

Узел ожидает уже доступный поток и выполняет только приём UDP. Декодер SDK проверяет размер, заголовок, CRC и числовые поля. Он принимает кадр на 807 байт и вариант на 820 байт с подтверждённым хвостом MCU. На первом слоте нужно подтвердить, откуда поступает пассивный поток на назначенном Go1, и сверить порядок суставов, знаки и оси IMU. [Отчёт релиза](https://github.com/Urika000/free-dog-unitree-safety/blob/v0.1.0-beta.3/docs/release-report-ru.md)

## Проверка с ROS 2 Humble

Пока узел работает, откройте второй терминал в корне репозитория и прочитайте оба топика.

```bash
source /opt/ros/humble/setup.bash
source onsite/install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=56
ros2 topic echo /joint_states --once --qos-reliability best_effort --qos-depth 1
ros2 topic echo /imu/data --once --qos-reliability best_effort --qos-depth 1
ros2 topic hz /joint_states
```

Повторите замер частоты для `/imu/data`. Цель для каждого топика — 50 Гц. Два отдельных вызова `echo` могут получить сообщения разных кадров. Совпадение меток проверяет интеграционный тест, который одновременно подписывается на оба топика.

Для автоматической проверки завершите ручной запуск драйвера. Запустите тесты из каталога `onsite` в той же среде ROS 2.

```bash
colcon test --packages-select go1_driver --python-testing pytest --event-handlers console_direct+
colcon test-result --verbose
```

Интеграционный тест проверяет общие и возрастающие метки пары, все 12 имён и значений, заполнение IMU и отсутствие команд приводам в имитаторе. Повтор принятого кадра оставляет прежнюю метку. При пропуске кадра и при получении кадра вне очереди новые сообщения не публикуются.

## Проверка на Windows

Из каталога пакета можно проверить обработку кадров отдельно от ROS 2.

```text
python -m unittest discover -s test -v
```

На стенде ROS 2 Humble с Cyclone DDS подписчик получил 149 пар за три секунды при частоте около 50 Гц на обоих топиках. Тесты FreeDog Beta 3 покрывают оба размера `LowState`, неверный CRC и переполнение счётчика. В отдельном запуске синтетические UDP-датаграммы по 820 байт дошли до подписчика ROS 2 на `127.0.0.1`. Он получил четыре пары с общими метками и проверил все 12 суставов и IMU. Тестовый отправитель получил ноль ответных UDP-датаграмм.

## Стендовые режимы управления

Режимы `highlevel` и `lowlevel` доступны с `telemetry_source=mock`. Имитатор сохраняет последнюю команду, количество принятых команд и причину остановки для тестов. При `telemetry_source=freedog_udp` действует режим `read_only`. Для `highlevel` транспорт `freedog_loopback` использует сериализатор Beta 3 и фиксированный адрес назначения `127.0.0.1`.

После сборки и загрузки окружения ROS 2 выберите один режим в локальном домене стенда.

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=56
ros2 run go1_driver go1_driver --ros-args -p mode:=highlevel
# Или запуск вместо highlevel
ros2 run go1_driver go1_driver --ros-args -p mode:=lowlevel -p kp:=3.0 -p kd:=0.25
```

Для `/cmd_vel` используется `Twist` с `RELIABLE`. Режим `lowlevel` дополнительно принимает `JointTrajectory` на `/go1/joint_targets` с `BEST_EFFORT`. Оба подписчика используют `KEEP_LAST`, глубину 1 и `VOLATILE`. Цель содержит одну точку, 12 положений в порядке `FR, FL, RR, RL` и метку её вычисления. Параметры имитатора `kp` и `kd` по умолчанию равны нулю.

Движение на стенде начинается после свежего нулевого `Twist` и следующей ненулевой команды. Для `lowlevel` дополнительно нужна цель, вычисленная после перехода к движению. Повторный нулевой `Twist` останавливает имитатор и позволяет снова начать движение. При пропаже скорости на 250 мс, телеметрии на 100 мс или целей на 100 мс в `lowlevel` происходит защитная остановка. После неё стенд принимает команды движения заново только при перезапуске узла.

Автоматическая проверка из раздела «Проверка с ROS 2 Humble» включает обе остановки и обработку ошибки при запросе остановки. Интеграционный тест продолжает публиковать скорость при обрыве целей, затем проверяет блокировку после возврата скорости и новой цели. [Команда проверки](#проверка-с-ros-2-humble) · [Тесты тайм-аутов](test/test_control.py) · [Интеграционный тест](test/test_control_ros.py)

### Пакеты FreeDog на локальном стенде

При установленном Beta 3 можно запустить `highlevel` с локальным слушателем UDP на порту 18082.

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=56
ros2 run go1_driver go1_driver --ros-args \
  -p mode:=highlevel -p bench_transport:=freedog_loopback -p bench_port:=18082
```

Автотест открывает слушатель сам и проверяет 129-байтный `HighCmd`, CRC и три компоненты скорости. Он получает нулевой пакет после нулевого `Twist` и один нулевой пакет при истечении тайм-аута `/cmd_vel`. После тайм-аута новых пакетов нет до перезапуска. Этот результат проверяет обмен на стенде. Физическая реакция привода проверяется отдельно на площадке. [Тест обмена](test/test_control_ros.py)

На Windows с ROS 2 Humble проверка использует Python-часть опубликованного wheel и ядро B.R.U.T. Для отдельного нативного теста нужен Linux-модуль `robot_interface` из SDK. [Проверка среды](#проверка-среды-dog_hat)

### Стыковка с B.R.U.T.

Для совместной проверки использованы `go1_gait` из ветки Марченко (`d36690388dce0a7e65f0ca1fc76d5afa7072fffd`) и веса `v6-last-two-8`. Тест передаёт сообщения суставов и IMU из ROS 2 в офлайн-ядро `go1_gait`. Вычисленные цели возвращаются через `/go1/joint_targets` в стендовый `lowlevel`. Проверено, что имитатор получает рассчитанные цели, а при их пропаже останавливается и сохраняет блокировку. [Совместный тест](test/test_gait_loopback.py) · [Каталог весов](../../../T3/MODELS.md#v6-last-two-8)

Для повтора нужны ROS 2 Humble, NumPy и указанный коммит `go1_gait`. Из корня репозитория выполните команды ниже. Архив помещает копию пакета в каталог сборки.

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=56
mkdir -p onsite/build/gait-bench-source
git archive d36690388dce0a7e65f0ca1fc76d5afa7072fffd onsite/src/go1_gait |
  tar -x -C onsite/build/gait-bench-source
PYTHONPATH="$PWD/onsite/src/go1_driver:$PWD/onsite/build/gait-bench-source/onsite/src/go1_gait:$PWD${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m unittest discover -s onsite/src/go1_driver/test -p test_gait_loopback.py -v
```

## Проверка среды dog_hat

Публичный тег `ros2-base-humble-jetson:v1.0.1` указывает на Linux ARM64 с digest `sha256:1f28b7098078f787e0351f3097a55c1bc9d1286feec7327c5901f0465ea6e354`. База собрана под Ubuntu 18.04 и L4T 32.7.1. [Исходники образа](https://raw.githubusercontent.com/cyberbanana777/ros2-base-docker-images/main/ros2-base-humble-jetson/Dockerfile)

Контрольные суммы обоих wheel Beta 3 совпали с `SHA256SUMS`. ELF расширения ARM64 для CPython 3.10 требует `GLIBC_2.32`, `GLIBCXX_3.4.29` и `CXXABI_1.3.13`. Штатная Ubuntu 18.04 поставляет `glibc 2.27`. Для нативного SDK потребуется сборка под ABI образа или согласованная среда с подходящей версией библиотек. Полный запуск в образе Jetson остаётся открытой проверкой. [Релиз Beta 3](https://github.com/Urika000/free-dog-unitree-safety/releases/tag/v0.1.0-beta.3) · [Пакет glibc для Ubuntu 18.04](https://ubuntu.com/security/notices/USN-6762-1)

В подготовленной Linux-среде после сборки и подключения ROS и workspace запустите проверку импортов из корня репозитория. Первая команда проверяет зависимости пассивного драйвера. Вторая дополнительно проверяет загрузку нативного SDK. Обе команды выполняются без ROS-узла и UDP.

```bash
python3 onsite/src/go1_driver/tools/check_environment.py
LD_BIND_NOW=1 python3 onsite/src/go1_driver/tools/check_environment.py --native-sdk
```

После успешной загрузки нативного модуля можно проверить порядок применения `PositionLimit`, вызова внешнего чекера и отказа при повторе телеметрии. Тест использует синтетический кадр, тестовый чекер и API `Go1Safety.build()`. Проверка геометрии зависит от получения согласованного чекера. [Описание SDK](https://github.com/Urika000/free-dog-unitree-safety/blob/v0.1.0-beta.3/docs/minimal-sdk-ru.md) · [Офлайн-тест SDK](test/test_native_sdk.py)

```bash
python3 -m unittest discover -s onsite/src/go1_driver/test -p test_native_sdk.py -v
```

## Пример пары из одного тестового кадра

Метка времени условная. Названия суставов в массивах идут в порядке `FR`, `FL`, `RR`, `RL`. В каждой лапе порядок `hip`, `thigh`, `calf`.

```yaml
/joint_states:
  header: {stamp: {sec: 100, nanosec: 20000000}, frame_id: ''}
  name: [FR_hip_joint, FR_thigh_joint, FR_calf_joint,
         FL_hip_joint, FL_thigh_joint, FL_calf_joint,
         RR_hip_joint, RR_thigh_joint, RR_calf_joint,
         RL_hip_joint, RL_thigh_joint, RL_calf_joint]
  position: [0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.07, 0.08, 0.09, 0.10, 0.11, 0.12]
  velocity: [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6, -0.7, -0.8, -0.9, -1.0, -1.1, -1.2]
  effort: []
/imu/data:
  header: {stamp: {sec: 100, nanosec: 20000000}, frame_id: imu_link}
  orientation: {x: 0.5, y: -0.5, z: 0.5, w: 0.5}
  angular_velocity: {x: 0.1, y: -0.2, z: 0.3}
  linear_acceleration: {x: 0.0, y: 0.0, z: 9.81}
```

## Ручное картирование

Исполняемый файл `manual_mapping` принимает `geometry_msgs/msg/Twist` на
`/cmd_vel` и передаёт команды штатной походке Go1 Pro через FreeDog Safety
Beta 3 (`ucl.highCmd`). Узел использует высокоуровневый Ethernet-интерфейс
UDP 8082. На головном Jetson нужны ROS 2 Humble, пакет `go1_driver` и
установленный SDK организаторов. Лидар и одометрия запускаются отдельно.
[Пример организаторов](https://github.com/Urika000/free-dog-unitree-safety/blob/v0.1.0-beta.3/examples/high_walk.py)

Для выделенного слота подтвердите у организаторов адрес контроллера штатной
походки, IP интерфейса Jetson и локальный порт ответов (по умолчанию 8090).
Порт 8007 из записи LowState обслуживает другой протокол. До включения
держите Go1 в устойчивой штатной стойке, отключите другие источники команд,
оставьте оператора у физического аварийного останова. В командном ROS-домене
должен работать один издатель Twist с удерживаемой кнопкой разрешения и
периодической отправкой команд (например, 20 Гц).

После разрешения на физическую проверку и сборки пакета из этой ветки:

```bash
ros2 run go1_driver manual_mapping --ros-args -p enable_motion:=true \
  -p "local_ip:=${GO1_LOCAL_IP:?}" -p "peer_ip:=${GO1_HIGH_IP:?}"
```

Начните с потока нулевых Twist. Узел отправляет нейтральный запрос, ждёт
HighState в режиме FORCE_STAND, затем поддерживает стойку 3 с. После
`Ready for manual mapping` оператор задаёт скорость. Пределы первой проверки
составляют 0,2 м/с по модулю в плоскости корпуса и 0,3 рад/с по углу рыскания.
Оси ROS: X вперёд, Y влево, положительный поворот влево. Знаки и торможение
предстоит подтвердить на площадке. Нулевой Twist инициирует остановку.
Превышение предела, потеря Twist на 250 мс, HighState или цикла на 100 мс
после начала обмена завершают сеанс. После устранения причины нужен новый запуск.
Обратная связь проверяется по адресу и порту отправителя, длине кадра, заголовку
и режиму. Время определяется по приёму на хосте. Контроллер должен присылать
HighState со своего порта 8082. При потере связи доставка стоп-команды не гарантируется.
