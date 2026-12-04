# Стендовая телеметрия Go1

[Команды сборки и запуска](../../../README.md#головной-jetson--драйвер-go1) рассчитаны на Linux с ROS 2 Humble и colcon. При запуске параметр `mode` по умолчанию равен `read_only`. Источник данных — имитатор FreeDog с 12 различимыми значениями суставов. Для аппаратного адаптера нужна ревизия SDK с подтверждённым интерфейсом пассивного чтения. На площадке отдельно сверяются порядок, знаки, оси и единицы измерений.

[Как устроен драйвер и как он обрабатывает кадры](HOW-IT-WORKS.md)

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

На Windows с Python 3.12 пакет собрался через colcon. В ROS 2 Humble с Cyclone DDS прошли все пять тестов, включая проверку обоих топиков. При отдельном запуске узла и подписчика за три секунды подписчик получил 149 пар с одинаковыми метками ROS. Частота составила 50,03 Гц для `/joint_states` и 49,97 Гц для `/imu/data`. Тестовый SDK зарегистрировал ноль команд приводам. Запуск с `mode:=highlevel` завершился с кодом 2.

```text
Finished <<< go1_driver
Ran 5 tests
OK
/joint_states: 150 messages, 50.03 Hz
/imu/data: 149 messages, 49.97 Hz
Matched pairs: 149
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
