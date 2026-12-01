# Архитектура Robohack

Один образ Participant поддерживает `ping`, `T3`, `T4` и `T5`. Он работает на CPU в `linux/amd64`, Ubuntu 22.04, ROS 2 Humble и Eclipse Cyclone DDS, UID/GID `10001:10001`. На испытании Simulator/Judge запускается в отдельном контейнере и передаёт Participant публичные данные ROS 2. Сборка включает зависимости и веса; `ping` проверяется без сети, а режимам испытаний нужна локальная связь с Simulator. [Dockerfile](Dockerfile) · [Точка входа](entrypoint.sh) · [Контракт](Docs/HACKATHON.md)

| Режим | Кто задаёт движение | Среда | Что запускает Participant |
| --- | --- | --- | --- |
| `ping` | — | Без сети | Одна строка JSON с режимами, признаком обучения и скоростью T3 |
| `T3` | Judge задаёт скорость | MuJoCo Lowlevel | NumPy-инференс B.R.U.T. и проверка команд суставов из T2 |
| `T4` | Judge управляет роботом | Gazebo Highlevel, CHAMP, lockstep | Лидарно-инерциальная одометрия |
| `T5` | Nav2 ведёт робота к цели Judge | Gazebo Course, CHAMP, lockstep | Одометрия T4, SLAM Toolbox, Nav2, проверка команд и ArUco |

[T1](T1/README.md) описывает допуск общего образа. [T2](T2/README.md) содержит Safety Block и автономную проверку T2. [T3](T3/README.md) содержит код ходьбы, веса и [пайплайн обучения](T3/training/README.md). [T4](T4/README.md) и [T5](T5/README.md) содержат код и замеры своих режимов. Точка входа и Dockerfile общего образа находятся в корне.

## T3 · управление суставами

```mermaid
flowchart LR
    J[Judge] -->|/cmd_vel| P[t3_policy]
    M[MuJoCo] -->|/lowstate и /clock| P
    P -->|/lowcmd_bare| S[Safety Block]
    M -->|/clock| S
    S -->|/lowcmd| M
```

[Participant](T3/participant.py) читает `Twist` и `LowState`, использует симуляционное время и публикует цели в порядке Unitree. [Контроллер](T3/controller.py) корректирует курс по кватерниону из `LowState`. [Политика](T3/policy.py) выдаёт цели для 12 суставов. [Safety Block](T2/safety_block.py) проверяет шаг, диапазон и самоколлизии перед публикацией `LowCmd`. Режим `T3` использует `B.R.U.T.npz` (модель `v6-last-two-8`) по умолчанию. [Запуск и веса](T3/README.md)

## T4 и T5 · одометрия, карта и управление

```mermaid
flowchart LR
    G[Gazebo] -->|/scan и /imu/data| O[Одометрия T4]
    O -->|/odom и TF odom → trunk| N[Nav2]
    O -->|TF odom → trunk| S[SLAM Toolbox]
    G -->|/scan| S
    S -->|/map и TF map → odom| N
    G -->|/scan| N
    J[Judge] -->|/navigate_to_pose| N
    N -->|Сглаженная команда| C[Контроль актуальности]
    G -->|/scan и /clock| C
    O -->|/odom| C
    C -->|/cmd_vel| G
    G -->|Пять RGB-потоков| A[ArUco]
    A -->|/aruco/detections| J
```

В режиме T4 работает блок одометрии. [Узел T4](T4/node.py) интерполирует ориентацию IMU к моменту скана и передаёт лучи [ядру](T4/core.py) для сопоставления с опорным сканом. Подписки `/scan` и `/imu/data` используют QoS датчиков. Узел публикует согласованные `Odometry` и TF `odom → trunk` с целевой частотой 50 Гц по симуляционному времени, пока оценки свежие.

В режиме T5 [launch-файл](T5/t5.launch.py) запускает ту же одометрию, SLAM Toolbox, Nav2 и узел ArUco. SmacPlanner2D строит маршрут, DWB выбирает локальную команду, сглаживатель подаёт её в `/t5/cmd_vel_unchecked`. [Контроль актуальности](T5/cmd_vel_guard.py) передаёт `Twist` в `/cmd_vel` или остановку при паузе `/clock`, устаревании датчиков либо отсутствии свежей команды. [Детектор ArUco](T5/aruco_node.py) читает пять RGB-топиков с надёжной доставкой и очередью глубины 1, публикует текущие ID в `std_msgs/String`. [Параметры Nav2](T5/nav2_params.yaml) · [Параметры SLAM](T5/slam_params.yaml)

## Локальные проверки

Публичный Simulator закреплён на ревизии `3473f086fd8a111592b4b9d822500c79f20c811a`. Локальные наблюдатели используют ground truth для метрик и работают отдельно от Participant. В образе есть только [файлы из контекста сборки](.dockerignore), необходимые алгоритмам и зависимостям. [Измерение T3](T3/README.md#публичный-симулятор) · [Измерение T4](T4/README.md) · [Измерение T5](T5/evaluate.md) · [Сборка и отправка](README.md#сборка-и-проверка)
