# Технический стек Robohack

## Контейнер Participant

Контейнер поддерживает проверку допуска T1 и режимы T3 и T5. Команда `/entrypoint.sh ping`
возвращает JSON протокола `1.0` с `supported_tasks=["T3","T5"]`.

| Компонент | Текущая реализация |
| --- | --- |
| Образ | Docker/OCI, платформа `linux/amd64`, Ubuntu 22.04 LTS (Jammy) |
| Базовый образ | `ros:humble-ros-base-jammy`, закреплён по SHA-256 digest |
| Робототехнический фреймворк | ROS 2 Humble |
| Транспорт ROS 2 | Eclipse Cyclone DDS, пакет `ros-humble-rmw-cyclonedds-cpp`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` |
| Точка входа | Скрипт `/entrypoint.sh`, аргумент по умолчанию `ping`, режимы `T3` и `T5` |
| Политика T3 | B.R.U.T. (`v6-last-two-8`) на базе Walk These Ways, веса `.npz`, инференс на CPU в NumPy |
| Навигация T5 | Лидарно-инерциальная одометрия T4, SLAM Toolbox, Smac 2D и DWB в Nav2 |
| Распознавание T5 | OpenCV ArUco, словарь `DICT_4X4_50`, пять RGB-потоков |
| Пользователь | `participant`, UID/GID `10001:10001` |
| Сборка и проверка | Docker Buildx и запуск `ping` без сети |

Конфигурация образа и точки входа описана в исходниках. [Dockerfile](../Dockerfile) · [entrypoint.sh](../entrypoint.sh)

Команды сборки, проверки и публикации приведены в README. [Сборка и проверка](../README.md#сборка-и-проверка) · [Публикация](../README.md#публикация)

## Среды испытаний T2–T5

| Задание | Стек по требованиям организаторов |
| --- | --- |
| T2, T3 | MuJoCo Lowlevel |
| T4 | Gazebo Classic Highlevel, lockstep, фронтальная RGB-D камера |
| T5 | Gazebo Classic Course, lockstep, CHAMP, Nav2 и пять RGB-D камер |

Во время испытаний Participant работает на CPU, без доступа к интернету. Все зависимости,
конфигурации и модели для заявленных режимов должны входить в образ. [Требования хакатона](HACKATHON.md)
