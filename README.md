# Robohack · Unitree Go1

На очном этапе команда демонстрирует походку на физическом Go1 (40 баллов) и автономную навигацию с Nav2 и ArUco (60 баллов). В репозитории есть симуляционная реализация походки B.R.U.T., одометрии и навигации. Первый шаг на площадке — войти с ноутбука в VLAN команды, проверить время на головном Jetson `dog_hat` и получить от него данные суставов и IMU через FreeDog. За боковые камеры отвечают две одинаковые платы Jetson Orin Nano. [Первое подключение, адреса сервисов и Docker-образы](Docs/GO1-SETUP.md)

- [Требования очного этапа](Docs/ONSITE.md) — задания, баллы, правила попыток и состав сдачи.
- [План на пятерых](Docs/TEAM-START.md#задачи-на-пятерых) — задачи по именам, что подготовить до выезда и что каждому показать на роботе.
- [Структура очного решения](architecture.md#структура-очного-решения) — куда добавлять драйвер, походку, навигацию и камеры, кто собирает образы и какие части T2–T5 можно использовать повторно.
- [ROS 2 на головном Jetson](Docs/GO1-ROS-INTERFACE.md) — контракт `go1_driver` и `go1_gait` для `/joint_states`, `/imu/data`, `/cmd_vel` и `/go1/joint_targets`.
- [`go1_gait` в ROS 2](onsite/src/go1_gait/README.md#запуск-в-ros-2) — запуск узла B.R.U.T. на головном модуле и [офлайн-прогон в файл](onsite/src/go1_gait/README.md#офлайн-запуск).
- [Первый запуск и стыковка Go1](Docs/GO1-INTEGRATION.md) — проверка связи, телеметрии и остановки.

## Головной Jetson · драйвер Go1

### Первый запуск с Docker

[Dockerfile головного Jetson](onsite/deploy/Dockerfile.jetson) собирает `go1_driver` для пассивного приёма телеметрии. Декодер ставится из релизного wheel FreeDog Beta 3 для Linux ARM64 и Python 3.10. База для этого запуска — ARM64 ROS 2 Humble на Ubuntu 22.04 из каталога площадки. [Образы площадки](Docs/GO1-SETUP.md#какие-docker-образы-брать)

На компьютере сборки из корня репозитория подставьте имя выданного проекта Harbor и тег версии. Последний аргумент команды указывает папку с исходниками драйвера.

```bash
export IMAGE='registry.lab.home.arpa/ИМЯ_ПРОЕКТА/go1-head:static-v1'
docker buildx build --platform linux/arm64 --load \
  -f onsite/deploy/Dockerfile.jetson -t "$IMAGE" onsite/src/go1_driver
```

Если базовый образ доступен через локальный Harbor, в команду сборки можно добавить `--build-arg ROS_BASE=registry.lab.home.arpa/base_images/ros2-base-humble-arm64:v1.0.1`. Опубликуйте собранный образ из сети с доступом к Harbor.

```bash
docker login registry.lab.home.arpa
docker push "$IMAGE"
```

На `dog_hat` задайте то же значение `IMAGE` и скачайте образ.

```bash
docker pull "$IMAGE"
```

Задайте командный `ROS_DOMAIN_ID`, локальный `GO1_RX_IP`, порт приёма `GO1_RX_PORT` и IP отправителя `GO1_TX_IP`. Запустите контейнер с сетью Jetson, чтобы драйвер мог принимать входящий `LowState`.

```bash
docker run --rm -it --network host \
  -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:?задайте домен команды}" -e ROS_LOCALHOST_ONLY=0 \
  "$IMAGE" ros2 run go1_driver go1_driver --ros-args \
  -p mode:=read_only -p telemetry_source:=freedog_udp -p use_sim_time:=false \
  -p "freedog_bind_ip:=${GO1_RX_IP:?задайте IP приёма}" \
  -p "freedog_port:=${GO1_RX_PORT:?задайте порт приёма}" \
  -p "freedog_peer_ip:=${GO1_TX_IP:?задайте IP отправителя}"
```

Узел публикует `/joint_states` и `/imu/data`. Запишите оба топика с ноутбука в командном ROS-домене. [Проверка и запись телеметрии](Docs/GO1-INTEGRATION.md#2-принять-телеметрию)

### Стенд с ROS 2 Humble

Первую версию `go1_driver` можно запустить на стенде с ROS 2 Humble. Режим `read_only` выбран по умолчанию и публикует тестовые данные в `/joint_states` и `/imu/data` с целевой частотой 50 Гц. Соберите пакет и запустите узел из корня репозитория в Linux.

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=56
cd onsite
colcon build --packages-select go1_driver
source install/local_setup.bash
ros2 run go1_driver go1_driver
```

Этот запуск использует имитатор SDK. Источник `freedog_udp` принимает уже доступный поток телеметрии на `dog_hat`. Для первого запуска на площадке нужны подтверждённая ревизия FreeDog, адрес отправителя и параметры приёма UDP. [Параметры запуска, стендовая проверка и пример сообщений](onsite/src/go1_driver/README.md)

Для стендовой проверки управления выберите `mode=highlevel` или `mode=lowlevel` с источником `mock`. Первый режим читает `/cmd_vel`, второй также читает `/go1/joint_targets`. По умолчанию действия выполняет имитатор SDK. Для `highlevel` доступна сериализация FreeDog с отправкой только на `127.0.0.1`. [Режимы и тесты остановки](onsite/src/go1_driver/README.md#стендовые-режимы-управления) · [Проверка среды Jetson](onsite/src/go1_driver/README.md#проверка-среды-dog_hat)

## Заочный этап и симулятор

Код команды работает в контейнере **Participant**. Отдельный **Simulator** моделирует Go1 и запускает испытание. Контейнеры обмениваются сообщениями через ROS 2.

| Испытание | Что делает код | С чего начать |
| --- | --- | --- |
| [T1 · Допуск](T1/README.md) | Сообщает судье, какие режимы поддерживает образ | [`entrypoint.sh`](entrypoint.sh) в режиме `ping` |
| [T2 · Защита суставов](T2/README.md) | Проверяет команды суставов перед исполнением | [`safety_block.py`](T2/safety_block.py) |
| [T3 · Ходьба](T3/README.md) | Превращает заданную скорость в движения суставов с помощью B.R.U.T. | [`participant.py`](T3/participant.py) |
| [T4 · Одометрия](T4/README.md) | Оценивает положение корпуса по лидару и IMU | [`node.py`](T4/node.py) |
| [T5 · Навигация](T5/README.md) | Строит карту, ведёт Go1 к цели и распознаёт метки ArUco | [`t5.launch.py`](T5/t5.launch.py) |

Общий образ из корня запускает `ping`, `T3`, `T4` и `T5`. T2 можно проверить в отдельном образе. Его Safety Block также работает внутри T3. [Регламент заочного этапа](Docs/HACKATHON.md) · [Архив заочного этапа](Docs/archive/remote-stage/)

## Сборка и проверка

Из корня репозитория соберите образ Participant для симулятора и запустите `ping`. Нужны запущенный Docker, Buildx и доступ к репозиториям пакетов при сборке. Команда берёт исходники из последнего коммита `main`. Для проверки другой ревизии задайте её в `COMMIT` и используйте соответствующий тег. Во время `ping` сеть отключена.

```bash
COMMIT=$(git rev-parse --verify main)
PART_IMAGE="go1-participant:main-$(git rev-parse --short=12 "$COMMIT")"
BUILD_ROOT=$(mktemp -d)
git worktree add --detach "$BUILD_ROOT" "$COMMIT"
docker buildx build \
  --platform linux/amd64 --provenance=false --load \
  --label "org.opencontainers.image.revision=$COMMIT" --tag "$PART_IMAGE" "$BUILD_ROOT"
git worktree remove "$BUILD_ROOT"
docker image inspect --format '{{.Os}}/{{.Architecture}} {{.Config.User}}' "$PART_IMAGE"
time docker run --rm --pull never --platform linux/amd64 --network none \
  --cap-drop ALL --security-opt no-new-privileges \
  --entrypoint /entrypoint.sh "$PART_IMAGE" ping
```

Ожидаются `linux/amd64 participant`, код завершения `0` и один JSON за 10 секунд или быстрее.

```json
{"protocol_version":"1.0","supported_tasks":["T3","T4","T5"],"self_trained_rl":true,"preferred_speed_mps":0.6}
```

### Публичный симулятор

После проверки `ping` подготовьте исходники и образ Simulator в том же терминале, чтобы сохранилось значение `PART_IMAGE`. Если запускаете в другом терминале, задайте в нём `PART_IMAGE`, `SIM_ROOT` и `SIM_IMAGE`.

```bash
SIM_REV=3473f086fd8a111592b4b9d822500c79f20c811a
SIM_ROOT="$PWD/output/simulator/go1-simulator-public-$SIM_REV"
SIM_IMAGE=registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0
if [ ! -f "$SIM_ROOT/run_local.py" ]; then
  mkdir -p "$SIM_ROOT"
  git init "$SIM_ROOT" &&
    git -C "$SIM_ROOT" fetch --depth 1 https://github.com/Urika000/go1-simulator-public.git "$SIM_REV" &&
    git -C "$SIM_ROOT" checkout --detach FETCH_HEAD
fi
docker pull --platform linux/amd64 "$SIM_IMAGE"
```

Выберите режим. Завершите текущий запуск перед переходом к следующему.

- [T3 · Один эпизод ходьбы](T3/README.md#публичный-симулятор)
- [T4 · Заезд по квадрату с замером одометрии](T4/README.md#публичный-заезд)
- [T5 · Запуск курса](T5/README.md) и [замер цели, меток и контактов](T5/evaluate.md)

## Публикация

Для очного этапа до зачёта фиксируем код и образы модулей в локальном Registry. После зачёта сдаём запись принятой навигационной попытки в локальный Nextcloud. [Состав сдачи очного этапа](Docs/ONSITE.md#сдача-решения)

Порядок отправки коммита и проверенного образа заочного этапа находится в [инструкции T1](T1/README.md#публикация).
