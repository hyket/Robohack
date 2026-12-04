# Unitree Go1 · T2

Самостоятельный образ Participant для задания T2. Среда внутри образа — Ubuntu 22.04, ROS 2 Humble и Cyclone DDS, платформа `linux/amd64`. Процесс запускается от пользователя `participant` с UID 10001.

## Быстрый вход

- **Вход** — команды для 12 суставов Go1 в `/lowcmd_bare` и время симуляции в `/clock`.
- **Выход** — проверенные команды в `/lowcmd`. Если команда опасна или поток команд пропал, блок удерживает последнюю безопасную цель.
- **Где читать** — правила проверки в [safety_block.py](safety_block.py), требования в [ТЗ T2](../Docs/HACKATHON.md#source-3), порядок работы в [практикуме по симулятору](../Docs/archive/remote-stage/TEAM-START.md).
- **Первая проверка** — из корня проекта с установленным NumPy запусти `python3 T2/safety_block.py --self-test`. При успехе скрипт печатает `Проверка без ROS 2` и число проверок полей и переходов. Замеры работы с симулятором собраны в [результатах ревью](../Docs/archive/remote-stage/REVIEW-T2-T5.md#результаты-проверок-на-момент-ревью).

## Обработка команд

Узел принимает `/lowcmd_bare` и публикует `/lowcmd` с номинальным периодом 10 мс по `/clock` при `use_sim_time=true`. Команда, пришедшая до `/clock`, получает время первой отметки симуляции. При паузе новых публикаций нет. При откате часов узел удерживает последнюю безопасную цель и сбрасывает результаты проверок и ожидающие команды предыдущего отсчёта времени. Через 0,4 с симуляционного времени без входа узел также переходит к удержанию.

NaN или Inf в любом из пяти управляющих полей любого из 20 слотов приводит к отклонению всего сообщения. Для каждого из 12 приводов обязателен `mode = 0x0A`. Выход за пределы суставов, шаг более 5° или запрещённая самоколлизия на переходе также приводят к отклонению. Проверка самоколлизии использует сетку с шагом до 0,05° и порог проникновения 1 мм.

Организаторы указали диапазоны управляющих параметров LowCmd: `dq ∈ [−20, 20]`, `kp ∈ [0, 1000]`, `kd ∈ [0, 100]`, `tau ∈ [−100, 100]`. Если конечное число выходит за один из этих диапазонов, узел сначала проверяет всю позу и переход. Для успешно проверенной цели он сохраняет заданный угол этого сустава и устанавливает `dq = tau = 0`, `kp = 40`, `kd = 2`. Остальные приводы получают свои проверенные параметры. ТЗ задаёт пределы углов и условия безопасного перехода.

При округлении самой границы угла или шага наружу узел выбирает ближайшее значение float32 внутри допустимого интервала. Геометрическая проверка и удержание используют эту исправленную цель.

## Сборка и локальная проверка

На Ubuntu с Docker, Buildx и Compose выполни команды из папки проекта.

```bash
export SIM_IMAGE=registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0
docker pull --platform linux/amd64 "$SIM_IMAGE"
bash t2_etap6.sh
```

Если репозиторий симулятора расположен в другом месте, передай путь:

```bash
bash t2_etap6.sh /путь/к/go1-simulator-public
```

Скрипт собирает локальный образ `go1-participant:t2`. Сборка использует интернет для получения образов и пакетов. В ходе проверки контейнер без сети выполняет `ping` и загружает модель Go1. Затем `run_local.py` поднимает два контейнера. Проверочный узел посылает цели в `/lowcmd_bare` и контролирует команды участника в `/lowcmd`. При успехе появляется `ЭТАП 6 ПРОЙДЕН`.

Отдельная сборка из этой же папки:

```bash
docker buildx build --platform linux/amd64 --load -t go1-participant:t2 .
```

Режимы входа в образ:

- `/entrypoint.sh ping` возвращает один JSON с заявленным T2.
- `/entrypoint.sh T2` запускает Safety Block на штатных ROS 2-топиках.

## Проверки при разработке

В каталоге `T2` активируй виртуальное окружение Python и выполни команды.

```bash
python -m pip install -r requirements-dev.txt
ruff check .
ruff format --check .

python -m pip install numpy 'mujoco==3.3.7'
python safety_block.py --self-test
python safety_block.py --collision-test
```

Эти две проверки запускаются на Mac и Linux без ROS 2. Проверки обмена по ROS 2 и частоты публикации запускает `t2_etap6.sh`.

Для сдачи общего образа используй [инструкцию в корне](../README.md#публикация).

## Происхождение и лицензии зависимостей

README устанавливается в оба образа по пути `/usr/local/share/doc/t2/README.md`.

### go1-simulator-public

Таблица проверяемых пар `t2_collision_pairs.csv` и `requirements.lock` взяты из go1-simulator-public, коммит `3473f086fd8a111592b4b9d822500c79f20c811a`. Файл `requirements.lock` в источнике называется `config/standalone-python.lock`.

```text
MIT License

Copyright (c) 2026 Hackathon Go1 contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

### unitree_go

Исходники `unitree_go` взяты из [unitree_ros2](https://github.com/unitreerobotics/unitree_ros2/tree/668d1ec5a05d1c38d3306bdca7d59f2ba3581a88/cyclonedds_ws/src/unitree/unitree_go).

```text
BSD 3-Clause License

Copyright (c) 2016-2024 HangZhou YuShu TECHNOLOGY CO.,LTD. ("Unitree Robotics")
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
```

### Модель Go1

Модель Go1 соответствует [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/0059d4335f8156206f63a35662313385f7ad6d74/unitree_go1). Её [лицензия](model/LICENSE) поставляется вместе с моделью.
