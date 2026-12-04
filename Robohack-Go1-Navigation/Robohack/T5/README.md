# T5. Автономная навигация и ArUco

`/entrypoint.sh T5` запускает лидарно-инерциальную одометрию T4, SLAM Toolbox, Nav2 и OpenCV ArUco. Nav2 принимает цель в `map` через `/navigate_to_pose` и управляет Go1 через `/cmd_vel`. Распознавание работает параллельно и публикует текущие ID в `/aruco/detections`.

## Быстрый вход

- **Вход** — цель в `map` через action `/navigate_to_pose`, время симуляции из `/clock`, `/scan`, `/imu/data` и RGB-потоки пяти камер (`/camera/image_raw`, `/camera_chin/image_raw`, `/camera_left/image_raw`, `/camera_right/image_raw`, `/camera_rearDown/image_raw`). Узел контроля читает исходные команды из `/cmd_vel_nav`, сглаженные из `/t5/cmd_vel_unchecked` и проверяет свежесть коррекции по `/t4/last_correction`.
- **Выход** — команды для CHAMP в `/cmd_vel`, ID текущих обнаружений в `/aruco/detections`, одометрия в `/odom`, карта в `/map` и преобразования `map → odom → trunk` в `/tf`.
- **Где читать** — запуск узлов связывает одометрию T4, SLAM, Nav2, контроль команд и распознавание. [Запуск узлов](t5.launch.py) · [Параметры Nav2](nav2_params.yaml) · [Контроль команд](cmd_vel_guard.py) · [Распознавание](aruco_node.py) · [Схема узлов](REPORT.md#архитектура) · [Оценочный прогон](evaluate.md#запуск)
- **Первая проверка** — из корня репозитория запустите `python3 -m unittest T5.test_evaluate -v`. Достаточно стандартной библиотеки Python 3. Ожидается `OK` после 12 тестов расчёта финиша, доли меток и контактов без ROS и симулятора.

Подготовьте `PART_IMAGE`, `SIM_ROOT` и `SIM_IMAGE` по [корневой инструкции](../README.md#сборка-и-проверка). В режиме Course работают Gazebo Classic, CHAMP, lockstep и пять камер.

```bash
python3 "$SIM_ROOT/run_local.py" --task T5 --course-width 1.0 --headless --logs \
  --participant-image "$PART_IMAGE" --sim-image "$SIM_IMAGE"
```

Для измерения результата через action используйте [отдельный прогон](evaluate.md) с `auto_goal:=false`. Он записывает фактическое достижение цели, долю ID сцены и физические контакты. Измеритель работает в Simulator. [Решения и результаты проверок](REPORT.md) · [История экспериментов](EXPERIMENTS.md)

[Окно камеры с ArUco](aruco_preview.md) показывает контуры и ID в текущем кадре любой из пяти камер.
