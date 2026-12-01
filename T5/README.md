# T5. Автономная навигация и ArUco

`/entrypoint.sh T5` запускает лидарно-инерциальную одометрию T4, SLAM Toolbox, Nav2 и OpenCV ArUco. Nav2 принимает цель в `map` через `/navigate_to_pose` и управляет Go1 через `/cmd_vel`. Распознавание работает параллельно и публикует текущие ID в `/aruco/detections`.

Соберите образ `go1-participant:t5` по [инструкции в корне](../README.md#сборка-и-проверка). Подготовьте [публичный симулятор закреплённой версии](../T3/README.md#публичный-симулятор) с Gazebo Classic Course, CHAMP, lockstep и пятью камерами. Запустите команду из каталога симулятора.

```bash
python3 run_local.py --task T5 --course-width 1.0 --gui --logs \
  --participant-image go1-participant:t5 \
  --sim-image registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0
```

Для измерения результата через action используйте [отдельный прогон](evaluate.md) с `auto_goal:=false`. Он записывает фактическое достижение цели, долю ID сцены и физические контакты. Измеритель работает в Simulator. [Решения и результаты проверок](REPORT.md) · [История экспериментов](CONTINUE.md)

[Окно камеры с ArUco](aruco_preview.md) показывает контуры и ID в текущем кадре любой из пяти камер.
