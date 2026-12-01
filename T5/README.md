# T5. Автономная навигация и ArUco

`/entrypoint.sh T5` запускает лидарно-инерциальную одометрию T4, SLAM Toolbox, Nav2 и OpenCV ArUco. Nav2 принимает цель в `map` через `/navigate_to_pose` и управляет Go1 через `/cmd_vel`. Распознавание работает параллельно и публикует текущие ID в `/aruco/detections`.

Подготовьте `PART_IMAGE`, `SIM_ROOT` и `SIM_IMAGE` по [корневой инструкции](../README.md#сборка-и-проверка). В режиме Course работают Gazebo Classic, CHAMP, lockstep и пять камер.

```bash
python3 "$SIM_ROOT/run_local.py" --task T5 --course-width 1.0 --headless --logs \
  --participant-image "$PART_IMAGE" --sim-image "$SIM_IMAGE"
```

Для измерения результата через action используйте [отдельный прогон](evaluate.md) с `auto_goal:=false`. Он записывает фактическое достижение цели, долю ID сцены и физические контакты. Измеритель работает в Simulator. [Решения и результаты проверок](REPORT.md) · [История экспериментов](EXPERIMENTS.md)

[Окно камеры с ArUco](aruco_preview.md) показывает контуры и ID в текущем кадре любой из пяти камер.
