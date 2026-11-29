# T3. Модели и правила именования

**Основная модель** — `v0-ppo-control-200`. Это политика Walk These Ways после 200 обновлений PPO в контрольной ветке. В публичном MuJoCo с Safety Block она прошла 10/10 эпизодов при команде 0,6 м/с. Медианное время составило 8,27 с, медианный пиковый снос — 0,16 м. У стока в той же серии были 10/10, 8,49 с и 1,44 м. [Результаты](EXPERIMENTS.md#результат-29-ноября)

**Конфигурация на 0,6 м/с.** Образ `go1-participant:v0-ppo-control-200-fast-straight` использует те же веса с IMU `2.4`, разгоном 0,65 с, внутренней продольной прибавкой 0,24 м/с и внутренней боковой поправкой +0,06 м/с. В свежей серии он дал 10/10, медиану 5,975 с, пиковый снос 0,058 м по медиане и 0,094 м в худшем проходе. Эталон на тех же весах дал 7,822 с, 0,071 и 0,137 м. [Подтверждающая серия](EXPERIMENT_LOG.md#10-время-до-3-м-при-сохранении-прямолинейности--29-ноября) · [Рецепт сборки](../output/t3-training/model-catalog/releases/v0-ppo-control-200-fast-straight/build.sh)

Веса, исходные прогоны, метрики и материалы собраны в [локальном каталоге](../output/t3-training/model-catalog/README.md) — каталог `output/t3-training/` игнорируется Git, ссылки на него работают только в рабочей копии или после переноса архивов. В `manifest.json` есть соответствие новых имён старым папкам. Для сборки Participant из PPO-прогона передавай путь к нему из каталога в `T3/build_trained.sh`. Внутри прогона и контейнера используется ожидаемое кодом имя `walk_these_ways.npz`.

## Правило

- Идентификатор весов — `v<поколение>-<фишка>[-<итерация>]`, строчные латинские буквы, цифры и дефисы. Например, `v0-ppo-control-200`. Число итераций в конце — выбранный чекпойнт относительно старта этого прогона. Суммарные обновления по цепочке указываем в метаданных.
- `v0` объединяет сток и первую серию поиска рабочей политики. Следующее поколение начинается при переходе к новой схеме дообучения. Параметры, seed и дату фиксируем в записи прогона и сохраняем его исходный идентификатор.
- Для каждой политики сохраняем именованный `.npz`, родителя, исходный прогон и итерацию выбранного чекпойнта, конфигурацию, контрольные суммы и статус проверки MuJoCo. Один и тот же ID используют каталог, отчёты и имя переносимого файла.
- Если два прогона экспортировали одинаковые тензоры политики, оба указывают на один ID. Отдельный gain IMU, скорость или другой параметр запуска оформляем как конфигурацию с указанием ID весов.
- Промежуточный чекпойнт хранится в исходном прогоне. Если нужно сравнивать его отдельно, регистрируем экспорт с его итерацией и статусом проверки. Для сравнения с основной моделью фиксируем команду скорости, Safety Block, настройки IMU и набор эпизодов.

## `v1-speed-pilot-100`

- **Исходный прогон.** `speed-pilot-5TOL2wzY/run-20261129T115321Z-bI3gZz` на RTX 3060. 100 обновлений PPO, 1024 среды, seed 43, продольные команды 0,4–0,6 м/с. [Архив прогона](../output/t3-training/model-catalog/source-archives/speed-pilot-5TOL2wzY.tar.gz) · [Конфигурация](../output/t3-training/model-catalog/runs/speed-pilot-5TOL2wzY/run-20261129T115321Z-bI3gZz/experiment.txt)
- **Стартовые веса.** `v0-ppo-control-200`, `ac_weights_000200.pt`. [SHA-256 исходных весов](../output/t3-training/model-catalog/runs/speed-pilot-5TOL2wzY/run-20261129T115321Z-bI3gZz/initial-checkpoint.sha256)
- **Чекпойнт.** `ac_weights_last.pt` после 100-го обновления, побайтно совпадает с `ac_weights_000099.pt` при нумерации с нуля. [Именованный экспорт](../output/t3-training/model-catalog/weights/v1-speed-pilot-100.npz) · [Контрольные суммы](../output/t3-training/model-catalog/runs/speed-pilot-5TOL2wzY/run-20261129T115321Z-bI3gZz/trained-checkpoints.sha256)
- **Оценка.** Публичный ROS/MuJoCo с IMU `2.4`, 10/10 при команде 0,6 м/с. Кандидат не прошёл отбор по скорости и пиковому сносу. Рабочая модель — `v0-ppo-control-200`. [Журнал сравнения](EXPERIMENT_LOG.md#7-пилот-на-удержание-скорости--29-ноября) · [Исходные трассы](../output/t3-training/model-catalog/evaluations/speed-pilot-5TOL2wzY/)

## `v2-mujoco-residual-4`

- **Исходный прогон.** `mujoco-residual-pilot-2026-11-29` в MuJoCo 3.3.7 на Mac. Четыре поколения по восемь проб, seed `20261129`. [Конфигурация и метрики подбора](../output/t3-training/model-catalog/runs/mujoco-residual-pilot-2026-11-29/training.json)
- **Стартовые веса.** [`v0-ppo-control-200.npz`](../output/t3-training/model-catalog/weights/v0-ppo-control-200.npz). Подбор меняет только строки `thigh` и `calf` выходного слоя и соответствующие смещения.
- **Чекпойнт.** `walk_these_ways.npz`, проба 31 четвёртого поколения. [Именованный экспорт](../output/t3-training/model-catalog/weights/v2-mujoco-residual-4.npz)
- **Оценка.** Нативный MuJoCo с IMU `2.4`, 5/5 на 0,6 м/с с возмущениями. Публичный ROS/MuJoCo с тем же усилением, 3/3 на 0,6 м/с. Ошибка скорости снизилась на 0,021 и 0,018 м/с соответственно, пиковый снос вырос на обоих стендах. Рабочей остаётся `v0-ppo-control-200`. [Журнал эксперимента](EXPERIMENT_LOG.md#8-подбор-суставных-поправок-в-mujoco--29-ноября) · [Нативные метрики](../output/t3-training/model-catalog/evaluations/mujoco-residual-pilot-2026-11-29/native-summary.json) · [Публичные метрики](../output/t3-training/model-catalog/evaluations/mujoco-residual-pilot-2026-11-29/public-summary.json)

## `v3-mujoco-command-5`

- **Исходный прогон.** `mujoco-command-pilot-2026-11-29` в MuJoCo 3.3.7. Пять поколений по восемь вариантов, seed `20261129`, режим `--fit command`. [Конфигурация и метрики](../output/t3-training/model-catalog/runs/mujoco-command-pilot-2026-11-29/training.json)
- **Стартовые веса.** [`v0-ppo-control-200.npz`](../output/t3-training/model-catalog/weights/v0-ppo-control-200.npz). Продольная и угловая поправки входят в первые слои адаптации и основной сети.
- **Чекпойнт.** `walk_these_ways.npz`, проба 40 пятого поколения. [Именованный экспорт](../output/t3-training/model-catalog/weights/v3-mujoco-command-5.npz)
- **Оценка.** В публичном ROS/MuJoCo прошёл по 3/3 на 0,4 и 0,6 м/с. На 0,6 м/с ошибка скорости снизилась с 0,216 до 0,090 м/с, худший пиковый снос вырос до 1,095 м. Кандидат сохранён для следующих экспериментов. [Журнал сравнения](EXPERIMENT_LOG.md#9-калибровка-входной-скорости-в-mujoco--29-ноября) · [Результаты](../output/t3-training/model-catalog/evaluations/mujoco-command-pilot-2026-11-29/public-summary.json)

## Веса серии на время до 3 м

Все три экспорта стартовали от [`v0-ppo-control-200.npz`](../output/t3-training/model-catalog/weights/v0-ppo-control-200.npz). Настройки разгона и боковой поправки на тех же весах учитываются как конфигурации контроллера.

| Модель | Источник и чекпойнт | Оценка |
| --- | --- | --- |
| [`v4-mujoco-pitch-swing`](../output/t3-training/model-catalog/weights/v4-mujoco-pitch-swing.npz) | Подбор походки, удвоенная команда, высота переноса 0,03 м, тангаж 0,12 рад. [Параметры экспорта](../output/t3-training/model-catalog/evaluations/time-sprint-2026-11-29/pitch-swing-checkpoint.json) | Нативный MuJoCo 30/30. Публичный ROS/MuJoCo 1/3, два падения на прогреве. |
| [`v4-mujoco-time-8`](../output/t3-training/model-catalog/weights/v4-mujoco-time-8.npz) | Нативный подбор по времени и сносу, проба 64 восьмого поколения. [Журнал](../output/t3-training/model-catalog/evaluations/time-sprint-2026-11-29/fit/training.json) | В публичном отборе с разгоном 3/3, медиана 7,154 с. Пиковый снос вырос. |
| [`v4-mujoco-cadence-9`](../output/t3-training/model-catalog/weights/v4-mujoco-cadence-9.npz) | Нативный подбор с переменными интервалами управления, проба 65 девятого поколения. [Журнал](../output/t3-training/model-catalog/evaluations/time-sprint-2026-11-29/fit-cadence/training.json) | Подборочные 6/6, медиана 5,513 с. Статус — нативный кандидат. |

## Чекпойнты pilot v2 с PPO LR `2.5e-5`

Все четыре политики стартовали от `v0-ppo-control-200` (`ac_weights_000200.pt`) и прошли проверку KL на указанной итерации. Получили 3/3 на 0,6 м/с в нативном MuJoCo с IMU `2.4` и нулевыми boost, ramp и bias. Все четыре уступили `v0` по времени и RMSE скорости на 0,6 м/с. [Архив исходных прогонов](../output/t3-training/model-catalog/source-archives/pilot-v2-20261129T185101Z.zip) · [Результаты сравнения](EXPERIMENT_LOG.md#12-pilot-v2-с-меньшим-шагом-ppo--29-ноября)

| Политика | Каталог прогона внутри архива | Чекпойнт | Статус |
| --- | --- | --- | --- |
| [`v5-ppo-course-seed42-2`](../output/t3-training/model-catalog/weights/v5-ppo-course-seed42-2.npz) | `seed42/run-20261129T185105Z-9gRbRj` | `ac_weights_000002.pt` | Нативная проверка пройдена, кандидат отклонён. |
| [`v5-ppo-course-seed42-4`](../output/t3-training/model-catalog/weights/v5-ppo-course-seed42-4.npz) | `seed42/run-20261129T185105Z-9gRbRj` | `ac_weights_000004.pt`, штатный экспорт после KL-стопа | Нативная проверка пройдена, кандидат отклонён. |
| [`v5-ppo-course-seed43-2`](../output/t3-training/model-catalog/weights/v5-ppo-course-seed43-2.npz) | `seed43/run-20261129T185403Z-qxLKry` | `ac_weights_000002.pt` | Нативная проверка пройдена, кандидат отклонён. |
| [`v5-ppo-course-seed43-4`](../output/t3-training/model-catalog/weights/v5-ppo-course-seed43-4.npz) | `seed43/run-20261129T185403Z-qxLKry` | `ac_weights_000004.pt`, штатный экспорт после KL-стопа | Нативная проверка пройдена, кандидат отклонён. |
