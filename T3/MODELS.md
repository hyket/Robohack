# T3. Модели и правила именования

**Чемпион на 1 декабря 2026** — **B.R.U.T.** (`v6-last-two-8`), дистиллят `v0-ppo-control-200` из пайплайна `T3/training` (fine-tune двух последних слоёв, Huber, 8 эпох). Конфигурация образа: IMU `2.4`, boost `0.10`, ramp `0.65`, bias `0`. В финальном confirm на трёх holdout-сценариях — 21 прогон без падений и safety-отклонений, meanRMSE 0,0307 м/с, время 3 м на 0,6 — 5,14–5,24 с, худший fixed-снос 0,453 м. Финалист `v6-ridge-1` (head refit последнего слоя) даёт чуть меньший meanRMSE 0,0275, но больший худший снос и боковые регрессии на 0,6. Прежний эталон `v0-ppo-control-200` остаётся страховкой-откатом со своей конфигурацией (boost 0,24 / bias 0,06). [Записи дистиллятов](#v6-ridge-1) · [Журнал confirm](EXPERIMENT_LOG.md#16-финальный-confirm-и-выбор-чемпиона--1-декабря)

**Базовая модель поколения v0** — `v0-ppo-control-200`. Это политика Walk These Ways после 200 обновлений PPO в контрольной ветке. В публичном MuJoCo с Safety Block она прошла 10/10 эпизодов при команде 0,6 м/с. Медианное время составило 8,27 с, медианный пиковый снос — 0,16 м. У стока в той же серии были 10/10, 8,49 с и 1,44 м. [Результаты](legacy/EXPERIMENTS.md#результат-29-ноября)

**Конфигурация на 0,6 м/с.** Образ `go1-participant:v0-ppo-control-200-fast-straight` использует те же веса с IMU `2.4`, разгоном 0,65 с, внутренней продольной прибавкой 0,24 м/с и внутренней боковой поправкой +0,06 м/с. В свежей серии он дал 10/10, медиану 5,975 с, пиковый снос 0,058 м по медиане и 0,094 м в худшем проходе. Эталон на тех же весах дал 7,822 с, 0,071 и 0,137 м. [Подтверждающая серия](EXPERIMENT_LOG.md#10-время-до-3-м-при-сохранении-прямолинейности--29-ноября) · [Рецепт сборки](../output/t3-training/model-catalog/releases/v0-ppo-control-200-fast-straight/build.sh)

Веса, исходные прогоны и метрики собраны в [локальном каталоге](../output/t3-training/model-catalog/README.md). Каталог `output/t3-training/` игнорируется Git, ссылки на него работают только в рабочей копии или после переноса архивов. В `manifest.json` есть соответствие новых имён старым папкам. Для сборки Participant из PPO-прогона передай путь к нему в `T3/build_trained.sh` из ревизии `32f34a2` по [архивной инструкции](legacy/README.md#сборка-образов-ppo). Внутри прогона и контейнера используется имя `walk_these_ways.npz`.

## Правило

- Идентификатор весов — `v<поколение>-<фишка>[-<итерация>]`, строчные латинские буквы, цифры и дефисы. Например, `v0-ppo-control-200`. Число итераций в конце — выбранный чекпойнт относительно старта этого прогона. Суммарные обновления по цепочке указываем в метаданных.
- `v0` объединяет сток и первую серию поиска рабочей политики. Следующее поколение начинается при переходе к новой схеме дообучения. Параметры, seed и дату фиксируем в записи прогона и сохраняем его исходный идентификатор.
- Для каждой политики сохраняем именованный `.npz`, родителя, исходный прогон и итерацию выбранного чекпойнта, конфигурацию, контрольные суммы и статус проверки MuJoCo. Один и тот же ID используют каталог, отчёты и имя переносимого файла.
- Если два прогона экспортировали одинаковые тензоры политики, оба указывают на один ID. Отдельный gain IMU, скорость или другой параметр запуска оформляем как конфигурацию с указанием ID весов.
- Тренер сверяет SHA-256 тензоров с сохранёнными ID исторического прогона и локальным реестром `output/t3-training/model-catalog/distillation.sqlite3`. Для новых весов он добавляет начало хеша к имени варианта перед номером чекпойнта. При переносе прогонов между рабочими копиями передавай тот же реестр через `--catalog`.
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

## `v6-ridge-1`

- **Происхождение.** Дистилляция из `v0-ppo-control-200` в пайплайне `T3/training`. Учитель — `v0` с боевым тюнингом контроллера (boost 0,24 м/с, ramp 0,65 с, bias +0,06 м/с), записавший ~9400 пар состояние→действие в нативном MuJoCo на скоростях 0,1–0,6 м/с. Ученик — ridge-регрессия последнего слоя `body_3` поверх замороженной сети `v0`: признаки — активации предпоследнего слоя, λ = 0,1, решение в закрытой форме за один проход, без градиентных эпох (head refit / linear probing). Модуль адаптации и все нижние слои побайтно совпадают с `v0`.
- **Исходный прогон.** Ночь 1 дистилляции `t3-night1-20261201T002630Z` на RTX 3060 владельца, коммит `f47af43`, `T3/training/run_night1.sh`. Вариант `ridge`. Датасет `demonstrations.npz`, SHA-256 `1994de29e86efa265579d3e78a9024dc3ace5c89476a23bd62935cdd4ef25644`. [Конфигурация и метрики обучения](training/results/t3-night1-20261201T002630Z/gpt/batch.json) · [Данные для точного повтора](training/results/t3-night1-20261201T002630Z/PROOF.md#происхождение-и-целостность)
- **Чекпойнт.** Именованный экспорт [checkpoints/v6-ridge-1.npz](checkpoints/v6-ridge-1.npz), в Git. SHA-256 `6787a6030e3f0feb0ddb13a7ce72b5bcead526cfce6ed559dd392cc78548b054`.
- **Конфигурация запуска.** `T3_HEADING_GAIN=2.4`, `T3_FORWARD_BOOST_MPS=0.06`, `T3_START_RAMP_S=0.65`, `T3_LATERAL_BIAS_MPS=0`. Boost подобран свипом после обнаружения двойной коррекции: боевые 0,24 поверх уже быстрых весов дают перехлёст (факт 0,715 м/с на команде 0,6).
- **Оценка.** Финальный confirm в нативном MuJoCo 3.3.7, 3 holdout-сценария × (6 команд + профиль), 21 прогон: падений 0, safety-отклонений 0. MeanRMSE 0,0275 м/с против 0,0607 у `v0`, время 3 м на 0,6 — 5,21–5,31 с, профильный снос ~0,10 м, худший fixed-снос 0,622 м. Боковые регрессии +2–5 см на команде 0,6 относительно `v0`. Статус — финалист, уступил чемпиону `v6-last-two-8` по худшему сносу и боковым регрессиям. [Журнал](EXPERIMENT_LOG.md#16-финальный-confirm-и-выбор-чемпиона--1-декабря) · [Сборка образа](build_final.sh) `bash T3/build_final.sh ridge`

<a id="v6-last-two-8"></a>

## `v6-last-two-8` — B.R.U.T.

- **Имя.** **B.R.U.T.** — рабочее имя чемпиона в доках и образе `t3:latest`. Файл для сборки называется `B.R.U.T.npz`. Идентификатор `v6-last-two-8` указан в `model_id` артефактов обучения и журналах для сверки SHA-256.
- **Происхождение.** Дистилляция из `v0-ppo-control-200` в пайплайне `T3/training`, тот же учитель и датасет, что у `v6-ridge-1`. Ученик — градиентный fine-tune двух последних слоёв основной сети (`body_2` + `body_3`) с Huber loss, 8 эпох. Остальные слои и модуль адаптации заморожены и совпадают с `v0`.
- **Исходный прогон.** Ночь 1 дистилляции `t3-night1-20261201T002630Z` на RTX 3060 владельца, коммит `f47af43`, вариант `last-two`. SHA-256 датасета `1994de29e86efa265579d3e78a9024dc3ace5c89476a23bd62935cdd4ef25644`. Конфигурация и метрики — в [batch.json прогона](training/results/t3-night1-20261201T002630Z/gpt/batch.json) (в Git, пакет подтверждения).
- **Чекпойнт.** Именованный экспорт [checkpoints/B.R.U.T.npz](checkpoints/B.R.U.T.npz), в Git. SHA-256 `52bbd083ff93672d11fd2bd9ed8d2fb9d9bd77041f738181203446d2648dee19`.
- **Конфигурация запуска (чемпион).** `T3_HEADING_GAIN=2.4`, `T3_FORWARD_BOOST_MPS=0.10`, `T3_START_RAMP_S=0.65`, `T3_LATERAL_BIAS_MPS=0`. Образ `t3:latest` пинит эти значения через ENV; дефолты в коде контроллера остаются `v0`-шными (0,24/0,65/0,06).
- **Оценка.** В отдельном `holdout-confirm` B.R.U.T. завершил 21 прогон без падений и отклонений Safety Block. MeanRMSE 0,0307 м/с, время 3 м на 0,6 м/с составило 5,14–5,24 с, профильный снос около 0,10 м. Худший снос по фиксированным командам составил 0,453 м, наименьший среди трёх проверенных политик. При 0,6 м/с на `confirm-low-friction` снос вырос с 10,02 до 15,18 мм относительно `v0`. На `confirm-short-stand` он снизился с 29,15 до 9,76 мм, на `confirm-high-friction` с 23,51 до 8,59 мм. При торможении с 0,6 до 0,2 м/с RMSE фазы выросла на 0,0055–0,0078 м/с. Статус — рабочая модель финального образа. В контрольной прямой при 0,6 м/с сток прошёл 3 м за 6,48 с, `v0` за 5,39 с, `v6-ridge-1` за 5,18 с, B.R.U.T. за 5,08 с. [Журнал](EXPERIMENT_LOG.md#16-финальный-confirm-и-выбор-чемпиона--1-декабря) · [Сводка](training/results/t3-night1-20261201T002630Z/holdout-confirm/summary.json) · [Сборка образа](build_final.sh)
- **Публичная проверка после ревью.** При 0,6 м/с на промежуточном образе с правками получен тайм-аут после 90,006 с зачётного времени и 1,121 м вдоль курса. Контрольный образ с кодом T2 и T3 из `origin/main 92e28e2` упал по тангажу после 2,468 с и 0,563 м. Оба результата относятся к одиночным эпизодам. В серии из образа коммита `2b2101f` при 0,6 м/с прошли 5 из 10 эпизодов. Эпизоды 01, 07–10 преодолели 3 м за 8,52–10,43 с. Эпизод 02 завершился падением по тангажу. Эпизоды 03–06 завершились тайм-аутом, пройдя 2,00–2,30 м. [Локальные трассы и идентификаторы образов](../output/t3-training/review-92e28e2/README.md)

## PPO с нуля для очного этапа · v7

Основной прогон с seed 42 на RTX 4090 выполнил 1 500 обновлений PPO на 4 096 средах. Актор, критик и модуль адаптации получили случайные начальные параметры (`init_weights=None`). [Конфигурация](../output/t3-training/onsite-scratch/full/run-20261204T180837Z-NYE1nP/training-config.json) · [SHA-256 чекпойнтов](../output/t3-training/onsite-scratch/full/run-20261204T180837Z-NYE1nP/checkpoints.sha256) · [Сводка MuJoCo](../output/t3-training/onsite-scratch/full/run-20261204T180837Z-NYE1nP/evaluations/combined/report.md)

[`v7-onsite-smoke-10`](../output/t3-training/onsite-scratch/smoke/run-20261204T180743Z-Bc8zdI/walk_these_ways.npz) экспортирован из `ac_weights_000010.pt` прогона `run-20261204T180743Z-Bc8zdI` со случайным стартом. Статус — проверка стека и экспорта. [Хеши](../output/t3-training/onsite-scratch/smoke/run-20261204T180743Z-Bc8zdI/trained-checkpoints.sha256)

| Политика | Чекпойнт | Статус MuJoCo |
| --- | --- | --- |
| [`v7-onsite-scratch-100`](../output/t3-training/onsite-scratch/full/run-20261204T180837Z-NYE1nP/screens/v7-onsite-scratch-100.npz) | `ac_weights_000100.pt` | Скрининг 0/5 |
| [`v7-onsite-scratch-200`](../output/t3-training/onsite-scratch/full/run-20261204T180837Z-NYE1nP/screens/v7-onsite-scratch-200.npz) | `ac_weights_000200.pt` | Скрининг 0/5 |
| [`v7-onsite-scratch-300`](../output/t3-training/onsite-scratch/full/run-20261204T180837Z-NYE1nP/screens/v7-onsite-scratch-300.npz) | `ac_weights_000300.pt` | Скрининг 1/5 |
| [`v7-onsite-scratch-500`](../output/t3-training/onsite-scratch/full/run-20261204T180837Z-NYE1nP/screens/v7-onsite-scratch-500.npz) | `ac_weights_000500.pt` | Скрининг 0/5 |
| [`v7-onsite-scratch-600`](../output/t3-training/onsite-scratch/full/run-20261204T180837Z-NYE1nP/screens/v7-onsite-scratch-600.npz) | `ac_weights_000600.pt` | Полная серия 35/220, падений 0 |
| [`v7-onsite-scratch-900`](../output/t3-training/onsite-scratch/full/run-20261204T180837Z-NYE1nP/screens/v7-onsite-scratch-900.npz) | `ac_weights_000900.pt` | Скрининг 0/5 |
| [`v7-onsite-scratch-1200`](../output/t3-training/onsite-scratch/full/run-20261204T180837Z-NYE1nP/screens/v7-onsite-scratch-1200.npz) | `ac_weights_001200.pt` | Полная серия 5/220, падений 4 |
| [`v7-onsite-scratch-1500`](../output/t3-training/onsite-scratch/full/run-20261204T180837Z-NYE1nP/screens/v7-onsite-scratch-1500.npz) | `ac_weights_001500.pt` | Полная серия 29/220, падений 0 |

Ни один из трёх чекпойнтов полной серии не прошёл критерии разворота и дуги. Чемпион и резерв для очного этапа не выбраны.
