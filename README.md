# Unitree Go1 · Participant

Один контейнер для T3, T4 и T5 с проверкой допуска T1. В T3 Go1 идёт с политикой B.R.U.T., в T4 оценивает движение по лидару и IMU, в T5 строит карту, идёт к цели и распознаёт ArUco. [Веса B.R.U.T.](T3/checkpoints/B.R.U.T.npz) · [Архитектура](architecture.md) · [Регламент](Docs/HACKATHON.md) · [Учебник](Docs/GUIDE.md)

[T3 и веса](T3/README.md) · [T4 и измерение одометрии](T4_Robohack_complete/T4_Robohack/README.md) · [T5 и публичная трасса](T5/README.md) · [Отдельный образ T2](T2/t2_checked/README.md)

## Сборка и проверка

Выполните из корня репозитория. Временная рабочая копия берёт исходники из конкретного коммита `main`, поэтому локальные отчёты и результаты можно оставить в основном каталоге. При сборке нужны Docker Buildx и доступ к репозиториям пакетов. Во время `ping` сеть отключена.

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

Из корня репозитория подготовьте исходники и образ Simulator. Если закреплённая копия исходников уже есть, команда её использует.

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

Проверяйте режимы отдельными запусками. T3 фиксирует прохождение эпизода; стандартный запуск T4 поднимает узлы, а для движения и расчёта метрик запустите [испытатель T4](T4_Robohack_complete/T4_Robohack/README.md#публичный-заезд). Для полного измерения T5 с журналом контактов используйте [отдельный прогон](T5/evaluate.md).

```bash
python3 T3/demo.py series "$SIM_ROOT/run_local.py" \
  --sim-image "$SIM_IMAGE" --participant-image "$PART_IMAGE" \
  --speed 0.6 --count 10 --output "$(mktemp -d)/t3"
python3 "$SIM_ROOT/run_local.py" --task T4 --headless --logs \
  --sim-image "$SIM_IMAGE" --participant-image "$PART_IMAGE" --domain 151
# Остановите запуск T4 через Ctrl+C перед запуском T5.
python3 "$SIM_ROOT/run_local.py" --task T5 --headless --logs --course-width 1.0 \
  --sim-image "$SIM_IMAGE" --participant-image "$PART_IMAGE"
```

## Публикация

Сверьте коммит с меткой проверенного образа и отправьте `main` в GitHub.

```bash
test "$(git rev-parse main)" = "$COMMIT" &&
  test "$(docker image inspect --format '{{index .Config.Labels "org.opencontainers.image.revision"}}' "$PART_IMAGE")" = "$COMMIT" &&
  git push origin main
```

После успешной отправки коммита опубликуйте этот образ. Введите имя проекта, назначенное вашей команде в Harbor.

```bash
docker login registry.cookcloud.ru
printf 'Имя проекта в Harbor: '
read -r TEAM_NAME
IMAGE_REPO="registry.cookcloud.ru/${TEAM_NAME:?Укажите имя проекта}/$TEAM_NAME"
docker tag "$PART_IMAGE" "$IMAGE_REPO:latest"
docker push "$IMAGE_REPO:latest"
docker buildx imagetools inspect "$IMAGE_REPO:latest"
```

Скопируйте значение `Digest` целиком с префиксом `sha256:`. Проверьте загрузку и автономный `ping` по этому адресу. Последние две строки печатают значения для полей «GitHub (конкретный коммит)» и «Команда загрузки образа» личного кабинета. Материалы для подтверждения дообучения собраны в пакете T3. [Инструкция организаторов](Docs/HACKATHON.md#source-11) · [Материалы T3](T3_gpt/results/t3-night1-20261201T002630Z/PROOF.md)

```bash
printf 'Digest: '
read -r DIGEST
FINAL_IMAGE="$IMAGE_REPO@${DIGEST:?Укажите sha256:digest}"
docker pull --platform linux/amd64 "$FINAL_IMAGE"
docker run --rm --pull never --platform linux/amd64 --network none \
  --cap-drop ALL --security-opt no-new-privileges \
  --entrypoint /entrypoint.sh "$FINAL_IMAGE" ping
printf 'https://github.com/hyket/Robohack/commit/%s\n' "$COMMIT"
printf 'docker pull --platform linux/amd64 %s\n' "$FINAL_IMAGE"
```
