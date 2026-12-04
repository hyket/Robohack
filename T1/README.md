# T1 · Допуск Participant

Общий образ собирается из [Dockerfile](../Dockerfile) в корне репозитория. [entrypoint.sh](../entrypoint.sh) в режиме `ping` выводит в stdout один JSON и завершается с кодом 0. Образ заявляет режимы T3, T4 и T5.

[Сборка и проверка без сети](../README.md#сборка-и-проверка) · [Требования T1](../Docs/HACKATHON.md#source-2)

## Публикация

После подтверждения отправьте проверенный коммит в GitHub и тот же образ в Harbor. Тег образа содержит сокращённый SHA коммита.

```bash
COMMIT=$(git rev-parse --verify main)
RELEASE_TAG="main-$(git rev-parse --short=12 "$COMMIT")"
PART_IMAGE="go1-participant:$RELEASE_TAG"
IMAGE_REPO=registry.cookcloud.ru/b_r_u_t/b_r_u_t
test "$(docker image inspect --format '{{index .Config.Labels "org.opencontainers.image.revision"}}' "$PART_IMAGE")" = "$COMMIT" &&
  git push origin "$COMMIT:refs/heads/main" &&
  docker login registry.cookcloud.ru &&
  docker tag "$PART_IMAGE" "$IMAGE_REPO:$RELEASE_TAG" &&
  docker push "$IMAGE_REPO:$RELEASE_TAG" &&
  docker buildx imagetools inspect "$IMAGE_REPO:$RELEASE_TAG"
```

Скопируйте значение `Digest` целиком с префиксом `sha256:`. Проверьте загрузку и автономный `ping` по этому адресу. Последние две строки печатают значения для полей «GitHub (конкретный коммит)» и «Команда загрузки образа» личного кабинета. Материалы для подтверждения дообучения собраны в пакете T3. [Инструкция организаторов](../Docs/HACKATHON.md#source-11) · [Материалы T3](../T3/training/results/t3-night1-20261201T002630Z/PROOF.md)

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
