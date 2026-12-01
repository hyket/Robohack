# Robohack

Robohack is the Participant container for the Unitree Go1 simulator hackathon. The
current implementation covers the T1 admission ping, T3 walking, T4 odometry, and
T5 navigation. See the [architecture](architecture.md).

- Read the relevant [hackathon requirements](Docs/HACKATHON.md) before changing the
  container, entrypoint, or simulator interfaces.
- Preserve `/entrypoint.sh ping` and its JSON protocol. Keep `supported_tasks` aligned
  with the task modes the container actually implements.
- Use the [build and smoke check in the README](README.md#сборка-и-проверка) for runtime
  changes. The participant must run without network access during the T1 smoke check.
- Keep edits within the assigned task and preserve the user's existing changes.
- Name each T3 policy `v<generation>-<feature>[-<checkpoint-update>]` and record
  its source run, starting weights, checkpoint, and evaluation status in the
  [T3 model catalog](T3/MODELS.md). Keep one model ID for identical policy tensors.
- Read the [subagent rules](Docs/SUBAGENTS.md) before delegating.
