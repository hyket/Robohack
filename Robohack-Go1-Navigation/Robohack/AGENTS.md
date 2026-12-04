# Robohack

Robohack contains the working simulator Participant and the team's plan for the
physical Unitree Go1. For on-robot work, read the [onsite requirements](Docs/ONSITE.md)
and follow the [component layout](architecture.md#структура-очного-решения).
Add each onsite package with its first implementation. Keep the root README's
per-module launch instructions in sync with changes to deployment or ROS topics.

- Read the [simulator requirements](Docs/HACKATHON.md) before changing its
  Participant container, entrypoint, or simulator interfaces.
- Preserve `/entrypoint.sh ping` and its JSON protocol. Keep `supported_tasks` aligned
  with the task modes the container actually implements.
- Use the [build and smoke check in the README](README.md#сборка-и-проверка) for simulator runtime
  changes. The participant must run without network access during the T1 smoke check.
- Keep edits within the assigned task and preserve the user's existing changes.
- Name each T3 policy `v<generation>-<feature>[-<checkpoint-update>]` and record
  its source run, starting weights, checkpoint, and evaluation status in the
  [T3 model catalog](T3/MODELS.md). Keep one model ID for identical policy tensors.
- Read the [subagent rules](Docs/SUBAGENTS.md) before delegating.
