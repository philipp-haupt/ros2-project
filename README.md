# MuJoCo-ROS2 project

## Projektteilnehmer
- Klemens Schumm
- Philipp Haupt

## Projektüberblick
In der MuJoCo-Simulation sortiert ein UR5e-Roboter mit Greifer rote und blaue Bauteile vom Arbeitstisch in zwei Behälter (`left_bin` für Rot bei `x = -0.40 m`, `right_bin` für Blau bei `x = +0.40 m`).

Das System besteht aus drei getrennten Docker-Containern, die über ROS 2 Humble kommunizieren:

| Ordner | Container | Aufgabe |
|---|---|---|
| `docker-mujoco-sim/` | `mujoco-sim` | Vorgegebene Simulation (Roboter, Greifer, RGB-D-Kamera) |
| `docker-object-detection/` | `mujoco-detection` | Farb- und Tiefenerkennung, publiziert `/detect_red_object`, `/detect_blue_object` und `/object_detection/debug_image` |
| `docker-task-planning/` | `mujoco-planning` | Pick-and-Place-Planung (`/planning_node`) über `/mj/move_to_pose` und `/mj/move_gripper` |

## Starten

Voraussetzung auf dem Host ist Docker mit Docker Compose (beim ersten Start Internetzugang zum Pullen/Bauen der Images).

1. Display-Zugriff für das MuJoCo-Viewer-Fenster freigeben:
   ```bash
   xhost +local:
   ```
2. Container bauen und starten:
   ```bash
   docker compose up --build
   ```
   Der Sortiervorgang startet automatisch, sobald Simulation und Erkennung bereit sind.

### Hinweise für abweichende Systeme
Falls nötig, können Werte in einer `.env`-Datei neben `docker-compose.yml` angepasst werden:
- **Ohne GPU-Zugriff in Docker (z. B. VM ohne `/dev/dri`):**
  ```bash
  docker compose -f docker-compose.yml -f docker-compose.nogpu.yml up --build
  ```
- **ARM64-Rechner (z. B. Mac mit Apple Silicon):** `SIM_IMAGE_TAG=humble-arm64` setzen.
- **Abweichende Host-Gruppen-ID für `/dev/dri/renderD128`:** `RENDER_GID` (über `getent group render`) setzen.
- **Mehrere Gruppen im selben Netz:** eigene `ROS_DOMAIN_ID` (z. B. `42`) in allen Containern setzen.

Weitere Details zur Simulation stehen in [docker-mujoco-sim/README.md](docker-mujoco-sim/README.md).

## Unit-Tests in den Containern

```bash
docker compose run --rm --no-deps --entrypoint /bin/bash object_detection -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && cd /workspace && colcon test --event-handlers console_direct+ && colcon test-result --verbose'

docker compose run --rm --no-deps --entrypoint /bin/bash task_planning -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && cd /workspace && colcon test --event-handlers console_direct+ && colcon test-result --verbose'
```
