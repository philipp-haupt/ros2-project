# MuJoCo-ROS2 project

## Projektteilnehmer
- Klemens Schumm
- Philipp Haupt

## Projektüberblick
In der Simulation sollen jeweils blaue und rote Objekte Sortiert werden und in die dafür vorgesehenen Behälter abgelegt werden.

Das System besteht aus drei getrennten Docker-Containern, die über ROS 2 Humble kommunizieren:

| Ordner | Container | Aufgabe |
|---|---|---|
| `docker-mujoco-sim/` | `mujoco-sim` | Vorgegebene Simulation  |
| `docker-object-detection/` | `mujoco-detection` | Farb- und Tiefenerkennung, publiziert unter den topics `/detect_red_object`, `/detect_blue_object` und `/object_detection/debug_image` |
| `docker-task-planning/` | `mujoco-planning` | Pick-and-Place-Planung (`/planning_node`) über `/mj/move_to_pose` und `/mj/move_gripper` |

## Starten


1. Display-Zugriff für das Fenster freigeben:
   ```bash
   xhost +local:
   ```
2. Container bauen und starten:
   ```bash
   docker compose up --build
   ```
  

- **Ohne GPU-Zugriff in Docker**
  ```bash
  docker compose -f docker-compose.yml -f docker-compose.nogpu.yml up --build
  ```

