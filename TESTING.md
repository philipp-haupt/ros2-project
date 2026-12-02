# Testanleitung

Diese Anleitung führt Schritt für Schritt durch den Build, die Unit-Tests, den Test einzelner ROS-2-Schnittstellen (inklusive Debug-Bild wie in `06_projekt.pdf`, Folie 4) sowie den vollständigen Sortierlauf.

---

## Voraussetzungen

- Docker und Docker Compose installiert (`docker compose version`).
- Das vorgegebene Simulations-Image liegt lokal vor oder wird beim ersten Start geladen:
  - Standard-PC (`x86_64`): `docker pull ghcr.io/rkim251-sw-engineering/mujoco-ros2-sim:humble-amd64`
  - ARM64 (z. B. Apple-Silicon-VM): `humble-arm64` ziehen und `SIM_IMAGE_TAG=humble-arm64` in `.env` neben `docker-compose.yml` eintragen.
- Alle Container verwenden dieselbe `ROS_DOMAIN_ID` (Standard: `0`). Falls andere Gruppen im selben Netzwerk arbeiten, eine eigene ID (`0..101`) in `.env` setzen (z. B. `ROS_DOMAIN_ID=42`).
- In einer Linux-VM ohne GPU (`/dev/dri` fehlt) zusätzlich `-f docker-compose.nogpu.yml` verwenden oder `COMPOSE_FILE=docker-compose.yml:docker-compose.nogpu.yml` in `.env` hinterlegen.

---

## 1. Compose-Konfiguration prüfen und Images bauen

Im Wurzelverzeichnis des Repositories:

```bash
docker compose config --quiet
docker compose build
```

Ohne GPU:

```bash
docker compose -f docker-compose.yml -f docker-compose.nogpu.yml build
```

Damit werden beide studentischen Images (`object_detection` und `task_planning`) aus ihren jeweiligen Ordnern (`docker-object-detection/` und `docker-task-planning/`) mit `colcon build` gebaut.

---

## 2. Automatisierte Unit-Tests

Die reine Bildverarbeitungs- und Planungslogik (`vision.py` und `planning_utils.py`) ist vom ROS-2-Node getrennt und wird unabhängig von der laufenden Simulation getestet.

### Tests direkt in den gebauten ROS-2-Containern ausführen

```bash
docker compose run --rm --no-deps --entrypoint /bin/bash object_detection -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && cd /workspace && colcon test --event-handlers console_direct+ && colcon test-result --verbose'

docker compose run --rm --no-deps --entrypoint /bin/bash task_planning -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && cd /workspace && colcon test --event-handlers console_direct+ && colcon test-result --verbose'
```

**Erwartetes Ergebnis:**
- `object_detection`: **6 Tests bestanden** (`test_vision.py`: HSV-Farbsegmentierung für Rot & Blau, Lochkamera-Projektion, Quaternion-Transformation inklusive Normierung, Median über gültige Tiefen, Fehlerbehandlung bei ungültigen Intrinsiken/Quaternionen sowie `x`/`y`/`z`-Arbeitsbereichsfilter).
- `task_planning`: **6 Tests bestanden** (`test_planning_utils.py`: Behälterzuordnung, Zielauswahl & Farb-spezifischer Ignorier-Radius, Greifhöhenbegrenzung, Pick-and-Place-Schrittfolge inklusive sicherem Rückweg über Transitpunkt zu `HOME_POSITION` sowie Rückzugssequenz bei verfehltem Griff).

### Schneller lokaler Unit-Test für `task_planning` (ohne Docker)

Da `planning_utils.py` nur Standard-Python verwendet, lässt sich `test_planning_utils.py` nach eigenen Änderungen auch direkt lokal ausführen:

```bash
PYTHONPATH=docker-task-planning/ros2_ws/src/task_planning \
  python3 -m unittest discover -s docker-task-planning/ros2_ws/src/task_planning/test -v
```

---

## 3. Simulation und Objekterkennung isoliert testen

Um die Erkennung ohne laufende Roboterbewegung zu prüfen, zunächst nur Simulation und Erkennung starten:

```bash
docker compose up -d sim object_detection
```

### Nodes und Topics prüfen

```bash
docker compose exec object_detection bash -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && ros2 node list'

docker compose exec object_detection bash -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && ros2 topic list --spin-time 5 -t'
```

**Erwartung:**
- Nodes: `/object_detection` (sowie die Simulations-Nodes `/mj/mujoco_sim`, `/mj/motion_server`, `/mj/gripper_server`).
- Topics: u. a. `/mj/camera/rgb`, `/mj/camera/depth`, `/mj/camera/camera_info`, `/mj/camera/extrinsics`, `/detect_red_object`, `/detect_blue_object` und `/object_detection/debug_image`.

### Erkannte Objektpositionen prüfen

```bash
docker compose exec object_detection bash -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && ros2 topic echo --once /detect_red_object'

docker compose exec object_detection bash -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && ros2 topic echo --once /detect_blue_object'
```

**Erwartung im Startzustand:**
- `header.frame_id` ist `"world"`.
- In beiden `PoseArray`-Nachrichten stehen **genau vier Posen** (vier rote und vier blaue Objekte auf dem Tisch).
- Alle Positionen liegen im Suchbereich aus `06_projekt.pdf` (Folie 3):
  - `x` zwischen `-0.25` und `+0.25`
  - `y` zwischen `0.20` und `0.80`
  - `z` zwischen `0.005` und `0.15`

### Debug-Bild in `rqt_image_view` ansehen (wie `06_projekt.pdf`, Folie 4)

Falls ROS 2 Humble lokal auf dem Host (oder in einem Container mit X11) installiert ist:

```bash
ros2 run rqt_image_view rqt_image_view
```

Dort lassen sich im Dropdown parallel `/mj/camera/rgb`, `/mj/camera/depth` und `/object_detection/debug_image` auswählen. Im Debug-Bild müssen alle vier roten und vier blauen Bauteile auf dem Tisch mit Bounding-Box, grünem Mittelpunkt und Weltkoordinaten markiert sein — die bereits leeren Behälter und der blaue Boden dürfen **nicht** markiert sein.

---

## 4. Greifer-Service und Bewegungs-Action einzeln testen

Bevor manuelle Kommandos gesendet werden, sicherstellen, dass der Planner nicht aktiv ist:

```bash
docker compose stop task_planning
```

### Greifer-Service testen

```bash
docker compose run --rm --no-deps --entrypoint /bin/bash task_planning -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && ros2 service call /mj/move_gripper mujoco_sim_msgs/srv/MoveGripper "{width: 0.085}"'
```

Erwartung: `success: True` und eine gemessene Öffnung nahe `0.085`. Beim Schließen ohne Objekt (`width: 0.0`) ist `success: True` und `object_grasped: False` (kein Fehler).

### Bewegungs-Action testen

```bash
docker compose run --rm --no-deps --entrypoint /bin/bash task_planning -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && ros2 action send_goal --feedback /mj/move_to_pose mujoco_sim_msgs/action/MoveToPose "{target_pose: {header: {frame_id: world}, pose: {position: {x: 0.0, y: 0.45, z: 0.35}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}}"'
```

Erwartung: Der Roboter fährt geradlinig über den Tisch, liefert Feedback (`progress`, `distance_to_target`) und meldet `success: True`. Anschließend den Roboter wieder zur Home-Pose `(-0.134, 0.25, 0.40)` zurückfahren oder für den Volltest die Simulation neu starten.

---

## 5. Vollständigen Sortierlauf prüfen (End-to-End)

Für einen sauberen Start zunächst alte Container beenden und dann das Gesamtsystem starten:

```bash
xhost +local:   # Einmalig zum Fenster offen halten
docker compose down
docker compose up --build -d
```

Ohne GPU:

```bash
docker compose -f docker-compose.yml -f docker-compose.nogpu.yml down
docker compose -f docker-compose.yml -f docker-compose.nogpu.yml up --build -d
```

Den Ablauf des Planners live verfolgen:

```bash
docker compose logs -f task_planning
```

**Abnahmekriterien:**
1. Der Planner protokolliert **achtmal** `Successfully sorted red object` bzw. `Successfully sorted blue object` (je 4 rote, 4 blaue Teile).
2. Es erscheint **keine** Meldung `Sorting halted:` und idealerweise keine Warnung `No object grasped`.
3. Nach dem achten Teil kehrt der Roboter in die `HOME_POSITION` `(-0.134, 0.25, 0.40)` zurück.
4. Ein anschließendes `ros2 topic echo --once /detect_red_object` und `/detect_blue_object` liefert leere `poses: []`-Listen (der zentrale Suchbereich zwischen den Behältern ist leer).
5. Im MuJoCo-Viewer liegen alle roten Teile im linken Behälter (`x = -0.40`) und alle blauen Teile im rechten Behälter (`x = +0.40`); je Farbe werden die vier Teile auf unterschiedlichen Positionen in einem 2×2-Raster abgelegt.

---

## 6. Aufräumen

```bash
docker compose down
```

(`docker compose down` stoppt und entfernt die Container; die gebauten Images bleiben erhalten.)

---

## 7. Fehlerdiagnose (Troubleshooting)

- **Keine Viewer-Ausgabe (`cannot open display`):**
  Auf dem Host `xhost +local:` ausführen oder mit `VIEWER=false docker compose up` ohne Fenster starten.
- **Topics sichtbar, aber Services/Actions antworten nicht:**
  Prüfen, ob `ROS_LOCALHOST_ONLY=1` in der Shell gesetzt ist — falls ja, entfernen (`unset ROS_LOCALHOST_ONLY`). Alle Container müssen dieselbe `ROS_DOMAIN_ID` haben.
- **Kamerabilder fehlen oder `Waiting for camera_info and camera extrinsics`:**
  Ohne Intel/AMD-GPU im Container (`RENDER_GID` prüfen oder fehlendes `/dev/dri`) die Datei `docker-compose.nogpu.yml` mit `MUJOCO_GL=osmesa` verwenden.
- **`No object grasped` bei kleinem Bauteil:**
  In `object_detection` das Debug-Bild (`/object_detection/debug_image`) prüfen, ob der Schwerpunkt sauber auf dem Objekt liegt, und in `task_planning` ggf. `grasp_surface_offset_meters` anpassen.
- **`Gripper command ... failed: gripper did not come to rest in time`:**
  Der Planner wiederholt diesen Greiferbefehl nach `0.5 s` einmal. Wenn auch der zweite Versuch fehlschlägt, hält er sicherheitshalber an. Roboter und Simulation prüfen; anschließend erst den Planner mit `docker compose up -d --build task_planning` neu starten.
- **Action meldet `no inverse kinematics solution`:**
  Prüfen, ob die angeforderte Zielpose erreichbar ist und über den zentralen Transitpunkt `(0.0, 0.45, 0.35)` angefahren wird. Bei einem Abbruch (`Sorting halted`) die Simulation mit `docker compose down && docker compose up` sauber zurücksetzen.
