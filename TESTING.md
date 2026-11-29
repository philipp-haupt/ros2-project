# Testanleitung

Diese Anleitung prüft Build, Unit-Tests, ROS-2-Schnittstellen, Erkennung, Greifer und den
vollständigen Sortierlauf.

## Voraussetzungen

- Docker und Docker Compose.
- Die Images werden beim ersten Build aus dem Internet geladen.
- Alle Komponenten verwenden dieselbe `ROS_DOMAIN_ID`. In der Compose-Konfiguration ist der
  Standardwert `0`.
- Für eine Linux-VM ohne GPU die GPU-freie Compose-Datei verwenden.

## 1. Compose-Konfiguration und Images bauen

Im Repository-Stamm:

```bash
docker compose config --quiet
docker compose build
```

Ohne GPU:

```bash
docker compose -f docker-compose.yml -f docker-compose.nogpu.yml build
```

## 2. Automatisierte Paket-Tests

Die Tests laufen innerhalb der jeweiligen ROS-Humble-Images:

```bash
docker compose run --rm --no-deps --entrypoint /bin/bash object_detection -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && cd /workspace && colcon test --event-handlers console_direct+ && colcon test-result --verbose'

docker compose run --rm --no-deps --entrypoint /bin/bash task_planning -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && cd /workspace && colcon test --event-handlers console_direct+ && colcon test-result --verbose'
```

Erwartung: 6 Tests für `object_detection` und 4 Tests für `task_planning`, jeweils ohne Fehler.

## 3. Simulation und Erkennung einzeln prüfen

Für den isolierten Erkennungstest zunächst nur Simulation und Erkennung starten:

```bash
docker compose up -d sim object_detection
```

ROS-Graph im Container ansehen:

```bash
docker compose exec object_detection bash -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && ros2 topic list --spin-time 5 -t'
```

Erwartete Eingaben sind unter anderem `/mj/camera/rgb`, `/mj/camera/depth`,
`/mj/camera/camera_info` und `/mj/camera/extrinsics`. Die Erkennung publiziert:

```bash
docker compose exec object_detection bash -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && ros2 topic echo --once /detect_red_object'

docker compose exec object_detection bash -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && ros2 topic echo --once /detect_blue_object'
```

Im unveränderten Startzustand sollen je vier Posen im jeweiligen `PoseArray` erscheinen. Prüfe,
dass `header.frame_id` den Wert `world` hat und die Positionen innerhalb des freien Bereichs
zwischen den Behältern liegen. ROS-Discovery braucht nach einem Containerstart einige Sekunden;
`--spin-time 5` hilft bei der Diagnose.

## 4. Einzelne Action und Greifer-Service testen

Die Einzeltests dürfen nicht parallel zum automatischen Planner laufen:

```bash
docker compose stop task_planning
```

Greifer öffnen:

```bash
docker compose run --rm --no-deps --entrypoint /bin/bash task_planning -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && ros2 service call /mj/move_gripper mujoco_sim_msgs/srv/MoveGripper "{width: 0.085}"'
```

Der Service soll `success: True` zurückgeben und eine gemessene Greiferweite melden. Ein
Schließversuch ohne Objekt kann `object_grasped: False` zurückgeben und ist kein Servicefehler.

Beispiel für einen isolierten Action-Aufruf zu einer Testpose:

```bash
docker compose run --rm --no-deps --entrypoint /bin/bash task_planning -lc \
  'source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && ros2 action send_goal --feedback /mj/move_to_pose mujoco_sim_msgs/action/MoveToPose "{target_pose: {header: {frame_id: world}, pose: {position: {x: 0.3, y: 0.4, z: 0.3}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}}"'
```

Die Simulation kann eine Pose oder den geradlinigen Weg dorthin wegen der inversen Kinematik
ablehnen. Verwende den Action-Status und das Ergebnis als Prüfkriterium; ein publiziertes
`/mj/set_target_robot_pose`-Topic bietet im Gegensatz dazu kein Ergebnis.

## 5. Vollständigen Sortierlauf prüfen

Für einen sauberen Simulationsstart die bisherigen Container beenden und entfernen, dann neu
starten:

```bash
docker compose down
docker compose up --build -d
```

Ohne GPU:

```bash
docker compose -f docker-compose.yml -f docker-compose.nogpu.yml down
docker compose -f docker-compose.yml -f docker-compose.nogpu.yml up --build -d
```

Der Planner startet automatisch, sobald seine ROS-Schnittstellen verfügbar sind. Fortschritt und
Fehler ansehen:

```bash
docker compose logs -f task_planning
```

Erwartet werden acht Meldungen `Successfully sorted` (vier rote, vier blaue) und keine Meldung
`Sorting halted:`. Der Prozessablauf lässt sich zusätzlich in den Simulationslogs nachvollziehen:

```bash
docker compose logs sim
```

Nach Abschluss publiziert die Erkennung für den zentralen Sortierbereich leere Posenlisten. Die
Behälter können im Simulationsfenster visuell kontrolliert werden. Einzelne Kameraaufnahmen können
Teile in den Behältern verdecken; sie sind daher kein alleiniger Zähler für die Ablage.

## 6. Aufräumen

Nach den Tests:

```bash
docker compose down
```

`down` entfernt die Compose-Container; die gebauten Images bleiben vorhanden. `docker compose
stop` stoppt Container, ohne sie zu entfernen.

## Fehlerdiagnose

- **Topics fehlen:** `ROS_DOMAIN_ID` in allen Containern prüfen und `ROS_LOCALHOST_ONLY=1` nicht
  setzen. Nach dem Start `ros2 topic list --spin-time 5 -t` verwenden.
- **Kamera-Topics sind gelistet, aber es gibt keine Erkennungen:** Kamera-RGB, Tiefenbild,
  `camera_info` und `extrinsics` auf Daten prüfen. Beide Bildthemen müssen synchronisiert eintreffen.
- **Zu wenige oder falsche Erkennungen:** HSV-Grenzen, Mindestfläche sowie X-/Z-Arbeitsbereich in
  `object_detection_node` prüfen. Die Standardgrenzen schließen Behälter, Roboterteile und
  Bildartefakte außerhalb des Objektbereichs aus.
- **Motion-Action meldet „no inverse kinematics solution“:** Die Simulation bewegt den TCP auf
  einer Geraden und prüft keine Kollisionen. Der Planner verwendet deshalb für den Transfer den
  erhöhten zentralen Wegpunkt `(0.0, 0.45, 0.35)`. Bei einem Abbruch den Roboterzustand prüfen und
  den Planner erst nach einer kontrollierten Wiederherstellung neu starten.
- **Hohe CPU-Last:** Software-Rendering mit `docker-compose.nogpu.yml` kann die Simulation und
  Bildverarbeitung deutlich verlangsamen.
