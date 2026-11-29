# Umsetzung der Bauteilsortierung

## Projektziel und Aufbau

Die Simulation enthält einen UR5e mit Greifer, eine RGB-D-Kamera, einen Tisch sowie rote und blaue
Bauteile. Die Bauteile werden anhand ihrer Farbe erkannt und in getrennte Behälter sortiert:

- Rot kommt in den linken Behälter bei `x = -0.4 m`.
- Blau kommt in den rechten Behälter bei `x = +0.4 m`.

Die Komponenten laufen getrennt und tauschen Daten ausschließlich über ROS 2 aus:

| Komponente | Aufgabe |
|---|---|
| `docker-mujoco-sim/` | Vorgegebene Simulation, Kamera, Roboterbewegung und Greifer |
| `docker-object-detection/` | RGB-D-Verarbeitung und Publizieren erkannter Objektpositionen |
| `docker-task-planning/` | Pick-and-Place-Ablauf und Auswahl des passenden Behälters |

Die ROS-2-Workspaces und ihre Dockerfiles liegen in den jeweiligen Komponentenordnern. Jeder
Container wird aus seinem eigenen Build-Kontext gebaut. Der Planungs-Container enthält deshalb eine
eigene Kopie von `mujoco_sim_msgs`, dem Paket mit der Simulations-Action und dem Greifer-Service.

## Datenfluss und Schnittstellen

1. Die Simulation publiziert `/mj/camera/rgb`, `/mj/camera/depth`,
   `/mj/camera/camera_info` und `/mj/camera/extrinsics`.
2. Der Erkennungs-Node synchronisiert RGB- und Tiefenbilder und publiziert:
   - `/detect_red_object` als `geometry_msgs/PoseArray`
   - `/detect_blue_object` als `geometry_msgs/PoseArray`
3. Beide Nachrichten verwenden `header.frame_id = "world"`. Jede Pose markiert die erkannte
   Objektposition; die Orientierung ist zunächst neutral.
4. Der Planungs-Node nutzt `/mj/move_to_pose` (Action `mujoco_sim_msgs/MoveToPose`) für
   Bewegungen und `/mj/move_gripper` (Service `mujoco_sim_msgs/MoveGripper`) zum Öffnen und
   Schließen des Greifers.

Alle drei Container verwenden dieselbe `ROS_DOMAIN_ID` und das Host-Netzwerk, damit DDS die
Komponenten miteinander verbinden kann.

## Objekterkennung

Der Node `object_detection_node` in
[`docker-object-detection/ros2_ws/src/object_detection/object_detection/node.py`](./docker-object-detection/ros2_ws/src/object_detection/object_detection/node.py)
arbeitet in folgenden Schritten:

1. RGB- und Tiefenbilder werden mit `ApproximateTimeSynchronizer` gepaart. Die Kamerainformationen
   und die Transformation der Kamera in `world` werden separat zwischengespeichert.
2. Das RGB-Bild wird in HSV umgewandelt. Rot wird über zwei Hue-Bereiche, Blau über einen
   Hue-Bereich erkannt. Mindestwerte für Sättigung und Helligkeit entfernen blasse Bildbereiche.
3. Morphologische Öffnung und Schließung reduzieren Bildrauschen und schließen kleine Lücken.
   Zusammenhängende Komponenten unter 80 Pixeln werden verworfen.
4. Aus den gültigen Tiefenwerten der Komponente wird der Median gebildet. Ungültige, nicht endliche
   oder nicht positive Tiefenwerte werden ignoriert.
5. Ein Pixel `(u, v)` mit Tiefe `d` wird anhand der Kameraintrinsik in den Kamerarahmen überführt:

   ```text
   x = (u - cx) * d / fx
   y = (v - cy) * d / fy
   z = d
   ```

   Anschließend wird der Punkt mit der Quaternion und Translation aus
   `/mj/camera/extrinsics` nach `world` transformiert.
6. Nur Punkte im Sortierbereich werden publiziert. Die Standardgrenzen sind
   `-0.28 m <= x <= 0.28 m` und `0.005 m <= z <= 0.15 m`. Damit werden die Behälter außerhalb des
   freien Arbeitsbereichs sowie Bildartefakte unterhalb des Tisches oder deutlich über den bekannten
   Objekten herausgefiltert.

Die ROS-Parameter für Mindestfläche, Sättigung und Helligkeit, Synchronisationsfenster und
Arbeitsbereich lassen sich beim Start des Nodes überschreiben. Die Hue-Bereiche für Rot und Blau
sind im Erkennungsalgorithmus festgelegt.

## Planung und Pick-and-Place

Der Node `planning_node` in
[`docker-task-planning/ros2_ws/src/task_planning/task_planning/node.py`](./docker-task-planning/ros2_ws/src/task_planning/task_planning/node.py)
prüft regelmäßig, ob aktuelle Erkennungen vorliegen. Positionen älter als zwei Sekunden werden
ignoriert. Pro Zyklus wird ein Ziel ausgewählt; bereits bearbeitete Positionen werden innerhalb
eines Radius von 4,5 cm für die Laufzeit des Nodes unterdrückt.

Für jedes Ziel führt der Node diesen Ablauf aus:

1. Greifer auf `0.085 m` öffnen.
2. Über dem Objekt eine Anfahrpose auf mindestens `z = 0.30 m` anfahren.
3. Zum Greifpunkt absenken. Da die Kamera die sichtbare Oberfläche erfasst, liegt der Greifpunkt
   standardmäßig 2,5 cm darunter, mindestens jedoch bei `z = 0.01 m`.
4. Greifer auf `0.0 m` schließen und `object_grasped` aus der Service-Antwort auswerten.
5. Das Objekt auf `z = 0.35 m` anheben.
6. Über den zentralen Transitpunkt `(0.0, 0.45, 0.35) m` zum passenden Behälter fahren.
7. Auf `z = 0.20 m` absenken, öffnen und anschließend wieder auf die sichere Höhe zurückfahren.

Der Greifer zeigt bei der Abwärtsbewegung nach unten; dafür wird die Quaternion
`(x=1, y=0, z=0, w=0)` verwendet. Der zentrale Transitpunkt ist wichtig, weil die Simulation
geradlinige Bewegungen ausführt und die inverse Kinematik manche direkten Wege vom hinteren
Arbeitsbereich zu einem Behälter ablehnt.

Fehler der Bewegungs-Action oder des Greifer-Service werden protokolliert. Bei einem Fehler hält der
Planner an, statt weitere Objekte mit unklarem Roboter- oder Greiferzustand zu bearbeiten. Ein
fehlgeschlagener Griff wird nach dem Zurückfahren ignoriert; ein neuer Versuch ist nicht
automatisiert.

## Docker-Integration

`docker-compose.yml` startet die drei Services `sim`, `object_detection` und `task_planning`.
Die beiden studentischen Images werden aus `docker-object-detection/` und
`docker-task-planning/` gebaut. Beim Planungs-Image wird `mujoco_sim_msgs` im eigenen Workspace
mitgebaut, damit der Container die Action- und Service-Typen kennt.

Zum Starten siehe [TESTING.md](./TESTING.md). Die Projekt-README und die vollständige
Simulationsbeschreibung stehen in [README.md](./README.md) und
[`docker-mujoco-sim/README.md`](./docker-mujoco-sim/README.md).

## Verifikation und bekannte Grenzen

Am 29.11.2026 wurden beide Images mit ROS 2 Humble gebaut. Die Tests im finalen Image bestanden:

- Erkennung: 6 Tests erfolgreich.
- Planung: 4 Tests erfolgreich.
- Live-Simulation: 8 Sortierzyklen erfolgreich, ohne Abbruch des abschließenden Planner-Laufs.
- In der abschließenden Kameraaufnahme waren keine Objekte mehr im zentralen Arbeitsbereich
  erkennbar. Sichtbare rote bzw. blaue Erkennungen befanden sich im jeweils passenden Behälterbereich.

Die Behälterwände und übereinander liegende Teile können die Kamera verdecken; deshalb wird die
Anzahl aller abgelegten Teile nicht allein aus einer einzelnen Kameraufnahme abgeleitet. Die
Erkennung ist außerdem auf die feste Workcell und deren Farben kalibriert. Sie klassifiziert keine
Objektgeometrie und verwendet für alle Teile denselben Greifhöhen-Offset. Die Simulation prüft bei
der geradlinigen Action keine Kollisionen. Für andere Workcells oder reale Hardware müssen
Arbeitsbereich, Kalibrierung, Greifpunkte und Bewegungsplanung erneut validiert werden.
