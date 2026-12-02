# Implementierungsdokumentation: MuJoCo-ROS2 Bauteilsortierung

Dieses Dokument erklärt den Aufbau, die Funktionsweise und alle Designentscheidungen des Projekts von Grund auf. Es orientiert sich direkt an der Aufgabenstellung aus `06_projekt.pdf` und verknüpft die Theorie mit den konkreten Dateien im Repository.

---

## 1. Projektziel und Abgleich mit `06_projekt.pdf`

Ein UR5e-Roboter mit Robotiq-2F-85-Greifer soll rote und blaue Bauteile auf einem Arbeitstisch erkennen und in zwei getrennte Behälter sortieren:

- **Rote Bauteile** $\rightarrow$ linker Behälter (`left_bin`) bei $x = -0{,}40\text{ m},\; y = 0{,}45\text{ m}$
- **Blaue Bauteile** $\rightarrow$ rechter Behälter (`right_bin`) bei $x = +0{,}40\text{ m},\; y = 0{,}45\text{ m}$

### Container-Architektur

Wie in `06_projekt.pdf` (Folie 2) vorgegeben, ist das System in drei voneinander unabhängige Docker-Container aufgeteilt, die ausschließlich über **ROS 2 Humble (DDS)** kommunizieren:

| Service in `docker-compose.yml` | Container-Name | Entsprechung in `06_projekt.pdf` | Aufgabe |
|---|---|---|---|
| `sim` | `mujoco-sim` | `mujoco-ros2-sim` | Vorgegebene MuJoCo-Simulation (Roboter, Greifer, RGB-D-Kamera) |
| `object_detection` | `mujoco-detection` | `mujoco-detection` | Farb- und Tiefenbildauswertung, Berechnung der 3D-Objektpositionen |
| `task_planning` | `mujoco-planning` | `mujoco-planning` | Pick-and-Place-Ablaufplanung und Ansteuerung von Roboter & Greifer |

Jeder eigene Container liegt in einem eigenen Ordner (`docker-object-detection/` bzw. `docker-task-planning/`) mit eigenem `Dockerfile` und eigenem `ros2_ws/`. Weil Docker beim Bauen (`docker compose build`) jeweils nur den eigenen Ordner als Build-Kontext sieht, besitzt `docker-task-planning/ros2_ws/src/` eine eigene Kopie von `mujoco_sim_msgs`, damit der Planungs-Container die Action- und Service-Definitionen der Simulation kennt.

### Workcell-Koordinaten (Roboterrahmen `world`)

Alle Koordinaten beziehen sich auf das Roboter-Basiskoordinatensystem `world` (Ursprung in der Roboterbasis auf der Tischoberfläche, $+z$ zeigt nach oben, $+y$ in den Arbeitsraum nach vorn, $+x$ nach rechts aus Sicht des Roboters):

- **Tisch:** $1{,}20 \times 1{,}00\text{ m}$, Oberfläche bei $z = 0{,}0\text{ m}$, Boden bei $z = -0{,}75\text{ m}$
- **Linker Behälter (`left_bin`, Rot):** Zentrum $(-0{,}40,\; 0{,}45)\text{ m}$, Außenmaß $0{,}30 \times 0{,}40 \times 0{,}12\text{ m}$ (Oberkante bei $z = 0{,}12\text{ m}$)
- **Rechter Behälter (`right_bin`, Blau):** Zentrum $(+0{,}40,\; 0{,}45)\text{ m}$, Außenmaß $0{,}30 \times 0{,}40 \times 0{,}12\text{ m}$
- **Suchbereich der Erkennung (`detection search area`, Folie 3):**
  - $x \in [-0{,}25,\; +0{,}25]\text{ m}$ (genau der freie Bereich zwischen beiden Behältern)
  - $y \in [0{,}20,\; 0{,}80]\text{ m}$ (Arbeitsfläche vor dem Roboter bis zur Tischkante)
  - $z \in [0{,}005,\; 0{,}15]\text{ m}$ (oberhalb der Tischoberfläche, deckt alle Bauteile bis $10\text{ cm}$ Höhe ab)
- **Home-Pose des Roboters:** TCP bei $(-0{,}134,\; 0{,}25,\; 0{,}40)\text{ m}$ — zurückgezogen außerhalb des Kamerablickfelds auf den Suchbereich.

---

## 2. ROS-2-Kommunikation und Docker-Vernetzung

### Warum Docker + `network_mode: host`?

Alle drei Services in `docker-compose.yml` nutzen `network_mode: host`, `ipc: host` und dieselbe `ROS_DOMAIN_ID` (Standard: `0`). Dadurch teilen sich die Container den Netzwerk-Stack des Hosts, sodass ROS 2 DDS (über UDP-Multicast/Unicast) die Nodes automatisch findet. `ROS_LOCALHOST_ONLY=1` darf **nicht** gesetzt werden, weil der Simulationscontainer darüber keine Service-/Action-Antworten über Container-Grenzen hinweg zustellt.

### Schnittstellenübersicht

```text
+-------------------+        /mj/camera/rgb, depth,         +------------------------+
|                   |        camera_info, extrinsics        |                        |
|   mujoco-sim      | ------------------------------------> |   mujoco-detection     |
|  (vorgegeben)     |                                       | Node: /object_detection|
|                   | <------------------------------------ |                        |
+-------------------+   Action: /mj/move_to_pose            +------------------------+
         ^              Service: /mj/move_gripper                      |
         |                                                             | Topics (PoseArray):
         |                                                             | /detect_red_object
         |                                                             | /detect_blue_object
         |              +------------------------+                     | (+ /object_detection/debug_image)
         +------------- |    mujoco-planning     | <-------------------+
                        | Node: /planning_node   |
                        +------------------------+
```

**Warum welche ROS-2-Kommunikationsart gewählt wurde:**

- **Topics (`geometry_msgs/PoseArray`) für `/detect_red_object` und `/detect_blue_object`:**
  Die Kamera liefert kontinuierlich Bilder (~30 Hz bzw. mit Software-Rendering wenige Hz). Die Erkennung verarbeitet jedes Bildpaar fortlaufend und veröffentlicht die aktuellen Objektpositionen pro Farbe als `PoseArray` mit `header.frame_id = "world"`. Das ermöglicht ein direktes Beobachten per `ros2 topic echo` und erfordert kein zusätzliches eigenes Interface-Paket (wie es bei einem benutzerdefinierten Service nötig wäre).
- **Debug-Topic (`sensor_msgs/Image`) `/object_detection/debug_image`:**
  Zeichnet erkannte Bounding-Boxen, Schwerpunkte und Weltkoordinaten direkt in ein RGB-Bild ein, damit die Erkennung in `rqt_image_view` visuell kontrolliert werden kann (wie in `06_projekt.pdf`, Folie 4).
- **Action (`/mj/move_to_pose`, Typ `mujoco_sim_msgs/MoveToPose`) für Roboterbewegungen:**
  Eine Verfahrbewegung dauert mehrere Sekunden, kann Fortschritt (`feedback`) melden und ein abschließendes Ergebnis (`success`, `message`, Positions-/Orientierungsfehler) liefern — genau dafür sind ROS-2-Actions gedacht. Das reine Topic `/mj/set_target_robot_pose` wäre „Fire and Forget“ ohne Rückmeldung, ob die Pose erreicht oder wegen fehlender inverser Kinematik (IK) abgelehnt wurde.
- **Service (`/mj/move_gripper`, Typ `mujoco_sim_msgs/MoveGripper`) für den Greifer:**
  Der Greiferbefehl ist ein einzelner Request/Response-Aufruf: Der Service schließt/öffnet die Finger, wartet bis zum Stillstand und meldet neben `success` und der gemessenen Öffnungsweite `width` auch das Flag `object_grasped` zurück.

---

## 3. Komponente 1: Objekterkennung (`docker-object-detection`)

Die Erkennung ist bewusst in zwei Dateien aufgeteilt:

- [`vision.py`](docker-object-detection/ros2_ws/src/object_detection/object_detection/vision.py): Reine Bildverarbeitungs- und Geometriefunktionen mit NumPy/OpenCV — **ohne ROS-Abhängigkeit**, daher schnell und deterministisch mit Unit-Tests prüfbar.
- [`node.py`](docker-object-detection/ros2_ws/src/object_detection/object_detection/node.py): Der ROS-2-Node `ObjectDetectionNode` (Node-Name `/object_detection`), der die Topics abonniert, synchronisiert, `vision.py` aufruft und die Ergebnisse publiziert.

### Ablauf Schritt für Schritt

1. **Kalibrierung und Synchronisation (`node.py`):**
   - `/mj/camera/camera_info` (intrinsische Kameraparameter $f_x, f_y, c_x, c_y$) und `/mj/camera/extrinsics` (Pose der Kamera im `world`-Frame) werden zwischengespeichert.
   - `/mj/camera/rgb` und `/mj/camera/depth` nutzen `qos_profile_sensor_data` (*Best Effort*), weil bei hochfrequenten Kameradaten ein einzelner verlorener Frame unwichtig ist und immer das neueste Bild zählt.
   - Da RGB- und Tiefenbild als zwei getrennte Nachrichten ankommen, paart `ApproximateTimeSynchronizer` beide Bilder innerhalb von `sync_slop_seconds = 0.1 s`.

2. **Farbsegmentierung im HSV-Farbraum (`build_color_masks`):**
   - RGB wird mit `cv2.cvtColor(..., cv2.COLOR_RGB2HSV)` nach HSV konvertiert. Im Gegensatz zu RGB trennt HSV den Farbton (*Hue*) von Sättigung (*Saturation*) und Helligkeit (*Value*).
   - OpenCV skaliert Hue auf `[0, 179]`. Da Rot auf dem Farbkreis bei `0°`/`360°` liegt, benötigt Rot zwei Bereiche: `hue <= 12` oder `hue >= 168`. Blau liegt mittig bei `90 <= hue <= 140`.
   - `min_saturation = 70` und `min_value = 35` unterdrücken graue/weiße Tischflächen und dunkle Schatten.

3. **Rauschunterdrückung und Blob-Suche (`build_color_masks`, `component_centers`):**
   - `MORPH_OPEN` (Erosion + Dilatation mit 3×3-Kernel) entfernt einzelne Störpixel.
   - `MORPH_CLOSE` (Dilatation + Erosion) schließt kleine Löcher innerhalb eines Bauteils.
   - `cv2.connectedComponentsWithStats` findet zusammenhängende Farbflächen (*Blobs*). Flächen unter `min_component_area = 80` Pixel werden verworfen; von größeren Blobs wird der 2D-Schwerpunkt `(u, v)` übernommen.

4. **Tiefenbestimmung per Median (`valid_depth_median`):**
   - Alle Tiefenwerte innerhalb des Blobs (`depth_image[component]`) werden auf endliche, positive Werte (`> 0.0`) gefiltert.
   - Der **Median** ist deutlich robuster gegenüber einzelnen fehlerhaften Tiefenpixeln am Objektrand als ein einfacher Mittelwert oder ein einzelner Pixelwert.

5. **3D-Rekonstruktion und Frame-Transformation (`pixel_to_camera`, `camera_to_world`):**
   - Mit dem Lochkameramodell wird aus Pixel `(u, v)` und Tiefe `d` der 3D-Punkt im Kamerakoordinatensystem berechnet:
     $$x_{\text{cam}} = \frac{(u - c_x) \cdot d}{f_x}, \quad y_{\text{cam}} = \frac{(v - c_y) \cdot d}{f_y}, \quad z_{\text{cam}} = d$$
   - Anschließend wird dieser Punkt mit Quaternion $q = (q_x, q_y, q_z, q_w)$ (vorher normiert) und Translation $\mathbf{t}$ aus `/mj/camera/extrinsics` in den Roboterrahmen `world` gedreht und verschoben:
     $$\mathbf{p}_{\text{world}} = R(\mathbf{q})\,\mathbf{p}_{\text{cam}} + \mathbf{t}$$

6. **Arbeitsbereichsfilter (`inside_sorting_workspace`):**
   - Nur Punkte innerhalb des definierten Suchbereichs ($x \in [-0{,}25,\; 0{,}25]$, $y \in [0{,}20,\; 0{,}80]$, $z \in [0{,}005,\; 0{,}15]$) werden publiziert. Dadurch werden der blaue MuJoCo-Boden ($z = -0{,}75\text{ m}$), der Tisch ($z \approx 0$), bereits einsortierte Objekte in den Behältern ($|x| > 0{,}25$) sowie Bereiche außerhalb des Arbeitsfeldes zuverlässig ausgeschlossen.

---

## 4. Komponente 2: Aufgabenplanung (`docker-task-planning`)

Auch die Planung ist sauber in reine Hilfsfunktionen und ROS-2-Ausführung getrennt:

- [`planning_utils.py`](docker-task-planning/ros2_ws/src/task_planning/task_planning/planning_utils.py): Konstanten (`BIN_POSITIONS`, `WORKCELL_TRANSIT_POSITION`, `HOME_POSITION`), Zielauswahl, Greifhöhenberechnung und Wegpunkt-Sequenzen (`build_pick_steps`, `build_place_steps`, `build_retreat_steps`).
- [`node.py`](docker-task-planning/ros2_ws/src/task_planning/task_planning/node.py): Der ROS-2-Node `PlanningNode` (`/planning_node`), der Erkennungen empfängt und die Schritt-Warteschlange asynchron über Action- und Service-Callbacks abarbeitet.

### Ablauf eines Sortierzyklus

1. **Zielauswahl (`_planning_tick` + `choose_candidate`):**
   - Alle `0.5 s` prüft ein Timer, ob der Roboter frei ist (`not _active and not _halted`) und die Server `/mj/move_to_pose` sowie `/mj/move_gripper` bereit sind.
   - Erkennungen älter als `2.0 s` werden verworfen.
   - Aus den gültigen Positionen wird das Objekt mit der geringsten planaren Entfernung $x^2 + y^2$ zur Roboterbasis gewählt, sofern keine bereits bearbeitete Position derselben Farbe innerhalb von `ignore_radius_meters = 0.045 m` liegt.

2. **Greifhöhe (`grasp_height`):**
   - Die Kamera sieht von schräg oben auf die sichtbare Oberfläche eines Objekts ($z_{\text{surface}}$). Zum sicheren seitlichen Greifen fährt der TCP um `grasp_surface_offset_meters = 0.025 m` tiefer, mindestens aber auf `minimum_grasp_height_meters = 0.01 m`, damit der Greifer nicht in den Tisch fährt.
   - Die Orientierung des Greifers ist konstant $(x = 1{,}0,\; y = 0{,}0,\; z = 0{,}0,\; w = 0{,}0)$, sodass der Greifer senkrecht nach unten zeigt.

3. **Schritt-Warteschlange (`_step_queue` und `_run_next_step`):**
   - In ROS 2 darf man innerhalb von Callbacks nicht mit `time.sleep()` oder blockierendem Warten arbeiten, weil sonst `rclpy.spin()` blockiert und eingehende Action-/Service-Antworten gar nicht mehr verarbeitet werden.
   - Statt tief verschachtelter Lambdas nutzt `PlanningNode` eine übersichtliche Schrittliste (`_step_queue`). Sobald ein Action- oder Service-Callback erfolgreich zurückkehrt, startet `_run_next_step()` automatisch den nächsten Eintrag:
     - **Pick-Phase (`build_pick_steps`):**
       1. Greifer öffnen (`0.085 m`)
       2. Über Objekt fahren (`approach_height = 0.30 m`)
       3. Auf Greifhöhe absenken (`grasp_z`)
       4. Greifer schließen (`0.0 m`)
     - **Greifprüfung (`_on_gripper_response`):**
       - Ist `response.object_grasped == True`, wird die **Place-Phase (`build_place_steps`)** mit dem nächsten Ablageplatz der Objektfarbe eingereiht. Der jeweilige Zähler wird erst nach Abschluss des Sortierzyklus erhöht:
         1. Senkrecht über Objekt anheben (`clearance_height = 0.35 m`)
         2. Zum zentralen Transitpunkt `(0.0, 0.45, 0.35)` fahren
         3. Über den nächsten Ablageplatz im Behälter fahren: vier feste Positionen im 2×2-Raster mit `±0.07 m` in x und `±0.10 m` in y um den jeweiligen Behältermittelpunkt
         4. In den Behälter absenken (`drop_height = 0.20 m`)
         5. Greifer öffnen (`0.085 m`)
         6. **Senkrecht aus dem Behälter anheben** `(bin_x, bin_y, 0.35)`
         7. **Über den zentralen Transitpunkt** `(0.0, 0.45, 0.35)` zurückfahren
         8. In die **`HOME_POSITION`** `(-0.134, 0.25, 0.40)` zurückkehren
       - Ist `response.object_grasped == False`, wird die **Rückzugs-Sequenz (`build_retreat_steps`)** gefahren (`approach -> clearance -> transit -> home`), das Ziel vermerkt und der Planner bleibt aktiv für weitere Objekte.

4. **Warum der zentrale Transitpunkt und die Rückkehr zur `HOME_POSITION`?**
   - Die Simulation verfährt den TCP immer **auf einer geraden Linie** und lehnt eine Bewegung vorab ab, falls unterwegs keine IK-Lösung existiert. Direkte Diagonalwege aus dem hinteren Arbeitsraum oder aus dem Behälter heraus schlagen dadurch leicht fehl. Der Punkt `(0.0, 0.45, 0.35)` teilt den Weg in zwei kurze, sicher erreichbare Geraden und hält auf `z = 0.35 m` genügend Abstand zu Behälterwänden (`0.12 m`) und hohen Bauteilen (`0.10 m`).
   - Nach jedem Zyklus kehrt der Roboter in `HOME_POSITION` zurück, damit der Roboterarm bei der nächsten Erkennung nicht über dem Tisch hängt und das Kamerabild verdeckt. Gleichzeitig werden in `_finish_cycle()` die Zeitstempel der letzten Erkennungen zurückgesetzt, sodass der Planner sicher auf ein frisches Kamerabild wartet.

5. **Fehlerbehandlung (`_abort`):**
   - Schlägt ein Service- oder Action-Aufruf technisch fehl (z. B. ungültige Pose oder IK-Fehler), setzt `_abort()` das Flag `_halted = True` und protokolliert eine Fehlermeldung. Das verhindert Folgekollisionen mit einem eventuell noch gehaltenen Bauteil.

---

## 5. Leitfaden für eigene Anpassungen

Wenn in der Prüfung oder beim Weiterentwickeln Änderungen gewünscht sind, findest du hier die genauen Stellen:

- **Weitere Farbe hinzufügen (z. B. Grün + dritter Behälter):**
  1. In `vision.py` (`build_color_masks`): dritten HSV-Hue-Bereich (für Grün ca. `35 <= hue <= 85`) definieren und zurückgeben.
  2. In `node.py` (`object_detection`): dritten Publisher `/detect_green_object` anlegen und `_detect_and_publish` dafür aufrufen.
  3. In `planning_utils.py`: `BIN_POSITIONS["green"] = (...)` ergänzen und in `choose_candidate` über `BIN_POSITIONS.keys()` iterieren.
  4. In `task_planning/node.py`: Subscription auf `/detect_green_object` hinzufügen und `_detection_positions` / `_detection_received_at` um `"green"` erweitern.
- **Suchbereich oder Behälterkoordinaten ändern:**
  - Suchbereich: Parameter `workspace_x_min_meters`, `workspace_x_max_meters`, `workspace_y_min_meters`, `workspace_y_max_meters`, `workspace_z_min_meters`, `workspace_z_max_meters` in `docker-object-detection/.../node.py` (oder beim Start per `--ros-args -p ...`).
  - Behälter/Transit: `BIN_POSITIONS` und `WORKCELL_TRANSIT_POSITION` in `docker-task-planning/.../planning_utils.py`.
- **Greif- oder Fahrhöhen anpassen:**
  - Parameter in `docker-task-planning/.../node.py`: `approach_height_meters`, `clearance_height_meters`, `drop_height_meters`, `grasp_surface_offset_meters`, `minimum_grasp_height_meters`.
- **Reihenfolge oder Wegpunkte ändern:**
  - Direkt in `build_pick_steps` bzw. `build_place_steps` in `docker-task-planning/.../planning_utils.py`.

---

## 6. Bekannte Grenzen

- **Keine Kollisionsprüfung in der Simulation:** Der Planner vermeidet Kollisionen über sichere Höhen (`0.30 m` / `0.35 m`) und den Transitpunkt, prüft aber keine echten Hinderniskontakte.
- **Einheitlicher Greifhöhen-Offset:** Alle Bauteile nutzen denselben `grasp_surface_offset_meters = 0.025 m`. Bei deutlich flacheren oder extrem hohen Teilen müsste man die Objektgeometrie (z. B. aus Tiefenbild-Bounding-Box) mit einbeziehen.
- **Keine Objekt-IDs / Bin-Füllstandskontrolle:** `PoseArray` liefert Positionen ohne eindeutige ID; Bauteile, die im Behälter aufeinanderfallen oder von der Behälterwand verdeckt werden, lassen sich in einer einzelnen Kameraaufnahme nicht zählen.
