# Prüfungsvorbereitung: Mündliche Prüfung zu RKIM250

Dieses Dokument hilft dir, das gesamte Projekt von Grund auf zu verstehen und in der mündlichen Prüfung sicher zu erklären — inklusive typischer Rückfragen („Warum haben Sie das so gelöst?“ und „Wie würden Sie das anpassen?“). Die Antworten sind in der Ich-Form formuliert; lies den verlinkten Code parallel mit, damit du die Stellen direkt zeigen kannst.

---

## 0. Kurzüberblick für das Prüfungsgespräch

- **Aufgabe:** Ein simulierter UR5e-Roboter mit Robotiq-2F-85-Greifer sortiert rote und blaue Objekte vom Tisch in zwei Behälter (`left_bin` bei $x = -0{,}40\text{ m}$ für Rot, `right_bin` bei $x = +0{,}40\text{ m}$ für Blau).
- **3 Container (per ROS 2 DDS über `network_mode: host` und gemeinsame `ROS_DOMAIN_ID` gekoppelt):**
  1. `mujoco-sim` (vorgegebene Simulation: Kamera, Roboter-IK, Greifer)
  2. `mujoco-detection` (Node `/object_detection` in `docker-object-detection/`: RGB-D $\rightarrow$ `/detect_red_object`, `/detect_blue_object`, `/object_detection/debug_image`)
  3. `mujoco-planning` (Node `/planning_node` in `docker-task-planning/`: abonniert Erkennungen $\rightarrow$ steuert `/mj/move_to_pose` und `/mj/move_gripper`)
- **Trennung Logik vs. ROS:** Reine Rechen-/Planungslogik steckt in `vision.py` und `planning_utils.py` (mit Unit-Tests ohne ROS prüfbar); `node.py` kümmert sich jeweils nur um ROS-Topics, Services, Actions und Timer.

---

## 1. Architektur, Docker & ROS 2

### Warum haben Sie Simulation, Erkennung und Planung in getrennte Docker-Container aufgeteilt?

So gibt es die Aufgabenstellung vor, und es trennt die Verantwortlichkeiten sauber: Die Bildverarbeitung (`object_detection`) hat andere Abhängigkeiten (OpenCV, NumPy, `cv_bridge`) als die Ablaufplanung (`task_planning`, das `mujoco_sim_msgs` braucht). Jeder Container wird aus seinem eigenen Build-Kontext gebaut, kann unabhängig gestartet oder neu gebaut werden (z. B. isolierter Test der Erkennung ohne laufenden Planner) und tauscht Daten ausschließlich über definierte ROS-2-Schnittstellen aus.

### Wie finden sich die Container über ROS 2, und wofür sind `network_mode: host`, `ipc: host` und `ROS_DOMAIN_ID`?

ROS 2 nutzt DDS (*Data Distribution Service*) für die automatische Node-Erkennung (*Discovery*) über UDP-Multicast. Damit die Container nicht hinter getrennten Docker-NAT-Netzen isoliert sind, laufen alle drei Services in `docker-compose.yml` mit `network_mode: host` und `ipc: host`. Über `ROS_DOMAIN_ID` (Standard `0`) legen wir fest, welche Nodes miteinander reden — arbeiten mehrere Gruppen im selben Labornetz, wählt man einfach eine eigene ID. Wichtig ist außerdem, `ROS_LOCALHOST_ONLY=1` **nicht** zu setzen, weil der Simulations-Container über UDP kommuniziert und sonst Services und Actions zwischen Containern nicht antworten.

### Warum liegt eine Kopie von `mujoco_sim_msgs` im Planungs-Container, aber nicht im Erkennungs-Container?

Beim Bauen eines Dockerfiles (`docker build docker-task-planning`) darf Docker aus Sicherheits- und Reproduzierbarkeitsgründen nur Dateien innerhalb seines eigenen Build-Kontexts lesen. Der Planungs-Node muss die Action `MoveToPose` und den Service `MoveGripper` kennen, also kopiere ich `mujoco_sim_msgs` in `docker-task-planning/ros2_ws/src/` und baue es dort mit `colcon build` mit. Der Erkennungs-Container nutzt nur Standard-Nachrichten (`sensor_msgs`, `geometry_msgs`) und braucht `mujoco_sim_msgs` daher nicht.

### Warum nutzen Sie für `/detect_red_object` und `/detect_blue_object` Topics mit `PoseArray` statt eines Services?

Die Kamera liefert fortlaufend Bilder, also kann die Erkennung kontinuierlich bei jedem synchronisierten Bildpaar die aktuellen Objektpositionen im `world`-Frame als `geometry_msgs/PoseArray` auf `/detect_red_object` und `/detect_blue_object` publizieren. Das hat drei Vorteile:
1. Man kann die Erkennung jederzeit live mit `ros2 topic echo` oder über `/object_detection/debug_image` in `rqt_image_view` inspizieren.
2. `PoseArray` ist ein Standard-ROS-2-Typ; ich muss kein eigenes Interface-Paket definieren und in beide Container kopieren.
3. Erkennung und Planung sind zeitlich entkoppelt (`detection_max_age_seconds = 2.0 s` schützt vor veralteten Daten).

*Rückfrage „Ginge auch ein Service?“:* Ja, man könnte auch z. B. einen Custom-Service `/detect_red_object` definieren, den der Planner vor jedem Pick aktiv aufruft. Dann bräuchte man ein gemeinsames Interface-Paket in beiden Workspaces, und der Erkennungs-Node würde nur auf Anfrage rechnen. Mit Topics bleibt die Bildverarbeitung schön reaktiv und einfach testbar.

### Warum verwenden Sie für die Roboterbewegung eine Action (`/mj/move_to_pose`) und für den Greifer einen Service (`/mj/move_gripper`)?

- **Action für Roboterbewegung:** Das Verfahren des Roboterarms dauert mehrere Sekunden, liefert laufend Fortschritt (`progress`, `distance_to_target`) und am Ende ein Ergebnis (`success`, Positionsfehler, IK-Fehlermeldung). Genau für solche langlaufenden, rückgemeldeten Vorgänge gibt es Actions. Das Topic `/mj/set_target_robot_pose` wäre „Fire and Forget“ — der Planner wüsste nicht, wann der Roboter angekommen ist oder ob die IK die Pose abgelehnt hat.
- **Service für den Greifer:** Öffnen oder Schließen ist eine kurze Anfrage mit direkter Antwort: Der Service wartet bis zum Stillstand der Finger und liefert `success`, `width` und `object_grasped` zurück.

---

## 2. Objekterkennung & Koordinatentransformation

### Warum nutzen Sie in `object_detection/node.py` für die Kamera `qos_profile_sensor_data` und einen `ApproximateTimeSynchronizer`?

- **QoS (`qos_profile_sensor_data`):** Kamerabilder kommen mit hoher Rate (~30 Hz) und nutzen *Best Effort* statt *Reliable*. Wenn mal ein Frame verloren geht, ist es besser, direkt das nächste frische Bild zu nehmen, statt alte Bilder erneut anzufordern.
- **`ApproximateTimeSynchronizer`:** RGB-Bild (`/mj/camera/rgb`) und Tiefenbild (`/mj/camera/depth`) kommen als zwei getrennte Nachrichten mit leicht unterschiedlichen Zeitstempeln. Der Synchronizer wartet und paart zusammengehörige Frames innerhalb eines Zeitfensters (`sync_slop_seconds = 0.1 s`), damit Farbmaske und Tiefenkarte exakt zum selben Moment gehören.

### Wie funktioniert die Farberkennung in `vision.py`? Warum HSV statt RGB?

Im RGB-Raum hängen R, G und B stark von Helligkeit und Schatten ab. Deshalb wandle ich das Bild mit OpenCV in den **HSV-Farbraum** (*Hue*, *Saturation*, *Value*) um:
- **Hue (Farbton, 0–179 bei OpenCV):** Trennt die eigentliche Farbe. Blau liegt um `120` (`90..140`). Rot liegt an der `0/180`-Nahtstelle des Farbkreises, weshalb ich zwei Bereiche kombiniere (`hue <= 12` oder `hue >= 168`).
- **Saturation & Value:** Mit `min_saturation = 70` und `min_value = 35` filtere ich graue, weiße und zu dunkle Bereiche (wie Tischplatte und Schatten) heraus.
- **Morphologie & Blobs:** `MORPH_OPEN` entfernt einzelne Störpixel, `MORPH_CLOSE` füllt kleine Lücken im Objekt. Danach ermittelt `cv2.connectedComponentsWithStats` zusammenhängende Objekte, verwirft kleine Fragmente unter `80` Pixeln und liefert den 2D-Schwerpunkt `(u, v)`.

### Warum berechnen Sie den Tiefenwert als Median über den ganzen Blob statt nur am Schwerpunktpixel `(u, v)`?

Einzelne Tiefenpixel können verrauscht, `NaN` oder `<= 0` sein (z. B. genau an einer Objektkante oder bei Reflexionen). In `valid_depth_median` filtere ich erst alle ungültigen/nicht-positiven Werte heraus und bilde dann den **Median** über alle gültigen Pixel der Komponente. Der Median ist gegenüber Ausreißern deutlich robuster als der Mittelwert.

### Wie gelangen Sie vom Bildpixel `(u, v)` und der Tiefe `d` zur 3D-Roboterposition im `world`-Frame?

Das passiert in zwei Schritten:
1. **Pixel $\rightarrow$ Kamera-Koordinaten (`pixel_to_camera`):** Mit den intrinsischen Kameraparametern $f_x, f_y, c_x, c_y$ aus `/mj/camera/camera_info` (Lochkameramodell):
   $$x_{\text{cam}} = \frac{(u - c_x) \cdot d}{f_x}, \quad y_{\text{cam}} = \frac{(v - c_y) \cdot d}{f_y}, \quad z_{\text{cam}} = d$$
   Im ROS-Kamerarahmen zeigt $z$ entlang der optischen Achse nach vorn, $x$ nach rechts und $y$ nach unten.
2. **Kamera $\rightarrow$ Roboterbasis `world` (`camera_to_world`):** Mit der Translation $\mathbf{t}$ und der (vorher normierten) Rotations-Quaternion $\mathbf{q}$ aus `/mj/camera/extrinsics` drehe ich den Punkt und addiere den Versatz: $\mathbf{p}_{\text{world}} = R(\mathbf{q})\,\mathbf{p}_{\text{cam}} + \mathbf{t}$. Das Ergebnis publiziert der Node mit `header.frame_id = "world"`, genau so wie es die Bewegungs-Action erwartet.

### Warum begrenzen Sie die Erkennung auf den Suchbereich `x in [-0.25, 0.25]`, `y in [0.20, 0.80]`, `z in [0.005, 0.15]`?

Das entspricht exakt der `detection search area` aus `06_projekt.pdf` (Folie 3):
- Zwischen $x = -0{,}25\text{ m}$ und $+0{,}25\text{ m}$ liegt der freie Arbeitsbereich **zwischen** den beiden Behältern (`left_bin` endet bei $-0{,}25$, `right_bin` beginnt bei $+0{,}25$). Bereits einsortierte Teile in den Behältern werden so automatisch ignoriert.
- $y \in [0{,}20,\; 0{,}80]\text{ m}$ schließt den Roboterfuß und den Bereich außerhalb des Tisches aus.
- $z \in [0{,}005,\; 0{,}15]\text{ m}$ filtert den blauen MuJoCo-Boden ($z = -0{,}75\text{ m}$), die Tischplatte ($z = 0$) und Störungen oberhalb der maximalen Objekthöhe ($10\text{ cm}$) heraus.

### Wozu gibt es `/object_detection/debug_image`?

Im Debug-Bild werden die erkannten Objekte direkt mit Bounding-Box, Schwerpunkt und berechneten `(x, y)`-Weltkoordinaten ins Kamerabild eingezeichnet. So lässt sich mit `rqt_image_view` sofort kontrollieren, ob alle 8 Objekte sauber erkannt werden, bevor der Roboter überhaupt losfährt.

---

## 3. Task-Planung, Greifen & Fehlerbehandlung

### Warum arbeitet `PlanningNode` mit einer Schritt-Warteschlange (`_step_queue`) statt mit `time.sleep()` oder einer normalen Schleife?

`rclpy.spin(node)` verarbeitet alle Callbacks (Topics, Timer, Service-/Action-Antworten) in einem Thread. Würde ich in einem Timer-Callback mit `time.sleep()` oder `.result()` blockierend warten, wäre der Executor blockiert und die Antworten von `/mj/move_to_pose` oder `/mj/move_gripper` kämen gar nicht durch (Deadlock).
Mit der Liste `_step_queue` in `node.py` arbeitet der Node rein ereignisgesteuert: `_run_next_step()` startet jeweils einen asynchronen Request (`send_goal_async` oder `call_async`). Erst wenn der Done-Callback meldet, dass der Schritt fertig ist, wird der nächste Schritt gestartet. Gleichzeitig ist eine flache Schrittliste wesentlich übersichtlicher und leichter anpassbar als tief verschachtelte Lambdas.

### Wie wählt der Planner das nächste Objekt aus?

`choose_candidate` in `planning_utils.py` betrachtet alle aktuellen Erkennungen (maximal `2.0 s` alt) beider Farben und sortiert nach dem kleinsten quadratischen Abstand $x^2 + y^2$ zur Roboterbasis `(0, 0)`. Objekte derselben Farbe im Umkreis von `ignore_radius_meters = 4.5 cm` um bereits bearbeitete Positionen werden übersprungen — so hängt sich der Roboter nicht in einer Endlosschleife an einem fehlgeschlagenen Griff auf.

### Warum senkt der Planner den Greifer um `2,5 cm` unter die gemessene `surface_z` ab?

Die Kamera misst den Abstand zur sichtbaren **Oberseite** bzw. Oberfläche des Objekts. Die Finger des Robotiq-Greifers müssen das Bauteil aber **seitlich** greifen, also muss der Tool Center Point (`tcp`) etwas unter die Oberkante fahren. `grasp_height` zieht `0.025 m` ab, begrenzt aber nach unten auf mindestens `z = 0.01 m`, damit der Greifer bei flachen Teilen (wie der 3 cm hohen blauen Box) nicht in die Tischplatte (`z = 0`) fährt. Die Orientierung `(x=1, y=0, z=0, w=0)` hält den Greifer dabei senkrecht nach unten.

### Warum nutzt der Planner den zentralen Transitpunkt `(0.0, 0.45, 0.35)` sowohl auf dem Hinweg zum Behälter als auch auf dem Rückweg?

Die Action `/mj/move_to_pose` verfährt den TCP streng **auf einer geraden Linie** und prüft vorher die inverse Kinematik (IK) entlang der gesamten Strecke — gibt es irgendwo eine Singularität oder Gelenkgrenze, wird die Bewegung abgelehnt (`no inverse kinematics solution`). Gerade bei weiten Diagonalwegen (z. B. aus dem hinteren Suchbereich oder direkt aus dem Behälter heraus) kann das passieren.
Durch den Zwischenpunkt `(0.0, 0.45, 0.35)` auf sicherer Höhe `z = 0.35 m` (deutlich über Behälterrand `0.12 m` und dem höchsten Bauteil `0.10 m`) zerfällt jede Bewegung in kurze, sicher erreichbare Geraden — sowohl beim Hinbringen als auch beim Verlassen des Behälters.

### Warum fährt der Roboter am Ende jedes Zyklus wieder in die `HOME_POSITION` `(-0.134, 0.25, 0.40)`?

Wenn der Roboter über dem Tisch (`(0.0, 0.45, 0.35)`) stehen bliebe, würde der Roboterarm Teile der Arbeitsfläche für die darüber hängende `workspace_camera` verdecken. In der `HOME_POSITION` ist der Arm aus dem Sichtfeld zurückgezogen. Zusätzlich setze ich in `_finish_cycle()` den Erkennungs-Timestamp (`_detection_received_at`) zurück: So beginnt der nächste Zyklus erst dann, wenn mindestens ein frisches, unverdecktes Kamerabild nach Erreichen der Home-Pose eingetroffen ist.

### Warum prüft `PlanningNode` beim Greifen `response.object_grasped` und was passiert bei `False`?

`response.success == True` bedeutet nur, dass der Greifer-Service technisch ohne Fehler gelaufen ist — die Finger könnten aber einfach ins Leere geschlossen haben (`width ≈ 0.0`). Erst `response.object_grasped` sagt aus, dass die Finger durch ein Objekt gestoppt wurden. Ist es `False`, bricht der Planner den Transport ab, fährt über `build_retreat_steps` sicher zurück in die `HOME_POSITION` und markiert die Stelle als bearbeitet (`_ignored_positions`), damit er beim nächsten Takt das nächste Objekt probiert.

### Was passiert, wenn eine Bewegungs-Action oder der Greifer-Service technisch fehlschlägt?

`_abort()` leert die Schritt-Warteschlange, setzt `_halted = True` und protokolliert eine Fehlermeldung (`Sorting halted: ...`). Das ist bewusst konservativ: Nach einer abgebrochenen Bewegung ist nicht sicher, ob der Roboter noch ein Objekt hält oder wo genau er steht — blindes Weiterfahren könnte zu Kollisionen führen.

---

## 4. Typische Transfer- & Anpassungsfragen in der Prüfung

### „Wie würden Sie das Projekt erweitern, wenn zusätzlich grüne Bauteile in einen dritten Behälter sollen?“

1. In `vision.py` (`build_color_masks`) einen dritten HSV-Hue-Bereich für Grün (ca. `35..85`) ergänzen.
2. In `object_detection/node.py` einen Publisher `/detect_green_object` (`PoseArray`) anlegen und veröffentlichen.
3. In `planning_utils.py` die neue Behälterposition in `BIN_POSITIONS["green"]` eintragen und in `choose_candidate` über `BIN_POSITIONS.keys()` gehen.
4. In `task_planning/node.py` das neue Topic `/detect_green_object` abonnieren.

### „Ein neuer, 15 cm hoher Zylinder stößt beim Verfahren gegen den Behälterrand. Was müssen Sie anpassen?“

In `object_detection/node.py` muss `workspace_z_max_meters` von `0.15` auf z. B. `0.20` erhöht werden (sonst wird der hohe Zylinder herausgefiltert). In `task_planning/node.py` muss `clearance_height_meters` (aktuell `0.35 m`) und ggf. `approach_height_meters` erhöht werden, damit das gegriffene Bauteil beim Überfahren sicher über der Behälterwand (`0.12 m`) bleibt. Eventuell muss auch `grasp_surface_offset_meters` angepasst werden, um tiefer am Schwerpunkt zu greifen.

### „Wie können Sie Ihre Logik testen, ohne die komplette MuJoCo-Simulation zu starten?“

Weil die Algorithmen in `vision.py` und `planning_utils.py` ohne ROS-Abhängigkeiten geschrieben sind, kann ich sie mit `unittest` / `pytest` direkt testen (6 Tests in `test_vision.py`, 6 Tests in `test_planning_utils.py`). Für Integrationstests ohne Planner stoppe ich `task_planning` (`docker compose stop task_planning`) und prüfe `object_detection` einzeln über `ros2 topic echo` und `/object_detection/debug_image` oder teste `/mj/move_gripper` und `/mj/move_to_pose` einzeln per CLI.

### „Könnte man diesen Code direkt auf einen echten UR5e in der Halle übertragen?“

Nein, nicht ohne Anpassungen:
- **Keine Kollisionsprüfung:** Die Simulation fährt gerade Linien ohne Hindernisvermeidung — auf echter Hardware bräuchte man z. B. MoveIt 2 mit Kollisionsmodell der Zelle.
- **Einfache Greifstrategie:** Feste HSV-Schwellenwerte reagieren empfindlich auf echtes Umgebungslicht, und der fixe Greif-Offset von `2,5 cm` berücksichtigt weder Bauteilorientierung noch -geometrie.
- **Fehlende Sicherheits- & Recovery-Logik:** Bei Fehlern hält der Node lediglich an; ein reales System bräuchte Not-Aus-Einbindung, Kraft-/Momentüberwachung und definierte Recovery-Routinen.
