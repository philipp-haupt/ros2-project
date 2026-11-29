# Prüfungsvorbereitung: Fragen und Antworten

Die Antworten sind als fachliche Erklärungen in der Ich-Form formuliert. Passe sie in der Prüfung
an deine tatsächliche Arbeit und die Fragen der Prüferinnen und Prüfer an.

## Architektur und ROS 2

### Warum haben Sie Erkennung und Planung in getrennte Container aufgeteilt?

Ich habe die Aufteilung aus dem Template übernommen: Simulation, Erkennung und Planung laufen
getrennt. Dadurch kann ich die Bildverarbeitung unabhängig von der Roboterlogik testen und jedes
Image aus seinem eigenen Build-Kontext bauen. Die Kommunikation erfolgt über ROS 2 DDS, nicht über
gemeinsame Dateien oder direkte Container-Aufrufe.

### Wie tauschen die Container ihre Daten aus?

Der Erkennungs-Node publiziert `geometry_msgs/PoseArray` auf `/detect_red_object` und
`/detect_blue_object`. Der Planner abonniert beide Topics und sendet Bewegungsziele über die Action
`/mj/move_to_pose`; den Greifer steuert er über den Service `/mj/move_gripper`. Alle Container
verwenden dieselbe `ROS_DOMAIN_ID`.

### Warum verwenden Sie für die Farben zwei Topics und `PoseArray`?

Die Aufgabenstellung nennt getrennte Topics für rote und blaue Objekte. `PoseArray` ist ein
vorhandener ROS-2-Typ und reicht für die benötigten Weltpositionen aus, ohne ein weiteres
Nachrichtenpaket einzuführen. Farbe ergibt sich aus dem Topic; IDs und Konfidenzwerte werden in der
ersten Projektversion nicht benötigt.

### Warum wird `mujoco_sim_msgs` in den Planungs-Container kopiert?

Jeder Container wird aus seinem eigenen Verzeichnis gebaut. Der Planungs-Container braucht die
Action- und Service-Typen der Simulation, kann aber nicht auf Dateien außerhalb seines Build-Kontexts
zugreifen. Deshalb liegt die Schnittstellenkopie in seinem eigenen ROS-Workspace und wird dort
mitgebaut.

### Warum verwenden Sie für Bewegung eine Action und für den Greifer einen Service?

Eine Bewegung kann dauern und liefert Fortschritt sowie ein Ergebnis. Dafür ist eine Action geeignet.
Ein Greiferbefehl ist eine einzelne Anfrage, auf deren Abschluss und Antwort der Planner wartet;
dafür wird der Service verwendet. Ein reines Topic für die Bewegung wäre „fire and forget“ und
würde dem Planner nicht mitteilen, ob die Pose erreicht wurde.

## Erkennung und Koordinaten

### Wie erkennt der Node die Farben?

Ich wandle das RGB-Bild mit OpenCV in HSV um und verwende Hue-Bereiche für Rot und Blau. Bei Rot
brauche ich zwei Hue-Bereiche, weil Rot im HSV-Farbkreis an dessen Anfang und Ende liegt.
Mindestwerte für Sättigung und Helligkeit reduzieren blasse Hintergrundpixel. Danach entfernen
morphologische Filter kleine Störungen; zusammenhängende Komponenten unter 80 Pixeln werden
verworfen.

### Wie gelangen Sie von einem Kamerapixel zur Roboterposition?

Ich nehme den Schwerpunkt einer Farbkomponente und den Median der dazugehörigen gültigen
Tiefenpixel. Mit `fx`, `fy`, `cx` und `cy` aus `/mj/camera/camera_info` berechne ich den 3D-Punkt
im Kamerarahmen. Anschließend wende ich die Quaternion und Translation aus
`/mj/camera/extrinsics` an, sodass die Pose im Frame `world` publiziert wird.

### Warum verwenden Sie den Median der Tiefenwerte?

Einzelne Tiefenpixel können ungültig oder verrauscht sein. Der Median ist gegenüber einzelnen
Ausreißern robuster als ein einzelner Pixelwert oder der Mittelwert. Ungültige, nicht endliche und
nicht positive Werte werden vor der Berechnung entfernt.

### Was bedeutet `header.frame_id = "world"` für die Planung?

Es sagt dem Empfänger, in welchem Koordinatenrahmen die Positionen angegeben sind. Die
Simulations-Action erwartet TCP-Ziele ebenfalls im Roboterrahmen `world`. Der Planner kann die
Koordinaten daher ohne zusätzliche Frame-Transformation verwenden.

### In der ersten Live-Erkennung gab es eine blaue Fehl-Erkennung unterhalb des Tisches. Wie haben
Sie das gelöst?

Zunächst wurden farbige Pixel allein anhand ihrer HSV-Werte segmentiert. Dadurch wurde ein blauer
Bildbereich erkannt, dessen transformierte Höhe bei ungefähr `z = -0.7 m` lag. Ich habe die
Erkennung deshalb auf den bekannten Workcell-Bereich begrenzt: X zwischen `-0.28 m` und `0.28 m`
und Objektoberfläche-Z zwischen `0.005 m` und `0.15 m`. Danach wurden genau vier rote und vier blaue
Objekte im Startzustand publiziert.

### Wie verhindern Sie, dass ein abgelegtes Objekt erneut erkannt und aufgenommen wird?

Die Behälter liegen außerhalb des zentralen X-Bereichs, auf den die Erkennung standardmäßig
beschränkt ist. Zusätzlich merkt sich der Planner erfolgreich oder fehlgeschlagen bearbeitete
Positionen und unterdrückt nahe Wiederholungen mit einem Radius von 4,5 cm. Er arbeitet immer nur
ein Ziel gleichzeitig ab.

## Greifen, Planung und Fehlerfälle

### In diesem Projekt gab es folgendes Problem: Die direkte Bewegung vom letzten Objekt zum linken
Behälter war nicht erreichbar. Wie haben Sie es gelöst?

Der Roboter hatte das Objekt bereits sicher angehoben. Die Action meldete dann
`no inverse kinematics solution` bei der geradlinigen Bewegung zum linken Behälter. Ich habe den
fehlgeschlagenen Weg in zwei erreichbare Teilbewegungen aufgeteilt: zuerst auf Höhe `z = 0.35 m`
zum zentralen Transitpunkt `(0.0, 0.45, 0.35)`, anschließend auf derselben Höhe zum Behälter. Beide
Teilstrecken habe ich mit dem gehaltenen Objekt getestet. Im zweiten vollständigen Sortierlauf
konnten damit alle acht Teile abgelegt werden.
Die gleiche Einschränkung zeigte sich bei einer direkten Rückkehr aus dem Behälterbereich zur
Home-Pose; auch dort funktionierte die Rückfahrt über den zentralen Transitpunkt.

### Warum prüft der Planner `object_grasped`?

Der Greifer-Service kann erfolgreich beendet sein, obwohl kein Objekt zwischen den Fingern liegt.
`success` beschreibt den Serviceablauf; `object_grasped` beschreibt den tatsächlichen Kontakt mit
einem Objekt. Der Planner behandelt einen fehlgeschlagenen Griff deshalb nicht als erfolgreiches
Pick-and-Place.

### Warum liegt der Greifpunkt 2,5 cm unter der gemessenen Oberfläche?

Die Kamera sieht bei der Draufsicht die obere Objektoberfläche, während die Greiferfinger das Teil
seitlich fassen müssen. Deshalb liegt der TCP-Zielpunkt unter der Oberfläche. Die Untergrenze von
`z = 0.01 m` verhindert, dass die Pose unter die Tischoberfläche gesetzt wird. Das ist ein
workcell-spezifischer Startwert und keine allgemeine Lösung: Für verschiedene Objektgeometrien wäre
eine dimensionsabhängige Greifhöhe genauer.

### Warum heben Sie vor der seitlichen Bewegung an?

Die Simulation prüft keine Kollisionen. Ein Objekt zuerst auf eine sichere Höhe von `0.35 m`
anzuheben reduziert die Gefahr, beim seitlichen Transfer über den Tisch oder die Behälterwand zu
fahren. Der zentrale Transitpunkt verbessert außerdem die Erreichbarkeit der geradlinigen Actions.

### Was passiert, wenn eine Motion-Action oder der Greifer-Service fehlschlägt?

Der Planner protokolliert den Fehler, markiert das aktuelle Ziel und hält weitere automatische
Pick-and-Place-Zyklen an. Das ist absichtlich konservativ: Bei einer fehlgeschlagenen Bewegung kann
das Objekt noch im Greifer sein oder der Roboter an einer unerwarteten Pose stehen. Vor einem
Neustart muss der Zustand kontrolliert werden.

### Warum gibt es keinen automatischen Wiederholungsversuch?

Nach einem fehlgeschlagenen Greif- oder Bewegungsversuch ist der physische Zustand nicht immer
eindeutig. Ein blindes Wiederholen könnte zu einer Kollision, einer falschen Ablage oder einer
weiteren Motion während eines gehaltenen Objekts führen. Die erste Version stoppt daher sichtbar
und verlangt eine kontrollierte Wiederherstellung.

### Ist das System für reale Roboter sicher?

Nein, nicht unverändert. Die vorgegebene Simulation plant gerade TCP-Linien und prüft keine
Kollisionen. Die Farbschwellen, die festen Arbeitsbereichsgrenzen und die Greifhöhe sind auf diese
Workcell abgestimmt. Für reale Hardware bräuchte ich unter anderem kalibrierte Sensoren,
Kollisionsprüfung, Bewegungsplanung, Sicherheitsgrenzen und ausführlichere Recovery-Logik.

## Testen und Ergebnisse

### Wie haben Sie die Koordinatentransformation getestet?

Ich habe Unit-Tests mit bekannten Kameraintrinsiken und bekannten Translationen/Quaternionen
geschrieben. Damit prüfe ich die Umrechnung von Pixel und Tiefe in Kamerakoordinaten, die
Transformation nach `world`, die Normalisierung der Quaternion sowie den Umgang mit ungültigen
Tiefenwerten.

### Welche Ergebnisse hat der vollständige Testlauf geliefert?

Im finalen Lauf meldete der Planner acht erfolgreiche Sortierungen ohne `Sorting halted`. Im
zentralen Arbeitsbereich wurden danach keine Objekte mehr erkannt. In der freien Kamerasicht waren
rote und blaue Erkennungen in den jeweils passenden Behälterbereichen sichtbar. Die Behälterwände
verdecken Teile, daher lässt sich ihre Gesamtzahl nicht aus einem einzelnen Kamerabild ablesen.

### Wie viele automatisierte Tests gibt es und was testen sie?

Sechs Erkennungstests decken Farbsegmentierung, Pixel-Tiefen-Umrechnung, Quaternion-Transformation,
ungültige Tiefen und Arbeitsbereichsfilter ab. Vier Planungstests decken Behälterzuordnung,
Positionsunterdrückung und die sichere Greifhöhenbegrenzung ab. Zusätzlich habe ich beide Images
gebaut und den vollständigen Ablauf in der MuJoCo-Simulation geprüft.

### Welche wichtige Einschränkung bleibt in der Erkennung?

Der Node liefert Positionen, aber keine Objekt-ID, Konfidenz oder Geometrieklasse. Die Ausgabe ist
auf die bekannte Workcell begrenzt; im Behälter können Objekte aus dem Kamerablick verschwinden oder
zusammenhängende Farbflächen bilden. Für eine größere Aufgabe würde ich stabile Objekt-IDs,
Konfidenzwerte und eine explizite Bin-Belegungsprüfung ergänzen.
