# ROS2 Trajectory Planner Node

Dieses Repository enthält den Code für einen ROS2 Node, der basierend auf den Vorgaben des Gait Schedulers die Fußtrajektorien (Pfadplanung) des Roboters berechnet.

## Inhalt und Zielsetzung

- **Trajektorienplanung:** Erstellen von glatten, zeitlich abgestimmten Pfaden für die Roboterfüße.
- **Integration:** Zusammenarbeit mit dem Gait Scheduler und dem MPC Controller.
- **Lehrinhalt:** Einführung in Bewegungs- und Pfadplanung in der Robotik.

## Hintergrundwissen

- **Bewegungsplanung:** Grundlagen zur Generierung von Trajektorien in kontinuierlichen Bewegungsabläufen.
- **Mathematische Modelle:** Einsatz von Spline-Interpolation oder ähnlichen Methoden zur Pfadberechnung.
- **ROS2:** Nutzung von Topics, um berechnete Trajektorien an andere Nodes zu übermitteln.

## Voraussetzungen

- Kenntnisse in ROS2 (Nodes, Topics, Parameter)
- Grundlegendes Verständnis von Mathematik und Interpolationsmethoden
- Interesse an dynamischer Bewegungssteuerung

## Aufbau des Codes

- **Abonnieren:** Empfang der Gangmuster-Informationen vom Gait Scheduler.
- **Berechnung:** Generierung der Trajektorien unter Berücksichtigung dynamischer Parameter.
- **Publizieren:** Übertragung der geplanten Fußpfade an den MPC Controller.

## Wie baue und starte ich den Container?

1. Repository klonen:
   ```bash
   git clone --recurse-submodules https://github.com/wggRobotic/ros2-trajectory-planner-node.git
   cd ros2-trajectory-planner-node
2. Docker-Image bauen:
   ```bash
   docker build -t ros2-trajectory-planner-node .
3. Container starten:
   ```bash
    docker run --rm ros2-trajectory-planner-node