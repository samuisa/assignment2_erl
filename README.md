# Treasure Hunt (`treasure_hunt`)

> **Nota personale:** Questo branch contiene esclusivamente il pacchetto `treasure_hunt`, estratto tramite `git subtree` dal mio repository personale di backup (`Pedemontemarina/experimental_robotics`).

Pacchetto ROS 2 (Jazzy) per la missione autonoma di caccia al tesoro basata su **PlanSys2**, **Nav2**, **ArUco** e un servizio **Oracle** personalizzato.

## Struttura del pacchetto
- `config/`: file di configurazione (`locations.yaml`, `clues.yaml`).
- `launch/`: launch file principali (`treasure_hunt.launch.py`, `oracle.launch.py`).
- `maps/`: mappa per la navigazione (`treasure_map.yaml`, `treasure_map.pgm`).
- `pddl/`: dominio PDDL (`treasure_domain.pddl`).
- `rviz/`: configurazione RViz (`treasure_hunt.rviz`).
- `treasure_hunt/`:
  - `mission_controller.py`: controller principale della missione con PlanSys2.
  - `oracle.py`: nodo servizio per la lettura degli indizi.
  - Action nodes: `move_to_action.py`, `search_marker_action.py`, `read_clue_action.py`, `pick_key_action.py`, `claim_treasure_action.py`.

## Altri pacchetti necessari nel workspace
Per compilare ed eseguire correttamente la simulazione, nel workspace devono essere presenti anche i seguenti pacchetti:

- **`treasure_hunt_interfaces`**: definisce il servizio personalizzato `GetClue.srv`.
- **`erl1`**: simulazione Gazebo, URDF del robot, mondi SDF e modelli ArUco.
- **`ros2_navigation`**: launch file e parametri di localizzazione/navigazione (Nav2).
- **`ros_aruco_opencv`** (`aruco_opencv` / `aruco_opencv_msgs`): rilevamento dei marker ArUco tramite `aruco_tracker_autostart`.
- **`plansys_interface`**: interfaccia/supporto per PlanSys2.
- **Dipendenze ROS 2 Jazzy**: `plansys2_*` (domain_expert, problem_expert, planner, executor, lifecycle_manager), `nav2_*`.

## Compilazione e avvio
Dalla root del workspace ROS 2:

```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch treasure_hunt treasure_hunt.launch.py
