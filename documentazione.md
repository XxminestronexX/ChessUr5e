# Documentazione Tecnica Completa — ChessUr5e (`braccio_ws` / `robot_arms`)

---

## 1. Panoramica del Progetto

**ChessUr5e** è un sistema robotico end-to-end basato su **ROS 2 Jazzy** (con fallback Humble negli script), **MoveIt 2**, **Gazebo Sim**, **Intel RealSense D435** (simulata), **ChessQueries (ViT-L/14 + DETR)** e **Stockfish 16**, che consente a un braccio industriale **Universal Robots UR5e** equipaggiato con pinza parallela **Robotiq Hand-E** di giocare una partita completa a scacchi contro un avversario umano o tramite comandi UCI simulati.

### Flusso Operativo End-to-End
1. **Avvio e Spawn (`start_sim.sh` → `ur5e_moveit_gazebo.launch.py` → `spawn_chess_pieces.py`)**:
   - Avvia Gazebo Sim con il mondo `chess_world.sdf` (che include la **scatola cava 10×10×10 cm** `capture_box` per i pezzi catturati), spawna il robot `ur5e_robot` e la scacchiera `chessboard` con marker **ArUco ID 0**, attiva `ros_gz_bridge`, i controller `ros2_control`, `move_group` (MoveIt 2), il nodo di visione `camera_board_recognition_node.py` e il motore `stockfish_node.py`.
   - Posiziona tutti i 32 pezzi FIDE (`white_pawn_0..7`, `black_pawn_0..7`, torri, cavalli, alfieri, regine e re) sulle rispettive caselle.
2. **Calibrazione Iniziale & Mappatura ArUco (`moveit_uci_mover.py`)**:
   - Porta il braccio nella posa aerea di ispezione, legge il marker **ArUco ID 0** tramite `/chessboard_camera/detect_aruco_only`, si allinea ortogonalmente alla scacchiera (Visual Servoing) e scatta la prima fotografia con `/chessboard_camera/snapshot_and_recognize`.
3. **Turno Umano (Visione Real-Time o Comando UCI)**:
   - **Modalità Visione (`[INVIO]`)**: il robot torna in posa panoramica, fotografa la scacchiera, **ChessQueries** + `FenReconciler` identificano la mossa legale eseguita e aggiornano `ChessboardState`.
   - **Modalità Simulata (`e2e4`, `c4d5`, ecc.)**: `moveit_uci_mover.py` valida la legalità FIDE su `game_board`, poi esegue pick & place 100% verticale (inclusi arrocco, en-passant, promozione e catture con deposito per gravità nella `capture_box`).
4. **Turno Robot (`stockfish_node.py` → `moveit_uci_mover.py`)**:
   - `stockfish_node.py` riceve il FEN da `/chessboard/detected_fen` e, su chiamata `/stockfish/compute_best_move`, calcola la miglior mossa del Nero con Stockfish 16 (`UCI_Elo` configurabile) e il robot la esegue fisicamente.

---

## 2. Rete ROS 2 e Collegamenti tra File

### 2.1 Topologia della Rete

```mermaid
flowchart LR
    GZ["Gazebo Sim\n(worlds/chess_world.sdf, world='empty')"]
    BR["ros_gz_bridge/parameter_bridge\n(launch/ur5e_moveit_gazebo.launch.py)"]
    RSP["robot_state_publisher\n(urdf/uclv_right_ur5e.urdf.xacro)"]
    CM["controller_manager\n(config/ros2_controllers.yaml)"]
    MG["move_group\n(launch/move_group.launch.py)"]
    CAM["camera_board_recognition_node\n(scripts/camera_board_recognition_node.py)"]
    SF["stockfish_node\n(scripts/stockfish_node.py)"]
    MOVER["moveit_uci_chess_mover\n(scripts/moveit_uci_mover.py)"]
    ROT["chessboard_rotator\n(scripts/rotate_chessboard.py)"]
    VIS["robot_workspace_visualizer\n(scripts/workspace_visualizer.py)"]
    RVIZ["RViz2\n(rviz/*.rviz)"]

    GZ <-->|"gz.msgs <-> ROS2"| BR
    BR -->|"/clock, /camera/image_raw, /camera/camera_info"| CAM
    BR -->|"/clock"| MOVER
    BR -->|"/clock"| MG
    RSP -->|"/robot_description, /tf_static"| MG
    RSP -->|"/tf, /tf_static"| CAM
    RSP -->|"/tf, /tf_static"| MOVER
    CM -->|"/joint_states"| MOVER
    CM -->|"/joint_states"| RSP
    MOVER <-->|"/compute_ik, /compute_cartesian_path, /move_action, /execute_trajectory"| MG
    MOVER -->|"/gripper_controller/follow_joint_trajectory"| CM
    MOVER -->|"/world/empty/set_pose"| BR
    MOVER -->|"/chessboard/canonical_fen"| CAM
    CAM <-->|"/chessboard_camera/snapshot_and_recognize, /detect_aruco_only"| MOVER
    CAM -->|"/chessboard/detected_fen, /detected_move, /aruco_pose, /detected_pose"| SF
    SF <-->|"/stockfish/compute_best_move, /stockfish/best_move"| MOVER
    ROT -->|"/world/empty/set_pose"| BR
    VIS -->|"/robot_workspace/pointcloud, /markers, /joint_states"| RVIZ
```

### 2.2 Sequence Diagram del Turno di Gioco

```mermaid
sequenceDiagram
    participant U as Utente (send_move.sh)
    participant M as moveit_uci_mover.py
    participant C as camera_board_recognition_node.py
    participant S as stockfish_node.py
    participant G as MoveIt2 + Gazebo

    U->>M: Inserisce mossa (es. "c4d5" o [INVIO])
    alt Input manuale UCI
        M->>M: Verifica mossa in game_board.legal_moves
        M->>C: srv /chessboard_camera/detect_aruco_only
        M->>G: Cattura (se presente) -> rilascio in capture_box (-0.23, -0.22)
        M->>G: Pick & Place verticale src -> dst
        M->>C: pub /chessboard/canonical_fen
    end
    M->>C: srv /chessboard_camera/snapshot_and_recognize
    C->>C: Rettifca 644x644 + ChessQueries + FenReconciler
    C-->>S: pub /chessboard/detected_fen
    C-->>M: resp "{det_move}|{fen}"
    U->>M: [INVIO] per turno Stockfish
    M->>S: srv /stockfish/compute_best_move
    S-->>M: resp best_move (es. "e7e5")
    M->>G: Esegue contromossa Stockfish
```

### 2.3 Mappa Dettagliata di Topic, Servizi, Action e Parametri

| Canale ROS 2 | Tipo (`msg`/`srv`/`action`) | Produttore / Server (File) | Consumatore / Client (File) | Scopo |
|---|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | `parameter_bridge` (`ur5e_moveit_gazebo.launch.py`) | Tutti i nodi con `use_sim_time=True` | Sincronizzazione tempo simulato Gazebo |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | `parameter_bridge` ← Gazebo D435 | `camera_board_recognition_node.py` | Stream RGB dalla telecamera sul polso |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | `parameter_bridge` ← Gazebo D435 | *(disponibile su bus ROS 2)* | Metadati camera Gazebo |
| `/joint_states` | `sensor_msgs/msg/JointState` | `joint_state_broadcaster` (`ros2_controllers.yaml`) | `robot_state_publisher`, `moveit_uci_mover.py`, `test_pick_place_e2e4.py` | Posizioni giunti UR5e + Hand-E |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | `robot_state_publisher` | `camera_board_recognition_node.py`, `moveit_uci_mover.py`, `move_group` | Cinematica `world → ... → hande_tcp_link / hande_camera_link` |
| `/chessboard/canonical_fen` | `std_msgs/msg/String` | `moveit_uci_mover.py` | `camera_board_recognition_node.py` | Sincronizza il FEN canonico dopo mosse simulate |
| `/chessboard/detected_fen` | `std_msgs/msg/String` | `camera_board_recognition_node.py` | `stockfish_node.py`, `watch_fen.sh` | FEN riconosciuto da ChessQueries + `FenReconciler` |
| `/chessboard/detected_move` | `std_msgs/msg/String` | `camera_board_recognition_node.py` | *(monitoraggio esterno)* | Ultima mossa UCI dedotta dalla visione |
| `/chessboard/aruco_pose` | `geometry_msgs/msg/PoseStamped` | `camera_board_recognition_node.py` | *(monitoraggio/RViz)* | Posa 3D del marker ArUco ID 0 nel frame `world` |
| `/chessboard/detected_pose` | `geometry_msgs/msg/PoseStamped` | `camera_board_recognition_node.py` | *(monitoraggio/RViz)* | Posa 3D stimata del centro scacchiera nel frame `world` |
| `/chessboard_camera/trigger` | `std_msgs/msg/Empty` | *(CLI manuale)* | `camera_board_recognition_node.py` | Trigger asincrono riconoscimento |
| `/stockfish/human_turn_done` | `std_msgs/msg/Empty` | *(CLI manuale)* | `stockfish_node.py` | Trigger asincrono calcolo Stockfish |
| `/stockfish/best_move` | `std_msgs/msg/String` | `stockfish_node.py` | *(monitoraggio/CLI)* | Miglior mossa UCI calcolata |
| `/chessboard_camera/snapshot_and_recognize` | `std_srvs/srv/Trigger` | `camera_board_recognition_node.py` | `moveit_uci_mover.py` | Scatta, stima ArUco, riconosce FEN e risponde `"{det_move}\|{fen}"` |
| `/chessboard_camera/detect_aruco_only` | `std_srvs/srv/Trigger` | `camera_board_recognition_node.py` | `moveit_uci_mover.py` | Rileva solo ArUco ID 0 e aggiorna `detected_chessboard_pose.json` |
| `/stockfish/compute_best_move` | `std_srvs/srv/Trigger` | `stockfish_node.py` | `moveit_uci_mover.py` | Calcola la miglior mossa UCI per `robot_color` |
| `/world/empty/set_pose` | `ros_gz_interfaces/srv/SetEntityPose` | `parameter_bridge` → Gazebo | `moveit_uci_mover.py`, `rotate_chessboard.py`, `test_pick_place_e2e4.py` | Riposiziona entità in Gazebo durante presa/rilascio/rotazione |
| `/world/empty/remove` | `ros_gz_interfaces/srv/DeleteEntity` | `parameter_bridge` → Gazebo | *(disponibile per rimozione entità)* | Rimozione entità in Gazebo |
| `/compute_ik`, `/compute_cartesian_path` | `moveit_msgs/srv/*` | `move_group` | `moveit_uci_mover.py` | IK e traiettorie cartesiane verticali |
| `/move_action`, `/execute_trajectory` | `moveit_msgs/action/*` | `move_group` | `moveit_uci_mover.py` | Pianificazione OMPL ed esecuzione traiettorie |
| `/gripper_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | `controller_manager` | `moveit_uci_mover.py`, `test_pick_place_e2e4.py` | Apertura/chiusura dita Robotiq Hand-E |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | `controller_manager` | `move_group`, `test_pick_place_e2e4.py` | Controllo traiettoria 6 giunti UR5e |
| `/robot_workspace/pointcloud`, `/markers`, `/workspace_probe_server/*` | `PointCloud2`, `MarkerArray`, `InteractiveMarker` | `workspace_visualizer.py` | `rviz2` (`workspace_view.rviz`) | Analisi visiva raggiungibilità |

---

## 3. Guida ai Comandi Principali

### 3.1 Setup & Build
```bash
# Setup dipendenze e pesi ChessQueries (sceglie Docker o Nativo)
./download_setup.sh            # menu interattivo
./download_setup.sh --docker   # ambiente Docker
./download_setup.sh --native   # installazione nativa Ubuntu/ROS 2

# Build manuale del pacchetto ROS 2
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot_arms --symlink-install
source install/setup.bash
```

### 3.2 Avvio, Gioco, Controllo e Arresto
```bash
# 1. Avvio simulazione completa (Gazebo + MoveIt2 + Camera + Stockfish + Spawn 32 pezzi + Console)
./start_sim.sh                 # Modalità Docker (default), ELO=2000, velocità=1.0
./start_sim.sh --native        # Modalità Nativa (equivalente a ./start_sim_native.sh)
./start_sim.sh -d 1500 -v 0.5  # Imposta ELO Stockfish=1500 e velocità robot=50%
./start_sim_native.sh -d 2500 -v 1.2

# 2. Invio mosse / Console interattiva (in un altro terminale o automatico dopo start_sim)
./send_move.sh                 # Console interattiva (Docker)
./send_move_native.sh          # Console interattiva (Nativo)
./send_move.sh e2e4            # Mossa singola da CLI
./send_move.sh "e2e4 e7e5 g1f3 b8c6"  # Sequenza di mosse
./send_move.sh rotate 25       # Ruota scacchiera e pezzi di +25 gradi

# Comandi dentro la console interattiva di send_move:
#   [INVIO]      -> scatta foto con D435, riconosce mossa umana, poi chiede [INVIO] per Stockfish
#   e2e4 / c4d5  -> esegue mossa simulata (validata FIDE) + turno Stockfish
#   rotate -30   -> ruota scacchiera e pezzi attivi di -30°
#   q / quit / stop / exit -> chiude nodo, finestra camera e arresta la simulazione

# 3. Rotazione scacchiera standalone
./rotate_chessboard.sh 30      # Ruota di +30° (auto-rileva Docker o Nativo)

# 4. Monitor FEN live a terminale
./watch_fen.sh                 # Stampa scacchiera ASCII e FEN in tempo reale

# 5. Arresto completo simulazione (Gazebo, MoveIt, Camera, Stockfish)
./stop_sim.sh                  # Auto-rileva Docker o Nativo
```

### 3.3 Comandi `ros2 launch` e `ros2 run` Diretti
```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash

# Launch completi
ros2 launch robot_arms ur5e_moveit_gazebo.launch.py elo:=2000
ros2 launch robot_arms ur5e_gazebo.launch.py
ros2 launch robot_arms move_group.launch.py
ros2 launch robot_arms ur5e_description.launch.py
ros2 launch robot_arms ur5e_workspace.launch.py

# Singoli nodi / script
ros2 run robot_arms camera_board_recognition_node.py
ros2 run robot_arms stockfish_node.py --ros-args -p elo:=2000 -p robot_color:=black
ros2 run robot_arms moveit_uci_mover.py
ros2 run robot_arms spawn_chess_pieces.py --type all   # all|pawns|rooks|knights|bishops|royalty
ros2 run robot_arms rotate_chessboard.py 25
ros2 run robot_arms workspace_visualizer.py
```

---

## 4. Documentazione Dettagliata File per File

### 4.1 Script Shell nella Root (`/home/dav/braccio_ws/`)

- **[`_common.sh`](file:///home/dav/braccio_ws/_common.sh)** (84 righe)
  - **Scopo**: Libreria shell condivisa da tutti gli script `.sh`.
  - **Funzioni**: `detect_mode()` (rileva `--native`/`--docker` o presenza del container `chess_ur5e_sim`), `source_ros_env()` (carica `/opt/ros/jazzy` o `humble` + `install/setup.bash`), `load_speed_scale()` (legge `.sim_speed_scale`), `wait_for_controllers()` (polling fino a 40s su `arm_controller` e `gripper_controller`).
  - **Collegamenti**: Inclusa via `source` da `start_sim.sh`, `send_move.sh`, `stop_sim.sh`, `rotate_chessboard.sh`, `watch_fen.sh`.

- **[`start_sim.sh`](file:///home/dav/braccio_ws/start_sim.sh)** (142 righe) e **[`start_sim_native.sh`](file:///home/dav/braccio_ws/start_sim_native.sh)** (2 righe)
  - **Scopo**: Avvia l'intera simulazione (Docker di default, `--native` per esecuzione locale). `start_sim_native.sh` è un wrapper retrocompatibile (`exec .../start_sim.sh --native "$@"`).
  - **Cosa fa**: Valida `-d <elo>` (`1320..3190`) e `-v <speed>` (`0.1..5.0`), salva `.sim_speed_scale`, lancia `ur5e_moveit_gazebo.launch.py`, attende i controller `ros2_control`, spawna i 32 pezzi con `ros2 run robot_arms spawn_chess_pieces.py --type all` e infine lancia `send_move.sh`.

- **[`send_move.sh`](file:///home/dav/braccio_ws/send_move.sh)** (42 righe) e **[`send_move_native.sh`](file:///home/dav/braccio_ws/send_move_native.sh)** (2 righe)
  - **Scopo**: Avvia `ros2 run robot_arms moveit_uci_mover.py` (o `rotate_chessboard.py` se il primo argomento è `rotate`) propagando `ROBOT_SPEED_SCALE`.

- **[`stop_sim.sh`](file:///home/dav/braccio_ws/stop_sim.sh)** (32 righe)
  - **Scopo**: Ferma il container `chess_ur5e_sim` (in Docker) oppure termina tutti i processi ROS 2/Gazebo nativi (`gz sim`, `move_group`, `camera_board_recognition_node`, `stockfish_node`, `parameter_bridge`, `robot_state_publisher`, `rviz2`).

- **[`rotate_chessboard.sh`](file:///home/dav/braccio_ws/rotate_chessboard.sh)** (30 righe)
  - **Scopo**: Wrapper CLI che esegue `ros2 run robot_arms rotate_chessboard.py` in Docker o Nativo.

- **[`watch_fen.sh`](file:///home/dav/braccio_ws/watch_fen.sh)** (70 righe)
  - **Scopo**: Sottoscrive `/chessboard/detected_fen` (in Docker o Nativo) e aggiorna a terminale la scacchiera ASCII + stringa FEN.

- **[`download_setup.sh`](file:///home/dav/braccio_ws/download_setup.sh)** (187 righe)
  - **Scopo**: Script di provisioning iniziale (`--docker` o `--native`): installa `stockfish`, pacchetti ROS 2 (`moveit`, `ros-gz-*`, `ros2-control`, ecc.), PyTorch CPU, `timm`, `safetensors`, `python-chess`, scarica il checkpoint `chessqueries-vitl-644-safetensors-fp16-r1.safetensors` in `checkpoints/release/` ed esegue `colcon build`.

---

### 4.2 Pacchetto Python Condiviso (`src/robot_arms/robot_arms/`)

- **[`__init__.py`](file:///home/dav/braccio_ws/src/robot_arms/robot_arms/__init__.py)** (1 riga): Marca `robot_arms` come package Python installabile via `ament_cmake_python`.
- **[`board_geometry.py`](file:///home/dav/braccio_ws/src/robot_arms/robot_arms/board_geometry.py)** (192 righe)
  - **Scopo**: Fonte unica della geometria della scacchiera, del collegamento a `detected_chessboard_pose.json` e dello spawn in Gazebo.
  - **Simboli chiave**: `SQUARE_SIZE = 0.05875`, `A1_X = 0.21290`, `A1_Y = 0.21745`, `ARUCO_LOCAL_X/Y/Z`, `BOARD_TOP_Z = 0.0112`, `resolve_pose_json_path()`, `get_chessboard_gazebo_pose()`, `get_chessboard_world_pose()`, `get_aruco_world_pose()`, `get_photo_shoot_world_pose()`, `get_square_world_pose()`, `square_pose_from_board_center()`, `board_to_gazebo_names()` (pedoni `0..7` + gestione univoca pezzi promossi), `spawn_piece()`.
  - **Usato da**: `spawn_chess_pieces.py`, `rotate_chessboard.py`, `moveit_uci_mover.py`, `camera_board_recognition_node.py`, `test_pick_place_e2e4.py`.
- **[`kinematics_utils.py`](file:///home/dav/braccio_ws/src/robot_arms/robot_arms/kinematics_utils.py)** (68 righe)
  - **Scopo**: Utilità cinematiche condivise su `PyKDL` e `URDF`.
  - **Simboli chiave**: `urdf_pose_to_kdl_frame()`, `make_vertical_orientation(cb_yaw)`, `build_kdl_chain()` (genera la catena KDL `world → tool0 + tcp_z_offset` via `xacro`).
  - **Usato da**: `moveit_uci_mover.py`, `workspace_visualizer.py`, `test_pick_place_e2e4.py`.
- **[`chess_state.py`](file:///home/dav/braccio_ws/src/robot_arms/robot_arms/chess_state.py)** (195 righe)
  - **Scopo**: Stato logico-fisico della partita e calcolo aperture pinza da CAD.
  - **Simboli chiave**: `read_stl_vertices()`, `compute_piece_gripper_cmds_from_cad()`, `uci_square_to_row_col()`, `parse_uci_sequence()`, classe `ChessboardState` (`init_standard_map` con pedoni `0..7`, `CAPTURE_BOX_XY = (-0.23, -0.22)`, `get_capture_deposit_slot()`, `resolve_move_plan()`, `commit_move()`).
  - **Usato da**: `moveit_uci_mover.py`.
- **[`vision_utils.py`](file:///home/dav/braccio_ws/src/robot_arms/robot_arms/vision_utils.py)** (222 righe)
  - **Scopo**: Pipeline di elaborazione immagine e riconciliazione FEN.
  - **Simboli chiave**: `ros_image_to_cv2()`, `make_camera_matrix()`, `detect_aruco_markers()`, `estimate_single_marker_pose()`, `rectify_board_image()` (warp 644×644 ruotato 180° in prospettiva White-at-bottom + CLAHE LAB), `extract_visual_occupancy()` (`margin = 0.0`, deviazione standard centrale 30×30 px per casella, soglia `std > 8.0`), `FenReconciler` (matching a 3 stadi per mosse robot e mosse fatte a mano: occupazione fisica con tie-breaker ChessQueries, similarità `best_sim > prev_sim`, recovery turno opposto).
  - **Usato da**: `camera_board_recognition_node.py`.

---

### 4.3 Nodi ed Eseguibili (`src/robot_arms/scripts/` e Root)

- **[`camera_board_recognition_node.py`](file:///home/dav/braccio_ws/src/robot_arms/scripts/camera_board_recognition_node.py)** (479 righe)
  - **Nodo**: `camera_board_recognition_node`.
  - **Funzionamento**: Carica il modello `Predictor` (`chessqueries/models/predictor.py`) dal checkpoint ViT-L/14; usa `MultiThreadedExecutor` in thread in background per non bloccare mai le callback di `/camera/image_raw` mentre il **main thread** gestisce la finestra GUI OpenCV; rileva ArUco ID 0, calcola le pose 3D via TF2 (`world → hande_camera_link`), aggiorna `detected_chessboard_pose.json`, salva snapshot in `images/` e root (`latest_chessboard_snapshot.jpg`, `latest_chessboard_crop.jpg`, `latest_recognition_viz.jpg`), esegue inferenza + `FenReconciler` e pubblica FEN/mossa/pose.

- **[`stockfish_node.py`](file:///home/dav/braccio_ws/src/robot_arms/scripts/stockfish_node.py)** (209 righe)
  - **Nodo**: `stockfish_node`.
  - **Funzionamento**: Avvia Stockfish UCI (`SimpleEngine.popen_uci`) con `UCI_LimitStrength=True` e `UCI_Elo` (parametro `elo`, default `2000`); normalizza il FEN in ingresso preservando i diritti di arrocco validi (`normalize_fen_for_turn`), protegge l'engine con `threading.Lock` e auto-ripristino in caso di crash, gestisce fine partita e restituisce la miglior mossa UCI su `/stockfish/compute_best_move` e `/stockfish/best_move`.

- **[`moveit_uci_mover.py`](file:///home/dav/braccio_ws/src/robot_arms/scripts/moveit_uci_mover.py)** (775 righe)
  - **Nodo**: `moveit_uci_chess_mover`.
  - **Funzionamento**: Esegue calibrazione iniziale ArUco, validazione FIDE delle mosse (sia da visione sia da tastiera), cicli completi di pick & place 100% verticali tramite MoveIt 2 (`/compute_cartesian_path` con fallback IK + OMPL `/move_action`), gestione catture con rilascio per gravità sopra `capture_box`, arrocco, en-passant, tracking del pezzo trasportato in `js_callback` via `SetEntityPose`, rotazione live via `ChessboardRotator`, e chiusura pulita della simulazione su `quit`/`stop`.

- **[`rotate_chessboard.py`](file:///home/dav/braccio_ws/src/robot_arms/scripts/rotate_chessboard.py)** (166 righe)
  - **Nodo**: `chessboard_rotator`.
  - **Funzionamento**: Legge la posa attuale della scacchiera da Gazebo, ruota la scacchiera e tutti i pezzi attivi (ricavati da `board_state`, `game_board` o `latest_fen` tramite `board_to_gazebo_names`) chiamando `/world/empty/set_pose`, e stampa le nuove coordinate attese del marker ArUco.

- **[`spawn_chess_pieces.py`](file:///home/dav/braccio_ws/src/robot_arms/scripts/spawn_chess_pieces.py)** (106 righe)
  - **Funzionamento**: Genera via `xacro` (`urdf/chess_piece.urdf.xacro`) e spawna in Gazebo tramite `ros_gz_sim create` tutti i 32 pezzi FIDE (pedoni `0..7`, torri/cavalli/alfieri `1..2`, regine, re) e resetta `latest_fen` a `chess.STARTING_FEN`. Supporta `--type all|pawns|rooks|knights|bishops|royalty`.

- **[`workspace_visualizer.py`](file:///home/dav/braccio_ws/src/robot_arms/scripts/workspace_visualizer.py)** (401 righe)
  - **Nodo**: `robot_workspace_visualizer`.
  - **Funzionamento**: Genera una `PointCloud2` di raggiungibilità FK 3D, verifica l'IK verticale su tutte le 64 caselle pubblicando `MarkerArray` (QoS `TRANSIENT_LOCAL`), e fornisce un `InteractiveMarker` in RViz2 per testare l'IK in tempo reale pubblicando su `/joint_states`.

- **[`test_pick_place_e2e4.py`](file:///home/dav/braccio_ws/test_pick_place_e2e4.py)** (267 righe)
  - **Nodo**: `test_pick_place_e2e4`.
  - **Funzionamento**: Script standalone di test per eseguire la singola mossa `e2e4` (`white_pawn_4`) direttamente tramite `PyKDL` e `FollowJointTrajectory` senza passare da MoveIt 2.
  - **Comando**: `python3 test_pick_place_e2e4.py` (con simulazione Gazebo attiva).

---

### 4.4 Launch File (`src/robot_arms/launch/`)

| File | Righe | Cosa avvia | Collegamenti |
|---|---:|---|---|
| [`ur5e_moveit_gazebo.launch.py`](file:///home/dav/braccio_ws/src/robot_arms/launch/ur5e_moveit_gazebo.launch.py) | 136 | Launch principale: Gazebo (`chess_world.sdf`), `robot_state_publisher`, spawn `ur5e_robot` & `chessboard`, `parameter_bridge`, controller (`joint_state_broadcaster`, `arm_controller`, `gripper_controller`), `move_group.launch.py`, `camera_board_recognition_node.py`, `stockfish_node.py` (argomento `elo`). | Invocato da `start_sim.sh` |
| [`move_group.launch.py`](file:///home/dav/braccio_ws/src/robot_arms/launch/move_group.launch.py) | 78 | Nodo `move_group` di MoveIt 2 con URDF, SRDF, `kinematics.yaml`, `joint_limits.yaml`, `moveit_controllers.yaml` e pipeline OMPL. | Incluso in `ur5e_moveit_gazebo.launch.py` |
| [`ur5e_gazebo.launch.py`](file:///home/dav/braccio_ws/src/robot_arms/launch/ur5e_gazebo.launch.py) | 103 | Solo Gazebo (`empty.sdf`) + robot + scacchiera + controller + bridge `/clock` e `/world/empty/set_pose` (senza MoveIt/Camera/Stockfish). | Utile per test basso livello (es. `test_pick_place_e2e4.py`) |
| [`ur5e_description.launch.py`](file:///home/dav/braccio_ws/src/robot_arms/launch/ur5e_description.launch.py) | 160 | `robot_state_publisher` + `joint_state_publisher_gui` + `rviz2` (`view_robot.rviz`) per ispezione modello URDF. | Standalone |
| [`ur5e_workspace.launch.py`](file:///home/dav/braccio_ws/src/robot_arms/launch/ur5e_workspace.launch.py) | 84 | `robot_state_publisher` + `workspace_visualizer.py` + `rviz2` (`workspace_view.rviz`). | Analisi raggiungibilità |

---

### 4.5 Descrizioni URDF/Xacro, Mondo Gazebo, Config e Asset

- **Mondo Gazebo**:
  - [`worlds/chess_world.sdf`](file:///home/dav/braccio_ws/src/robot_arms/worlds/chess_world.sdf) (132 righe): Definisce `<world name="empty">`, plugin Gazebo (`Physics`, `UserCommands`, `SceneBroadcaster`, `Contact`, `Sensors` con `ogre2`), luci, `ground_plane` e la scatola cava senza coperchio **`capture_box`** (`10×10×10 cm`, spessore `5 mm`, posa `(-0.23, -0.22, 1.05)`).
- **URDF / Xacro (`src/robot_arms/urdf/`)**:
  - `uclv_right_ur5e.urdf.xacro`: Modello principale del braccio destro UR5e montato a `(-0.188189, 0.13575, 0.556631)` con orientamento `(3*pi/4, 0, -pi/2)` + pinza `robotiq_hande.urdf.xacro` + plugin `ros2_control` Gazebo.
  - `robotiq_hande.urdf.xacro`: Pinza parallela Robotiq Hand-E, link TCP `hande_tcp_link` e sensore camera RGB `hande_camera_link` (`/camera/image_raw`).
  - `uclv_left_ur5e.urdf.xacro`, `uclv_dual_ur5e.urdf.xacro`: Varianti sinistro e dual-arm del setup UCLV.
  - `chessboard.urdf.xacro`: Scacchiera 51×51 cm (`chessboard.obj` / `materials/textures/aruco_0.png`) con frame `aruco_marker_link` e `a1_square_link`.
  - `chess_piece.urdf.xacro`: Template parametrico (`mesh_name`, `color_rgba`, `piece_type`) per generare i 32 pezzi FIDE dalle mesh STL in `meshes/scacchi/`.
- **Configurazione (`src/robot_arms/config/`)**:
  - `ros2_controllers.yaml`: Frequenza e controller `joint_state_broadcaster`, `arm_controller` (`JointTrajectoryController` 6 giunti UR5e), `gripper_controller` (`hande_left_finger_joint`).
  - `moveit/{ur5e.srdf, kinematics.yaml, joint_limits.yaml, moveit_controllers.yaml, ompl_planning.yaml}`: Configurazione semantica, KDL kinematics, limiti e planner OMPL di MoveIt 2.
  - `ur5e/{joint_limits.yaml, physical_parameters.yaml, visual_parameters.yaml}`, `gripper/hande_parameters.yaml`, `uclv_right_ur5e_kinematics.yaml`, `uclv_left_ur5e_kinematics,yaml`: Parametri fisici/cinematici UR5e e Hand-E.
- **Packaging & Build (`src/robot_arms/`)**:
  - [`CMakeLists.txt`](file:///home/dav/braccio_ws/src/robot_arms/CMakeLists.txt): Compila/installa il package `ament_cmake` + `ament_cmake_python`, il modulo Python `robot_arms/`, tutti gli eseguibili in `scripts/` e le directory `launch`, `config`, `urdf`, `meshes`, `rviz`, `materials`, `worlds`.
  - [`package.xml`](file:///home/dav/braccio_ws/src/robot_arms/package.xml): Metadati pacchetto `robot_arms` e dipendenze ROS 2 (`rclpy`, `moveit_msgs`, `ros_gz_*`, `control_msgs`, `tf2_ros`, `xacro`, ecc.).
- **AI, Modelli, Dati e Documentazione Ausiliaria**:
  - `chessqueries/`: Libreria di visione AI (ViT-L/14 + DETR, `models/predictor.py`, `data/`, `viz/`, `metrics/`).
  - `checkpoints/release/chessqueries-vitl-644-safetensors-fp16-r1.safetensors`: Pesi principali del modello ChessQueries usati da `camera_board_recognition_node.py`.
  - `src/robot_arms/models/chessq_lite/`: Modello leggero alternativo (`cq-vit-s-644`).
  - `detected_chessboard_pose.json`: Stato persistente condiviso tra visione, spawner e mover (`detected`, `aruco`, `chessboard`, `latest_fen`).
  - `images/` e `latest_*.jpg`: Snapshot e visualizzazioni salvate da `camera_board_recognition_node.py`.
  - [`README.md`](file:///home/dav/braccio_ws/README.md), [`CHECKPOINT_README.md`](file:///home/dav/braccio_ws/CHECKPOINT_README.md), [`GRIPPER_CAD_MAPPING.md`](file:///home/dav/braccio_ws/GRIPPER_CAD_MAPPING.md), [`refactor.md`](file:///home/dav/braccio_ws/refactor.md): Guide utente, note sul mapping CAD della pinza e report dettagliato del refactoring.
