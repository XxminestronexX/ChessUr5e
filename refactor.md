# Refactoring Report — `braccio_ws` (`robot_arms`)

Questo documento confronta lo stato del workspace `/home/dav/braccio_ws` **prima** dell'intervento (codice originale) e **dopo** tutte le modifiche attuali su ROS 2 Jazzy, dettagliando architettura, rete ROS 2, riduzioni di codice, bug risolti e nuove funzionalità.

---

## 1. Riepilogo Quantitativo

| Metrica | Prima | Dopo (attuale) | Delta |
|---|---:|---:|---:|
| **Righe totali** (Python + Launch + Shell) | **7.886** | **4.233** | **-3.653 (-46,3%)** |
| **File Python duplicati tra root e `src/robot_arms/scripts/`** | 4 file identici (2.553 righe) | **0** | -100% duplicati |
| **Moduli condivisi installabili (`src/robot_arms/robot_arms/`)** | 0 | 4 moduli + `__init__.py` (678 righe) | Architettura modulare |
| **Script spawn pezzi** | 8 file (`spawn_*.py` + `spawn_utils.py`) | 1 script (`spawn_chess_pieces.py`, 106 righe) | -7 file |
| **File launch** | 7 file | 5 file | -2 file |
| **Script shell** | 8 file (Docker/Nativo duplicati) | 9 file (`_common.sh` + wrapper retrocompatibili) | Logica unificata |

---

## 2. Confronto Architetturale e Rete ROS 2

### Prima
- I nodi principali (`camera_board_recognition_node.py`, `moveit_uci_mover.py`, `stockfish_node.py`, `rotate_chessboard.py`) esistevano in **doppia copia identica** nella root del workspace e in `src/robot_arms/scripts/`.
- `spawn_utils.py` non era installato da `CMakeLists.txt`, costringendo gli script shell (`send_move*.sh`, `rotate_chessboard.sh`) a eseguire `python3 <script>.py` nella root anziché usare `ros2 run robot_arms ...`.
- La logica di cinematica (`PyKDL`, `urdf_pose_to_kdl_frame`), geometria scacchiera, gestione stato scacchiera/CAD e visione ArUco/FEN era sparsa e duplicata all'interno di file monolitici (es. `moveit_uci_mover.py` da 1.330 righe, `camera_board_recognition_node.py` da 780 righe).

### Dopo (attuale)
- **Unica sorgente installata via `ament_cmake_python`**: il pacchetto Python `robot_arms` in `src/robot_arms/robot_arms/` viene installato da `CMakeLists.txt` e importato da tutti gli eseguibili in `src/robot_arms/scripts/`.
- **Rete ROS 2 preservata al 100%** (nessun topic, servizio, action o parametro rimosso):

```mermaid
flowchart LR
    GZ["Gazebo Sim (chess_world.sdf, world=empty)"] <-->|"ros_gz_bridge: /clock, /camera/image_raw, /camera/camera_info, /world/empty/set_pose, /world/empty/remove"| ROS["ROS 2 Jazzy"]
    ROS --> CAM["camera_board_recognition_node"]
    CAM -->|"/chessboard/detected_fen, /detected_move, /aruco_pose, /detected_pose"| SF["stockfish_node"]
    CAM <-->|"srv: /chessboard_camera/snapshot_and_recognize, /detect_aruco_only"| MOVER["moveit_uci_mover"]
    SF <-->|"srv: /stockfish/compute_best_move, pub: /stockfish/best_move"| MOVER
    MOVER -->|"/chessboard/canonical_fen"| CAM
    MOVER <-->|"MoveIt2: /compute_ik, /compute_cartesian_path, /move_action, /execute_trajectory"| MG["move_group"]
    MOVER -->|"/gripper_controller/follow_joint_trajectory"| CTRL["controller_manager"]
    ROT["rotate_chessboard"] -->|"/world/empty/set_pose"| GZ
    VIS["workspace_visualizer"] -->|"/robot_workspace/pointcloud, /markers, /joint_states"| RVIZ["RViz2"]
```

| Nodo / Bridge | Topic Sottoscritti | Topic Pubblicati | Servizi / Action |
|---|---|---|---|
| `parameter_bridge` (`ros_gz_bridge`) | — | `/clock`, `/camera/image_raw`, `/camera/camera_info` | Bridge `/world/empty/set_pose`, `/world/empty/remove` |
| `camera_board_recognition_node` | `/camera/image_raw`, `/chessboard_camera/trigger`, `/chessboard/canonical_fen`, `/tf`, `/tf_static` | `/chessboard/aruco_pose`, `/chessboard/detected_pose`, `/chessboard/detected_fen`, `/chessboard/detected_move` | Espone `/chessboard_camera/snapshot_and_recognize`, `/chessboard_camera/detect_aruco_only` |
| `stockfish_node` | `/chessboard/detected_fen`, `/stockfish/human_turn_done` | `/stockfish/best_move` | Espone `/stockfish/compute_best_move` |
| `moveit_uci_mover` | `/joint_states`, `/tf`, `/tf_static` | `/chessboard/canonical_fen` | Chiama `/compute_ik`, `/compute_cartesian_path`, `/world/empty/set_pose`, `/chessboard_camera/*`, `/stockfish/compute_best_move`, `/move_action`, `/execute_trajectory`, `/gripper_controller/follow_joint_trajectory` |
| `chessboard_rotator` (`rotate_chessboard`) | — | — | Chiama `/world/empty/set_pose` |
| `robot_workspace_visualizer` | `/workspace_probe_server/*` | `/robot_workspace/pointcloud`, `/robot_workspace/markers`, `/joint_states` | Espone `/workspace_probe_server/*` |

---

## 3. Confronto Dettagliato per Modulo e File

### 3.1 Nuovi Moduli Condivisi (`src/robot_arms/robot_arms/`)

| Nuovo Modulo | Righe | Cosa sostituisce | Come funziona ora |
|---|---:|---|---|
| `board_geometry.py` | 192 | `spawn_utils.py` (184 righe) + costanti duplicate in `rotate_chessboard.py`, `moveit_uci_mover.py`, `camera_board_recognition_node.py` | Centralizza `SQUARE_SIZE = 0.05875`, `A1_X`, `A1_Y`, `ARUCO_LOCAL_*`, `BOARD_TOP_Z`, risoluzione `detected_chessboard_pose.json` (`CHESS_POSE_FILE` / `cwd` / Docker), `get_chessboard_gazebo_pose()`, `get_square_world_pose()`, `spawn_piece()` (senza `shell=True`) e `board_to_gazebo_names()` (pedoni `0..7` coerenti con lo spawn e nomi univoci anche per pedoni promossi). |
| `kinematics_utils.py` | 68 | `urdf_pose_to_kdl_frame` e `build_fk_chain`/`build_kinematic_chain` duplicati in 3 file + 4 blocchi quaternione verticali in `moveit_uci_mover.py` | Espone `urdf_pose_to_kdl_frame()`, `make_vertical_orientation(cb_yaw)` e `build_kdl_chain()` (via `subprocess.check_output(['xacro', ...])` senza `shell=True`). |
| `chess_state.py` | 195 | Metodi STL/CAD, parser UCI, mappa scacchiera e cimitero dentro `moveit_uci_mover.py` | Espone `read_stl_vertices()`, `compute_piece_gripper_cmds_from_cad()`, `uci_square_to_row_col()`, `parse_uci_sequence()` e `ChessboardState` (mappa pedoni `0..7` allineata a Gazebo, `resolve_move_plan` + `commit_move` unificati, e `CAPTURE_BOX_XY = (-0.23, -0.22)` per il deposito pezzi catturati). |
| `vision_utils.py` | 222 | Conversione immagine, intrinsics, crop/CLAHE, occupazione e riconciliazione FEN dentro `camera_board_recognition_node.py` | Espone `ros_image_to_cv2()` (rispetta `msg.step` e `rgba8`/`bgra8`), `make_camera_matrix()`, `detect_aruco_markers()`, `estimate_single_marker_pose()`, `rectify_board_image()`, `extract_visual_occupancy()` (con bounds check anti-`NaN`) e `FenReconciler`. |

---

### 3.2 Nodi, Mondo Gazebo ed Eseguibili

#### `moveit_uci_mover.py` (1.330 → 775 righe, copia root rimossa)
- **Prima**: File monolitico con logica CAD STL, parsing UCI, cinematica KDL inutilizzata (`build_fk_chain`), gestione stato duplicata tra `execute_uci_move` e `apply_human_move`, e diversi bug:
  - Collisione nel cimitero pezzi dopo l'8ª cattura (`slot_idx % 8`) e posa `(-0.32, 0.14)` prossima alla zona di singolarità/collisione sotto la base del UR5e.
  - Doppia chiamata ArUco su ogni mossa; `js_callback` ignorava `cb_yaw`; hack asincrono su `e2`; `trigger_camera_recognition` ritornava `True` con servizio offline; `error_code` MoveIt/Gripper ignorati; nomi entità inventati in `apply_human_move`.
  - Nessuna verifica di legalità FIDE sulle mosse digitate manualmente (es. `e2e5` eseguiva una cattura illegale); uscita con `quit`/`stop` che lasciava aperti Gazebo e finestra camera.
- **Dopo (attuale)**: Orchestratore MoveIt 2 modulare basato su `ChessboardState`, `board_geometry` e `kinematics_utils`. Tutti i bug sopra sono stati corretti:
  - Verifica `chess.Move.from_uci(m) in node.game_board.legal_moves` anche per le mosse manuali.
  - Deposito catture sopra la scatola cava 10×10×10 cm in `(-0.23, -0.22)` (`dst_hover_z` sopra i 10 cm di parete e rilascio per gravità senza `SetEntityPose`).
  - Uscita con `q`/`quit`/`exit`/`stop` arresta automaticamente la simulazione (`stop_sim.sh` / `pkill`), chiudendo anche la finestra POV della camera.

#### `chess_world.sdf` (80 → 132 righe)
- **Prima**: Conteneva solo luci e `ground_plane`, senza contenitore per i pezzi catturati.
- **Dopo (attuale)**: Aggiunto il modello statico `capture_box` in `(-0.23, -0.22, 1.05)` (~15 cm oltre la colonna `H` lungo `A→H`): **scatola cava senza coperchio da 10×10×10 cm** (fondo + 4 pareti da `5 mm`, cavità interna `9×9×9,5 cm`) in cui cadono per gravità i pezzi catturati.

#### `camera_board_recognition_node.py` (780 → 479 righe, copia root rimossa)
- **Prima**: Crash `ValueError` su `handle_snapshot_service` (3-tupla invece di 4 su frame mancante), deadlock su `SingleThreadedExecutor`, `confirmed_occupancy` corrotto da osservazioni rumorose, `gui_timer` che sovrascriveva l'overlay annotato e blocco della finestra OpenCV su thread secondari (schermata nera / *"Force Quit or Wait"*).
- **Dopo (attuale)**: `MultiThreadedExecutor` in un `threading.Thread(daemon=True)` + `ReentrantCallbackGroup`, loop GUI OpenCV (`cv2.namedWindow`/`imshow`/`waitKey`) confinato sul **main thread**, `_acquire_frame()` con attesa di fotogramma fresco (`latest_image_time > t_req`), ritorno costante a 4-tupla, overlay annotato visibile per 5 secondi, sincronizzazione su `/chessboard/canonical_fen` allo startup e prima di `[INVIO]`, `rectify_board_image()` ruotato di 180° (White-at-bottom) con `margin = 0.0` in `extract_visual_occupancy()` (64/64 caselle esatte) e `FenReconciler` con tie-breaker ChessQueries in Livello 1 e confronto `best_sim > prev_sim` in Livello 3.

#### `stockfish_node.py` (224 → 209 righe, copia root rimossa)
- **Prima**: Hardcodava `'b KQkq - 0 1'` per FEN parziali, poteva perdere diritti di arrocco validi, cambiava `board.turn` senza azzerare `ep_square`, non resettava `self.engine = None` su crash e ritornava `success=False` a fine partita.
- **Dopo (attuale)**: `normalize_fen_for_turn()` preserva i diritti di arrocco validi e azzera `ep_square`, `threading.Lock` su `self.engine` con auto-ripristino su eccezione, gestione pulita di scacco matto/stallo (`success=True`).

#### `rotate_chessboard.py` (219 → 166 righe, copia root rimossa)
- **Prima**: Import duplicati, client inutilizzato, loop `chess.Board` duplicato, nessuna verifica su `wait_for_service()`/`fut.result()`/`get_chessboard_gazebo_pose()`, mismatch nomi pedoni (`1..8` invece di `0..7` che faceva sparire/restare fermi i pedoni in colonna `H`), mancato cleanup su argomenti invalidi.
- **Dopo (attuale)**: Usa `board_geometry.py` (`board_to_gazebo_names` con pedoni `0..7`), valida servizio/future/posa e garantisce cleanup in `finally`.

#### `workspace_visualizer.py` (477 → 401 righe)
- **Prima**: Duplicava KDL/URDF setup, usava `float(rgb)` su campo `UINT32` in `PointCloud2`, corrompeva `self.seeds`, importava `Point` nel loop e ripubblicava 35.000 punti ogni secondo.
- **Dopo (attuale)**: Usa `kinematics_utils.py`, `int(rgb)` per `UINT32`, separa `dynamic_seeds`, pubblica una sola volta con QoS `TRANSIENT_LOCAL` e logga le eccezioni.

#### `test_pick_place_e2e4.py` (361 → 267 righe)
- **Prima**: Duplicava KDL/URDF setup, comandava corsa pinza negativa (`-0.002`), ignorava `cb_yaw` e chiamava `rclpy.shutdown()` senza guardia.
- **Dopo (attuale)**: Usa `kinematics_utils.py` e `board_geometry.py`, comanda `0.0`, allinea pinza e pezzo a `cb_yaw`, e usa `if rclpy.ok():`.

---

### 3.3 Spawner, Launch, Packaging e Script Shell

- **Spawner (`spawn_chess_pieces.py`, 106 righe)**: sostituisce 8 file (`spawn_*.py`, `spawn_utils.py`, `spawn_chessboard_full.py`) e `sim_camera_perception.py` con un unico eseguibile `--type all|pawns|rooks|knights|bishops|royalty` che genera i pedoni `0..7` e resetta `latest_fen` su `--type all`.
- **Launch (`src/robot_arms/launch/`)**: `ur5e_moveit_gazebo.launch.py` (201 → 136 righe) include `move_group.launch.py`; rimossi `ur5e_gazebo_vertical.launch.py` e `ur5e_gazebo_backup.launch.py`.
- **Package ROS 2 (`CMakeLists.txt`, `package.xml`)**: aggiunti `ament_cmake_python`, `ament_python_install_package(${PROJECT_NAME})`, installazione di `spawn_chess_pieces.py` e tutte le `<exec_depend>` reali.
- **Script Shell (`*.sh`)**: `_common.sh` (84 righe) unifica rilevamento Docker/Nativo, sourcing ROS 2, `.sim_speed_scale` e attesa controller; `start_sim.sh` e `send_move.sh` supportano entrambe le modalità (`start_sim_native.sh` e `send_move_native.sh` mantenuti come wrapper da 2 righe); `stop_sim.sh`, `rotate_chessboard.sh` e `watch_fen.sh` rilevano automaticamente Docker o Nativo.

---

## 4. Verifiche Eseguite sul Codice Attuale

1. **Build ROS 2**: `colcon build --packages-select robot_arms --symlink-install` completato con successo (`0.46s`).
2. **Sintassi**: `bash -n` su tutti gli script `*.sh` e `python3 -m py_compile` sui file Python modificati superati con exit code `0`.
3. **Verifiche funzionali & cinematiche**:
   - Coerenza su tutti i 32 pezzi tra `ChessboardState.board_state`, `board_to_gazebo_names(chess.Board())` e `spawn_chess_pieces.py` (`white_pawn_0..7`, `black_pawn_0..7`).
   - Cinematica inversa PyKDL verificata sulla `capture_box` in `(-0.23, -0.22)` a `Z = 0.210 m` e `Z = 0.145 m` (`ik_res = 0`).
   - Avvio diretto di `ros2 run robot_arms camera_board_recognition_node.py` verificato fino all'apertura della finestra OpenCV sul main thread.
   - Test unitario su `FenReconciler.reconcile()` per mossa manuale `e2e4` senza Livello 1 (`HAND-MOVED PIECE DETECTION (LEVEL 3) VERIFIED: e2e4`).
