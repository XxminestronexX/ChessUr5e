# Tutorial Completo da Zero: Deploy su Robot Reale (`ChessUr5e`) via Docker

Questa guida è scritta per **questo PC**, dove **ROS 2 è installato solo dentro Docker** (`ros2-jazzy-gazebo`) e non sull'host.  
Il container usa `--net=host` (vede l'UR5e in LAN e fa discovery ROS 2) e `/dev/bus/usb` (vede la RealSense D435 via USB).

---

## Passo 0 — Collegamenti fisici e sicurezza
1. Collega il cavo **Ethernet** tra questo PC e il controller UR5e (`ping <IP_UR5E>` deve rispondere).
2. Collega la **Intel RealSense D435** a una porta **USB 3.0** (`lsusb | grep Intel`).
3. Fissa in piano il marker **ArUco ID `0` (`DICT_4X4_50`, lato esatto `50 × 50 mm`)** sul bordo della scacchiera reale, nella stessa posizione rispetto ad `A1` definita in [chessboard.urdf.xacro](file:///home/giuseppe/Scrivania/ChessUr5e/src/robot_arms/urdf/chessboard.urdf.xacro).
4. Accendi l'UR5e, sblocca i freni dal teach pendant e mettilo in **Remote Control**. Tieni il **fungo E-Stop** a portata di mano.

---

## Passo 1 — Avvia il container Docker in modalità reale (senza Gazebo)
Esegui una sola volta all'inizio della sessione:
```bash
docker run -d \
  --name chess_ur5e_real \
  --net=host \
  --ipc=host \
  --privileged \
  -e DISPLAY="${DISPLAY:-:0}" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v /dev/bus/usb:/dev/bus/usb \
  -v "$(pwd)":/workspace/ChessUr5e \
  -w /workspace/ChessUr5e \
  ros2-jazzy-gazebo sleep infinity
```
*(Se il container `chess_ur5e_real` esiste già da una sessione precedente, usa semplicemente `docker start chess_ur5e_real`.)*

---

## Passo 2 — Verifica (o avvia) i driver hardware dentro Docker
Apri una shell nel container per controllare che driver UR5e, MoveIt 2, pinza Hand-E e RealSense siano attivi:
```bash
docker exec -it chess_ur5e_real bash
source /opt/ros/jazzy/setup.bash
```

1. **Se la RealSense D435 non è ancora avviata** (lanciala in un altro terminale):
   ```bash
   docker exec -it chess_ur5e_real bash -c "source /opt/ros/jazzy/setup.bash && ros2 launch realsense2_camera rs_launch.py"
   ```
2. **Controlla i topic della camera**:
   ```bash
   ros2 topic list | grep -E "image_raw|camera_info"
   ros2 topic hz /camera/camera/color/image_raw
   ros2 topic echo --once /camera/camera/color/camera_info
   ```
3. **Controlla driver UR5e (`/joint_states`)**:
   ```bash
   ros2 topic echo --once /joint_states
   ros2 topic hz /joint_states
   ```
   *(Devono apparire i 6 giunti `shoulder_pan_joint ... wrist_3_joint`.)*
4. **Controlla Action e Servizi di MoveIt 2 e Pinza Hand-E**:
   ```bash
   ros2 action list
   ros2 service list | grep -E "compute_ik|compute_cartesian_path"
   ```
   Devono comparire:
   - `/execute_trajectory`
   - `/move_action`
   - `/gripper_controller/follow_joint_trajectory`
   - `/compute_ik` e `/compute_cartesian_path`
5. **Controlla l'albero TF2**:
   ```bash
   ros2 run tf2_ros tf2_echo world tool0
   ```
   *(Esci con `Ctrl+C` e poi `exit` dalla shell del container.)*

---

## Passo 3 — Calibrazione estrinseca della camera (una volta sola dopo il montaggio)
Serve per misurare esattamente la posa 3D della RealSense rispetto al polso (`tool0`).

1. Metti l'UR5e in **Freedrive** e inquadra il marker ArUco ID `0`.
2. Dalla root del progetto su questo PC lancia:
   ```bash
   ./calibrate_camera.sh
   ```
   *(Oppure `./calibrate_camera.sh --auto` per muovere il polso automaticamente via MoveIt 2.)*
3. Sposta il polso in **15–20 pose diverse** (cambiando distanza e inclinazione roll/pitch/yaw su 2–3 assi) e premi **`[INVIO]`** ogni volta che leggi `ArUco OK ✅`.
4. Al termine, lo script salva `calibrated_camera_extrinsics.yaml` e stampa un comando `static_transform_publisher`. Lancialo in un terminale dedicato (dentro Docker):
   ```bash
   docker exec -d chess_ur5e_real bash -c \
     "source /opt/ros/jazzy/setup.bash && ros2 run tf2_ros static_transform_publisher \
      --x <X> --y <Y> --z <Z> --roll <R> --pitch <P> --yaw <YAW> \
      --frame-id tool0 --child-frame-id calibrated_camera_optical_frame"
   ```
   *(Una volta verificati i numeri, puoi inserirli in modo permanente in [robotiq_hande.urdf.xacro](file:///home/giuseppe/Scrivania/ChessUr5e/src/robot_arms/urdf/robotiq_hande.urdf.xacro) e fare `./start_real.sh -b`.)*

---

## Passo 4 — Primo avvio di ChessUr5e (velocità di sicurezza 20%)
Dalla root del progetto esegui:
```bash
./start_real.sh -f calibrated_camera_optical_frame
```
*(Se hai aggiornato l'URDF al posto del `static_transform_publisher`, basta `./start_real.sh`. Se la camera pubblica su topic diversi, aggiungi `-t <image_topic> -i <camera_info_topic>`.)*

Cosa fa [start_real.sh](file:///home/giuseppe/Scrivania/ChessUr5e/start_real.sh):
- Ricompila `src/robot_arms` nel container se necessario (forzabile con `-b`).
- Avvia [ur5e_real_chess.launch.py](file:///home/giuseppe/Scrivania/ChessUr5e/src/robot_arms/launch/ur5e_real_chess.launch.py) (`camera_board_recognition_node.py` + `stockfish_node.py` con `use_sim_time=False`).
- Apre la console di gioco `--real-robot` al **20% di velocità** (`-v 0.2`).

### Verifiche al primo giro
1. Il robot va in **Home Panoramica** e scatta la foto: controlla [latest_recognition_viz.jpg](file:///home/giuseppe/Scrivania/ChessUr5e/images/latest_recognition_viz.jpg) e:
   ```bash
   docker exec -it chess_ur5e_real bash -c "source /opt/ros/jazzy/setup.bash && ros2 topic echo --once /chessboard/detected_fen"
   ```
2. Fai una prima mossa di prova (es. sposta a mano `e2e4` e premi `[INVIO]`).
3. Se un pezzo scivola o la pinza stringe troppo, regola il margine di serraggio (default `1.5 mm`):
   ```bash
   GRIPPER_SQUEEZE_MM=2.0 ./send_move.sh --real-robot
   ```

---

## Passo 5 — Partita a regime e arresto
Quando tutto è verificato, puoi aumentare la velocità (es. `50%`):
```bash
./start_real.sh -v 0.5 -f calibrated_camera_optical_frame
```
- **Durante la partita**: muovi il pezzo del **Bianco** con le mani → premi **`[INVIO]`** → la D435 legge la mossa → **Stockfish** risponde per il **Nero** → l'UR5e esegue la contromossa.
- **Per fermare tutto a fine sessione**:
  ```bash
  ./stop_sim.sh
  ```

---

## Versione Nativa (SENZA Docker — su PC con ROS 2 installato)

Se esegui il tutto su un PC Ubuntu con ROS 2 Jazzy/Humble installato nativamente sull'host (senza Docker), usa gli script `*_native.sh`:

### Passo N0 — Setup iniziale (una volta sola)
```bash
./download_setup.sh --native
```
*(Verifica che i driver `ur_robot_driver` + MoveIt 2, pinza Hand-E e `realsense2_camera` siano installati sul sistema.)*

### Passo N1 — Avvia e verifica i driver hardware nativi
In terminali separati sull'host:
1. **Driver UR5e + MoveIt 2 + Pinza Hand-E** attivi con `use_sim_time:=false`.
2. **Driver RealSense D435**:
   ```bash
   source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
   ros2 launch realsense2_camera rs_launch.py
   ```
3. **Verifica topic, action e TF2** (direttamente dal terminale host):
   ```bash
   source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
   ros2 topic echo --once /joint_states
   ros2 topic hz /camera/camera/color/image_raw
   ros2 action list | grep -E "execute_trajectory|move_action|follow_joint_trajectory"
   ros2 service list | grep -E "compute_ik|compute_cartesian_path"
   ros2 run tf2_ros tf2_echo world tool0
   ```

### Passo N2 — Calibrazione estrinseca camera nativa
1. Metti l'UR5e in **Freedrive** e inquadra l'ArUco ID `0` (`50 × 50 mm`).
2. Lancia lo script nativo:
   ```bash
   ./calibrate_camera_native.sh
   ```
   *(Oppure `./calibrate_camera_native.sh --auto` per acquisizione automatica via MoveIt 2.)*
3. Acquisisci **15–20 pose** su più angolazioni premendo `[INVIO]`.
4. Esegui il comando `static_transform_publisher` stampato a fine calibrazione:
   ```bash
   source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
   ros2 run tf2_ros static_transform_publisher \
     --x <X> --y <Y> --z <Z> --roll <R> --pitch <P> --yaw <YAW> \
     --frame-id tool0 --child-frame-id calibrated_camera_optical_frame
   ```

### Passo N3 — Avvio di ChessUr5e nativo (velocità di sicurezza 20%)
```bash
./start_real_native.sh -f calibrated_camera_optical_frame
```
- Compila automaticamente `src/robot_arms` in `build_native/` → `install_native/` se necessario (`-b` per forzare).
- Lancia `ur5e_real_chess.launch.py` (`use_sim_time=False`) in background (log in `/tmp/real_launch_native.log`) e apre `./send_move_native.sh --real-robot`.
- Per tarare il serraggio in un altro terminale o alzare la velocità dopo il primo test:
  ```bash
  GRIPPER_SQUEEZE_MM=2.0 ./send_move_native.sh --real-robot
  ./start_real_native.sh -v 0.5 -f calibrated_camera_optical_frame
  ```
- Per fermare i nodi nativi a fine sessione: `Ctrl+C` nella console e, se restano nodi in background:
  ```bash
  pkill -f "ur5e_real_chess.launch.py|camera_board_recognition_node.py|stockfish_node.py"
  ```
