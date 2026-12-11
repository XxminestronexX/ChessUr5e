# Mappatura Chiusura Pinza Robotiq Hand-E da CAD (`0..255`)

Questo documento riporta i valori di chiusura della pinza **Robotiq Hand-E** calcolati automaticamente dai modelli CAD (`src/robot_arms/meshes/scacchi/*_fide.stl`) in `src/robot_arms/scripts/control/gripper_cad.py`.

## Convenzione di controllo

- **Range comando**: intero `0..255`
  - `0` = pinza tutta aperta (`50 mm` di apertura totale, corsa singolo jaw `0.025 m`)
  - `255` = pinza tutta chiusa (`0 mm` di apertura totale, corsa singolo jaw `0.000 m`)
- **Margine di serraggio (`squeeze_margin_mm`)**:
  - Default `1.5 mm` (configurabile via env `GRIPPER_SQUEEZE_MM`, range `0.0..5.0 mm`), sottratto alla larghezza CAD prima del calcolo del comando (`w_eff = max(0, w_cad - squeeze_margin_mm)`) per garantire precarico ed evitare scivolamenti su robot reale/Gazebo.
- **Formule di conversione**:
  - $\text{cmd} = \text{round}\left(255 \times \left(1 - \frac{w_{\text{eff}}}{50.0}\right)\right)$
  - $\text{stroke\_m} = 0.025 \times \left(1 - \frac{\text{cmd}}{255.0}\right)$

## Tabella valori per pezzo

Le larghezze sono estratte dalla sezione trasversale del file `.stl` alla quota di presa `Z_grasp ± 3 mm` (valori comando con `squeeze_margin_mm = 1.5 mm`):

| Pezzo | Tipo | Mesh CAD | Quota presa `Z` | Larghezza CAD | Comando pinza (`0..255`, margine `1.5 mm`) |
|---|---|---|---|---|---|
| **Pedone** (Pawn) | `p` | `pedone_fide.stl` | `24 mm` (`±8 mm` fascia polpastrelli) | `~15.45 mm` | `184` |
| **Torre** (Rook) | `r` | `torre_fide.stl` | `30 mm` | `~14.18 mm` | `190` |
| **Cavallo** (Knight) | `n` | `cavallo_fide.stl` | `32 mm` | `~17.11 mm` (`24.28 mm` a `90°`) | `175` (`139` a `90°`) |
| **Alfiere** (Bishop) | `b` | `alfiere_fide.stl` | `38 mm` | `~17.65 mm` | `173` |
| **Regina** (Queen) | `q` | `regina_fide.stl` | `45 mm` | `~12.24 mm` | `200` |
| **Re** (King) | `k` | `re_fide.stl` | `50 mm` | `~13.17 mm` | `196` |

## Applicazione in simulazione

- Prima dell'approccio e al rilascio del pezzo, la pinza viene impostata a `0` (tutta aperta).
- Durante la presa in `pick_and_place_piece()`, `moveit_uci_mover.py` applica automaticamente `self.piece_gripper_cmds[ptype]` corrispondente al pezzo coinvolto nella mossa.
