# Mappatura Chiusura Pinza Robotiq Hand-E da CAD (`0..255`)

Questo documento riporta i valori di chiusura della pinza **Robotiq Hand-E** calcolati automaticamente dai modelli CAD (`src/robot_arms/meshes/scacchi/*_fide.stl`) in `src/robot_arms/scripts/moveit_uci_mover.py`.

## Convenzione di controllo

- **Range comando**: intero `0..255`
  - `0` = pinza tutta aperta (`50 mm` di apertura totale, corsa singolo jaw `0.025 m`)
  - `255` = pinza tutta chiusa (`0 mm` di apertura totale, corsa singolo jaw `0.000 m`)
- **Formule di conversione**:
  - $\text{cmd} = \text{round}\left(255 \times \left(1 - \frac{w_{\text{mm}}}{50.0}\right)\right)$
  - $\text{stroke\_m} = 0.025 \times \left(1 - \frac{\text{cmd}}{255.0}\right)$

## Tabella valori per pezzo

Le larghezze sono estratte dalla sezione trasversale del file `.stl` alla quota di presa `Z_grasp ± 3 mm`:

| Pezzo | Tipo | Mesh CAD | Quota presa `Z` | Larghezza sezione | Comando pinza (`0..255`) | Corsa jaw (`m`) |
|---|---|---|---|---|---|---|
| **Pedone** (Pawn) | `p` | `pedone_fide.stl` | `24 mm` (`±8 mm` fascia polpastrelli) | `~15.45 mm` | `176` | `0.00775` |
| **Torre** (Rook) | `r` | `torre_fide.stl` | `30 mm` | `~14.18 mm` | `183` | `0.00706` |
| **Cavallo** (Knight) | `n` | `cavallo_fide.stl` | `32 mm` | `~17.11 mm` (asse ganasce Y) | `168` | `0.00853` |
| **Alfiere** (Bishop) | `b` | `alfiere_fide.stl` | `38 mm` | `~17.65 mm` | `165` | `0.00882` |
| **Regina** (Queen) | `q` | `regina_fide.stl` | `45 mm` | `~12.24 mm` | `193` | `0.00608` |
| **Re** (King) | `k` | `re_fide.stl` | `50 mm` | `~13.17 mm` | `188` | `0.00657` |

## Applicazione in simulazione

- Prima dell'approccio e al rilascio del pezzo, la pinza viene impostata a `0` (tutta aperta).
- Durante la presa in `pick_and_place_piece()`, `moveit_uci_mover.py` applica automaticamente `self.piece_gripper_cmds[ptype]` corrispondente al pezzo coinvolto nella mossa.
