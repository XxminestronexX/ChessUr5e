"""
Calcolo automatico del comando di chiusura pinza Robotiq Hand-E [0..255]
a partire dai modelli CAD (*.stl) dei pezzi FIDE, con margine di serraggio
configurabile e supporto per proiezione direzionale su pezzi non assialsimmetrici (cavallo).
"""
import math
import os
import struct
import numpy as np

DEFAULT_SQUEEZE_MARGIN_MM = 1.5

MESH_FILES = {
    'pawn':   'pedone_fide.stl',
    'rook':   'torre_fide.stl',
    'knight': 'cavallo_fide.stl',
    'bishop': 'alfiere_fide.stl',
    'queen':  'regina_fide.stl',
    'king':   're_fide.stl',
}

FALLBACK_WIDTHS_MM = {
    'pawn':   15.45,
    'rook':   14.18,
    'knight': 17.11,
    'bishop': 17.65,
    'queen':  12.24,
    'king':   13.17,
}


def load_squeeze_margin_mm(squeeze_margin_mm: float = None) -> float:
    """Legge il margine di serraggio [mm] da argomento o env GRIPPER_SQUEEZE_MM (range 0.0..5.0 mm)."""
    if squeeze_margin_mm is None:
        raw = os.environ.get('GRIPPER_SQUEEZE_MM')
        if raw is not None:
            try:
                squeeze_margin_mm = float(raw)
            except ValueError:
                squeeze_margin_mm = DEFAULT_SQUEEZE_MARGIN_MM
        else:
            squeeze_margin_mm = DEFAULT_SQUEEZE_MARGIN_MM
    return max(0.0, min(5.0, float(squeeze_margin_mm)))


def width_mm_to_gripper_cmd(width_mm: float, squeeze_margin_mm: float = None) -> int:
    """Converte la larghezza del pezzo [mm] in comando Robotiq Hand-E [0..255] applicando il margine di serraggio."""
    margin = load_squeeze_margin_mm(squeeze_margin_mm)
    effective_width_mm = max(0.0, float(width_mm) - margin)
    cmd = int(round(255.0 * (1.0 - effective_width_mm / 50.0)))
    return max(0, min(255, cmd))


def read_stl_vertices(path: str) -> np.ndarray:
    """Legge i vertici da un file STL binario o ASCII (coordinate in mm)."""
    with open(path, 'rb') as f:
        f.read(80)
        count_bytes = f.read(4)
        if len(count_bytes) < 4:
            raise ValueError(f"STL non valido: {path}")
        n_tris = struct.unpack('<I', count_bytes)[0]
        f.seek(0, os.SEEK_END)
        if f.tell() == 84 + n_tris * 50:
            f.seek(84)
            data = np.fromfile(f, dtype=np.dtype([
                ('normal', '<3f4'), ('v1', '<3f4'), ('v2', '<3f4'), ('v3', '<3f4'), ('attr', '<u2'),
            ]), count=n_tris)
            return np.vstack([data['v1'], data['v2'], data['v3']])
        f.seek(0)
        pts = []
        for line in f:
            s = line.decode('utf-8', errors='ignore').strip()
            if s.startswith('vertex '):
                parts = s.split()
                pts.append([float(parts[1]), float(parts[2]), float(parts[3])])
        return np.array(pts, dtype=np.float32)


def _find_meshes_dir(project_root: str = None) -> str | None:
    if project_root is None:
        project_root = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', '..'))

    candidate_dirs = [
        os.path.join(project_root, 'src', 'robot_arms', 'meshes', 'scacchi'),
        os.path.join(os.getcwd(), 'src', 'robot_arms', 'meshes', 'scacchi'),
        '/workspace/ChessUr5e/src/robot_arms/meshes/scacchi',
    ]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidate_dirs.append(os.path.join(get_package_share_directory('robot_arms'), 'meshes', 'scacchi'))
    except Exception:
        pass
    return next((d for d in candidate_dirs if os.path.isdir(d)), None)


def compute_piece_width_at_angle(
    ptype: str,
    grasp_height_m: float = 0.030,
    rel_yaw_rad: float = 0.0,
    project_root: str = None,
) -> float:
    """
    Calcola la larghezza [mm] della sezione del pezzo alla quota di presa lungo l'asse di chiusura
    delle ganasce. Per rel_yaw_rad=0.0 corrisponde all'asse Y del pezzo (ganasce allineate alla scacchiera).
    """
    meshes_dir = _find_meshes_dir(project_root)
    fname = MESH_FILES.get(ptype)
    if meshes_dir is None or fname is None:
        return FALLBACK_WIDTHS_MM.get(ptype, 15.0)

    fpath = os.path.join(meshes_dir, fname)
    if not os.path.exists(fpath):
        return FALLBACK_WIDTHS_MM.get(ptype, 15.0)

    try:
        verts = read_stl_vertices(fpath)
        gz_mm = grasp_height_m * 1000.0
        # Il pedone ha un collo stretto a 24mm (8mm) ma collare/corpo a 15.45mm nella fascia ±8mm dei polpastrelli
        z_margin = 8.0 if ptype == 'pawn' else 3.0
        mask = (verts[:, 2] >= gz_mm - z_margin) & (verts[:, 2] <= gz_mm + z_margin)
        vg = verts[mask] if np.any(mask) else verts
        if ptype == 'knight':
            proj = vg[:, 0] * math.sin(rel_yaw_rad) + vg[:, 1] * math.cos(rel_yaw_rad)
            return float(proj.max() - proj.min())
        dx = float(vg[:, 0].max() - vg[:, 0].min())
        dy = float(vg[:, 1].max() - vg[:, 1].min())
        return max(dx, dy)
    except Exception:
        return FALLBACK_WIDTHS_MM.get(ptype, 15.0)


def get_piece_gripper_cmd(
    ptype: str,
    grasp_height_m: float = 0.030,
    rel_yaw_rad: float = 0.0,
    squeeze_margin_mm: float = None,
    project_root: str = None,
) -> int:
    """Restituisce il comando pinza [0..255] per un pezzo dato l'angolo relativo rispetto alle ganasce."""
    width_mm = compute_piece_width_at_angle(
        ptype,
        grasp_height_m=grasp_height_m,
        rel_yaw_rad=rel_yaw_rad,
        project_root=project_root,
    )
    return width_mm_to_gripper_cmd(width_mm, squeeze_margin_mm=squeeze_margin_mm)


def compute_piece_gripper_cmds_from_cad(
    grasp_heights_m: dict,
    project_root: str = None,
    squeeze_margin_mm: float = None,
) -> dict[str, int]:
    """
    Calcola dal CAD (*.stl) la chiusura della pinza Robotiq Hand-E (0=tutta aperta 50mm, 255=tutta chiusa 0mm)
    alla quota di presa di ciascun pezzo, applicando `squeeze_margin_mm` (default 1.5 mm).
    """
    margin = load_squeeze_margin_mm(squeeze_margin_mm)
    return {
        ptype: get_piece_gripper_cmd(
            ptype,
            grasp_height_m=grasp_heights_m.get(ptype, 0.030),
            rel_yaw_rad=0.0,
            squeeze_margin_mm=margin,
            project_root=project_root,
        )
        for ptype in MESH_FILES
    }
