from dataclasses import dataclass
from .source import *
@dataclass
class Piece:
    name:str
    group:str
    v:np.ndarray
    f:np.ndarray
    color:str
    volume:float
def assembly():
    data=json.loads((CACHE/'manifest.json').read_text())
    with np.load(CACHE/'mesh.npz') as d:
        return {n:Piece(n,r['group'],d[n+'v'],d[n+'f'],r['color'],r['volume']) for n,r in data.items()}
