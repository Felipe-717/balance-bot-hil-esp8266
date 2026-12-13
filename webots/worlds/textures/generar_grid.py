"""Genera grid.png: 1 tile = 1 m x 1 m, líneas finas cada 0,25 m y línea marcada cada 1 m (solo numpy y zlib)."""
import struct
import zlib
from pathlib import Path

import numpy as np

SIZE = 1024  # píxeles por metro
BASE, THIN, BOLD = (56, 64, 74), (112, 126, 146), (205, 217, 230)


def build():
    p = np.arange(SIZE)
    to_thin = np.minimum(p % (SIZE // 4), SIZE // 4 - p % (SIZE // 4))  # distancia a la línea de 0,25 m
    to_bold = np.minimum(p, SIZE - p)  # distancia al borde del tile (1 m)
    image = np.empty((SIZE, SIZE, 3), np.uint8)
    image[:] = BASE
    thin = (to_thin[:, None] < 3) | (to_thin[None, :] < 3)
    bold = (to_bold[:, None] < 7) | (to_bold[None, :] < 7)
    image[thin] = THIN
    image[bold] = BOLD
    return image


def write_png(path, image):
    rows = b"".join(b"\x00" + row.tobytes() for row in image)
    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))
    header = struct.pack(">IIBBBBB", image.shape[1], image.shape[0], 8, 2, 0, 0, 0)
    Path(path).write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header)
                           + chunk(b"IDAT", zlib.compress(rows, 9)) + chunk(b"IEND", b""))


if __name__ == "__main__":
    write_png(Path(__file__).with_name("grid.png"), build())
