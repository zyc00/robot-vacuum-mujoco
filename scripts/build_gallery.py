"""Transcode original renders for fast web delivery and build the public gallery."""
from pathlib import Path
from PIL import Image

ROOT=Path(__file__).resolve().parents[1]
RENDERS=ROOT/'assets/maintenance_vacuum/appearance/renders'


def main():
    for name in ['hero','roller','exploded','tank','tank_open','hero_before','roller_before']:
        with Image.open(RENDERS/(name+'.png')) as image:
            image.save(RENDERS/(name+'.webp'),format='WEBP',quality=92,method=6)
    source=(ROOT/'robot_bench/render_gallery.html').read_text()
    source=source.replace('<a href="../">← 返回实时 MuJoCo</a>',
                          '<a href="https://github.com/zyc00/robot-vacuum-mujoco">GitHub 项目 ↗</a>')
    source=source.replace('../renders/','assets/maintenance_vacuum/appearance/renders/')
    (ROOT/'index.html').write_text(source)
    print('Built HTTPS gallery and seven WebP derivatives; full-resolution PNGs retained')


if __name__=='__main__':main()
