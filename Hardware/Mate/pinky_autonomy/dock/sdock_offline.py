#!/usr/bin/env python3
"""옛 이름 호환용 (2026-11-27 병합). 실제 코드: dock_offline.py --target shelf
예전 그대로의 코드는 backup_20261127/sdock_offline.py
"""
from dock_draw import draw_shelf as draw, load_csv  # noqa: F401  (예전 import 호환)
from dock_offline import main

if __name__ == '__main__':
    main(default_target='shelf')
