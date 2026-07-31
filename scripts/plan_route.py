#!/usr/bin/env python3
"""Rota planla, dışa aktar ve görselleştir. Simülasyon veya araç gerektirmez.

Örnek:
    python scripts/plan_route.py
    python scripts/plan_route.py --field examples/field_px4_sitl.json --out output
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from noflyzone.planner import HSS


def main():
    parser = argparse.ArgumentParser(description="İHA rota planlayıcı")
    parser.add_argument("--field", default=None,
                        help="Alan tanımı JSON'u (plan_parser çıktısı). "
                             "Verilmezse yerleşik varsayılan alan kullanılır.")
    parser.add_argument("--out", default="output",
                        help="Üretilen rota dosyalarının yazılacağı dizin")
    parser.add_argument("--buffer", type=float, default=0.0001,
                        help="Yasaklı bölgelere eklenecek emniyet payı (derece)")
    parser.add_argument("--no-plot", action="store_true",
                        help="Görselleştirmeyi atla")
    args = parser.parse_args()

    hss = HSS(json_file=args.field, output_dir=args.out, buffer_size=args.buffer)
    hss.plan_route()

    if not args.no_plot:
        hss.visualize_route()


if __name__ == "__main__":
    main()
