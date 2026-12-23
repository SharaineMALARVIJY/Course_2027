#!/usr/bin/env python3
"""Lancer la calibration intrinsèque ROS d’une caméra avec un damier."""

import argparse
import math
import os


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cases', type=int, nargs=2, default=(9, 7),
                        metavar=('COLONNES', 'LIGNES'), help='Nombre de cases, 9 7 par défaut')
    parser.add_argument('--largeur-mm', type=float, required=True,
                        help='Largeur mesurée du damier en mm, hors bordure blanche')
    parser.add_argument('--camera', default='/camera_pi/camera',
                        help='Préfixe des topics et du service de la caméra')
    args = parser.parse_args()
    colonnes, lignes = args.cases
    if min(colonnes, lignes) < 3 or not math.isfinite(args.largeur_mm) or args.largeur_mm <= 0:
        parser.error('Indiquer au moins 3 × 3 cases et une largeur positive.')
    taille_case = args.largeur_mm / colonnes / 1000
    camera = args.camera.rstrip('/')
    if not camera:
        parser.error('Indiquer le préfixe de la caméra.')
    os.execvp('ros2', [
        'ros2', 'run', 'camera_calibration', 'cameracalibrator',
        '--size', f'{colonnes - 1}x{lignes - 1}', '--square', str(taille_case),
        '--ros-args', '-r', f'image:={camera}/image_raw',
        '-r', f'camera/set_camera_info:={camera}/set_camera_info',
    ])


if __name__ == '__main__':
    main()
