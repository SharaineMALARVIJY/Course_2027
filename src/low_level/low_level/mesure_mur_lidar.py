#!/usr/bin/env python3
"""Mesurer un mur au lidar et comparer les capteurs, voiture immobile."""

import argparse
from itertools import combinations
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, LaserScan, Range
from tf2_ros import Buffer, TransformException, TransformListener


def pose(buffer, base_frame, frame):
    tf = buffer.lookup_transform(base_frame, frame, Time()).transform
    p, q = tf.translation, tf.rotation
    return np.array([p.x, p.y, p.z]), Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()


def points_du_mur(scan, rotation, sens, distance, marge):
    ranges = np.asarray(scan.ranges, dtype=float)
    indices = np.flatnonzero(
        np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    )
    angles = scan.angle_min + indices * scan.angle_increment
    points = np.column_stack((np.cos(angles), np.sin(angles))) * ranges[indices, None]
    points = points @ rotation[:2, :2].T
    x = points[:, 0] * sens
    # Un secteur large garde les côtés du mur lorsque le châssis masque le milieu.
    return points[(np.abs(x - distance) <= marge) & (np.abs(points[:, 1]) <= 1.75 * x)]


def ajuster_mur(points, sens, tolerance=0.035):
    if len(points) < 10:
        raise ValueError('Trop peu de points lidar dans le secteur à la distance attendue')
    # Ajuster des droites candidates à des points espacés, puis affiner sur les inliers.
    points = points[np.argsort(points[:, 1])]
    candidats = points[np.linspace(0, len(points) - 1, min(18, len(points)), dtype=int)]
    meilleur = np.zeros(len(points), dtype=bool)
    for a, b in combinations(candidats, 2):
        direction = b - a
        longueur = np.linalg.norm(direction)
        if longueur < 0.20:
            continue
        normale = np.array([direction[1], -direction[0]]) / longueur
        if abs(normale[0]) < math.cos(math.radians(25)):
            continue
        residus = (points - a) @ normale
        inliers = np.abs(residus) <= tolerance
        if inliers.sum() > meilleur.sum():
            meilleur = inliers
    if meilleur.sum() < max(10, len(points) * 0.45):
        raise ValueError('Mur mal isolé : vérifier le secteur, la distance et les obstacles')
    support = points[meilleur]
    centre = support.mean(axis=0)
    _, _, vh = np.linalg.svd(support - centre, full_matrices=False)
    normale = vh[-1]
    if normale[0] * sens < 0:
        normale *= -1
    if np.ptp(support @ vh[0]) < 0.20:
        raise ValueError('Segment de mur visible trop court (moins de 20 cm)')
    distance = float(centre @ normale)
    dispersion = float(np.sqrt(np.mean((support @ normale - distance) ** 2)))
    return normale, distance, dispersion, int(meilleur.sum())


def abscisse_camera(normale, distance, position_cible, rotation, y_camera):
    """Abscisse de l’objectif à partir d’un point caméra sur le mur vertical."""
    cible_relative = (rotation @ position_cible)[:2]
    return (distance - normale @ cible_relative - normale[1] * y_camera) / normale[0]


def verifier_sonar(noeud, normale, distance, mesures, base_frame):
    if len(mesures) < 5:
        raise ValueError('Moins de cinq mesures /range valides reçues')
    origine, rotation = pose(noeud.tf, base_frame, mesures[-1].header.frame_id)
    direction = rotation[:2, 0]
    if normale @ direction < math.cos(math.radians(10)):
        raise ValueError('Mettre le mur à moins de 10° de la normale au faisceau sonar')
    reference = (distance - normale @ origine[:2]) / (normale @ direction)
    valeurs = [m.range for m in mesures]
    mediane = float(np.median(valeurs))
    bruit = float(np.std(valeurs, ddof=1))
    print(f'Sonar, médiane de {len(valeurs)} mesures : {mediane:.3f} m (écart-type {bruit:.3f} m)')
    print(f'Distance attendue depuis sonar_link : {reference:.3f} m')
    print(f'Écart sonar − lidar : {1000 * (mediane - reference):+.0f} mm (pose du sonar supposée)')


def verifier_camera(noeud, args, normale, distance):
    import cv2
    from cv_bridge import CvBridge

    info, image = noeud.info, noeud.image
    if info is None or image is None:
        raise ValueError('Image ou camera_info absent. Vérifier les topics caméra.')
    if info.header.frame_id != image.header.frame_id:
        raise ValueError('Les repères de image_raw et camera_info doivent correspondre.')
    if info.k[0] <= 0 or (info.width, info.height) != (image.width, image.height):
        raise ValueError('Calibrer les intrinsics pour la résolution de l’image reçue.')
    if info.distortion_model not in ('plumb_bob', 'rational_polynomial'):
        raise ValueError(f'Modèle de distorsion non pris en charge : {info.distortion_model}')

    gris = CvBridge().imgmsg_to_cv2(image, desired_encoding='mono8')
    colonnes, lignes = args.damier
    ok, coins = cv2.findChessboardCornersSB(gris, (colonnes, lignes))
    if not ok:
        raise ValueError('Damier introuvable. Garder la mire fixe et visible dans l’image.')
    points = np.zeros((colonnes * lignes, 3), dtype=np.float64)
    points[:, :2] = np.mgrid[:colonnes, :lignes].T.reshape(-1, 2) * args.camera
    k = np.asarray(info.k).reshape(3, 3)
    d = np.asarray(info.d)
    ok, rvec, tvec = cv2.solvePnP(points, coins, k, d)
    if not ok:
        raise ValueError('Impossible d’estimer la pose du damier')
    proj, _ = cv2.projectPoints(points, rvec, tvec, k, d)
    erreur = np.sqrt(np.mean(np.sum((proj - coins) ** 2, axis=2)))
    if erreur > 1.0:
        raise ValueError(f'Erreur de reprojection du damier trop élevée ({erreur:.2f} px)')

    origine, rotation = pose(noeud.tf, args.base_frame, info.header.frame_id)
    rotation_cible, _ = cv2.Rodrigues(rvec)
    normale_cible = rotation @ rotation_cible[:, 2]
    alignement = abs(normale @ normale_cible[:2])
    if alignement < math.cos(math.radians(7)):
        raise ValueError('Le damier doit être à plat sur le mur vertical. Vérifier aussi la TF caméra.')
    centre_cible = rotation_cible @ points.mean(axis=0) + tvec[:, 0]
    x = abscisse_camera(normale, distance, centre_cible, rotation, origine[1])
    print(f'Caméra, x estimé dans {args.base_frame} : {x:.3f} m (profil : {origine[0]:.3f} m)')
    print(f'Recul derrière le lidar : {noeud.origine_lidar[0] - x:+.3f} m')
    print(f'Reprojection du damier : {erreur:.2f} px, orientation caméra et y conservés')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cote', choices=('avant', 'arriere'), default='avant')
    parser.add_argument('--distance', type=float, required=True,
                        help='Ordre de grandeur de la distance lidar → mur en mètres')
    parser.add_argument('--sonar', action='store_true', help='Comparer avec /range')
    parser.add_argument('--camera', type=float, metavar='TAILLE_CASE_M',
                        help='Estimer x avec un damier plaqué au mur et la taille réelle des cases')
    parser.add_argument('--damier', type=int, nargs=2, default=(8, 6), metavar=('COLONNES', 'LIGNES'),
                        help='Nombre de coins intérieurs (8 6 par défaut)')
    parser.add_argument('--base-frame', default='base_link')
    parser.add_argument('--image-topic', default='/camera_pi/camera/image_raw')
    parser.add_argument('--info-topic', default='/camera_pi/camera/camera_info')
    args = parser.parse_args()
    if not math.isfinite(args.distance) or args.distance <= 0.05:
        parser.error('--distance doit être supérieure à 0,05 m')
    if args.camera is not None and (args.cote != 'avant' or not math.isfinite(args.camera)
                                    or args.camera <= 0.0 or min(args.damier) < 3):
        parser.error('--camera demande un mur avant, une taille positive et un damier valide')

    rclpy.init(args=[])
    noeud = rclpy.create_node('mesure_mur_lidar')
    noeud.tf = Buffer()
    listener = TransformListener(noeud.tf, noeud)
    noeud.origine_lidar = noeud.info = noeud.image = None
    echantillons, mesures = [], []
    sens = 1 if args.cote == 'avant' else -1

    def scan_recu(scan):
        try:
            origine, rotation = pose(noeud.tf, args.base_frame, scan.header.frame_id)
        except TransformException:
            return
        noeud.origine_lidar = origine
        echantillons.append(points_du_mur(scan, rotation, sens, args.distance, 0.35))

    noeud.create_subscription(LaserScan, '/scan', scan_recu, qos_profile_sensor_data)
    if args.sonar:
        noeud.create_subscription(
            Range, '/range', lambda msg: mesures.append(msg)
            if math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range else None,
            qos_profile_sensor_data,
        )
    if args.camera is not None:
        noeud.create_subscription(Image, args.image_topic,
                                  lambda msg: setattr(noeud, 'image', msg), qos_profile_sensor_data)
        noeud.create_subscription(CameraInfo, args.info_topic,
                                  lambda msg: setattr(noeud, 'info', msg), qos_profile_sensor_data)

    try:
        fin = time.monotonic() + 8.0
        while rclpy.ok() and time.monotonic() < fin:
            rclpy.spin_once(noeud, timeout_sec=0.1)
            if (len(echantillons) >= 20 and (not args.sonar or len(mesures) >= 5)
                    and (args.camera is None or (noeud.info is not None and noeud.image is not None))):
                break
        if len(echantillons) < 20:
            raise ValueError('Moins de vingt scans avec leur TF reçus. Vérifier /scan et /tf_static.')
        normale, distance_lidar, dispersion, combien = ajuster_mur(np.concatenate(echantillons), sens)
        distance_base = distance_lidar + normale @ noeud.origine_lidar[:2]
        angle = math.degrees(math.atan2(sens * normale[1], sens * normale[0]))
        print(f'Mur : {distance_lidar:.3f} m du lidar, désalignement {angle:+.1f}°')
        print(f'Ajustement : {combien} points, résidu orthogonal RMS {1000 * dispersion:.0f} mm')
        if args.sonar:
            verifier_sonar(noeud, normale, distance_base, mesures, args.base_frame)
        if args.camera is not None:
            verifier_camera(noeud, args, normale, distance_base)
    except (ValueError, TransformException, ImportError) as exc:
        print(f'Mesure impossible : {exc}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        del listener
        noeud.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
