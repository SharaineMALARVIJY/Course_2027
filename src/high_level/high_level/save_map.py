"""Sauvegarder la grille Nav2 et le graphe SLAM Toolbox sur la Pi."""

import argparse
from pathlib import Path
import shlex
import shutil
import subprocess
import sys

import rclpy
from slam_toolbox.srv import SerializePoseGraph
import yaml

from high_level.mission import Mission, map_name


def save_grid(prefix):
    subprocess.run(
        ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(prefix), '--fmt', 'pgm'],
        check=True, timeout=30,
    )
    return [Path(f'{prefix}.pgm'), Path(f'{prefix}.yaml')]


def save_graph(prefix):
    rclpy.init(args=[])
    try:
        node = rclpy.create_node('save_map_graph')
        try:
            client = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
            if not client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError('Service /slam_toolbox/serialize_map indisponible. Démarrer la cartographie.')
            future = client.call_async(SerializePoseGraph.Request(filename=str(prefix)))
            rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
            if not future.done():
                raise RuntimeError('Délai dépassé lors de la sérialisation du graphe')
            response = future.result()
            if response.result != SerializePoseGraph.Response.RESULT_SUCCESS:
                raise RuntimeError(f'Échec de la sérialisation du graphe (code {response.result})')
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
    return [Path(f'{prefix}.posegraph'), Path(f'{prefix}.data')]


def save(directory, name, formats, overwrite, invocation):
    directory.parent.mkdir(parents=True, exist_ok=True)
    try:
        directory.mkdir()
        created = True
    except FileExistsError:
        if not directory.is_dir():
            raise RuntimeError(f'Le chemin de la carte existe et ne désigne pas un dossier ({directory})') from None
        if not overwrite:
            retry = shlex.join(['ros2', 'run', 'high_level', 'save_map', *invocation, '--overwrite'])
            raise RuntimeError(
                f'La carte « {name} » existe déjà dans {directory}.\n'
                f'Pour la remplacer, ajoutez --overwrite :\n  {retry}'
            ) from None
        created = False

    staging = directory / '.save-in-progress'
    try:
        try:
            staging.mkdir()
        except FileExistsError:
            raise RuntimeError(f'Une sauvegarde est déjà en cours dans {directory}') from None

        try:
            files = []
            prefix = staging / name
            if formats in ('both', 'occupancy'):
                files.extend(save_grid(prefix))
            if formats in ('both', 'pose-graph'):
                files.extend(save_graph(prefix))
            for file in files:
                if not file.is_file():
                    raise RuntimeError(f'Fichier de sauvegarde manquant ({file.name})')
            for file in files:
                file.replace(directory / file.name)
            return [directory / file.name for file in files]
        finally:
            shutil.rmtree(staging)
    finally:
        if created and not any(directory.iterdir()):
            directory.rmdir()


def main(argv=None):
    invocation = list(sys.argv[1:] if argv is None else argv)
    parser = argparse.ArgumentParser(description='Enregistrer la carte depuis la Pi.')
    parser.add_argument('name', help='Nom de la carte')
    parser.add_argument('--mission', default='', help='Chemin de mission_parameters.yaml')
    parser.add_argument('--maps-dir', default='', help='Remplacer le dossier des cartes de la mission')
    parser.add_argument('--type', choices=('both', 'occupancy', 'pose-graph'), default='both',
                        help='Formats à enregistrer, les deux par défaut')
    parser.add_argument('--overwrite', action='store_true', help='Autoriser le remplacement')
    args = parser.parse_args(invocation)
    try:
        name = map_name(args.name)
        directory = Mission(args.mission).maps_dir(args.maps_dir) / name
        paths = save(directory, name, args.type, args.overwrite, invocation)
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError, yaml.YAMLError) as exc:
        print(exc, file=sys.stderr)
        return 1
    for path in paths:
        print(path)
    return 0
