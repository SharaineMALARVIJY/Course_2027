from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from high_level.mission import Mission
from high_level.save_map import save


class TestMission(unittest.TestCase):
    def test_paths_and_localizer(self):
        with TemporaryDirectory() as work:
            root = Path(work).resolve()
            mission_file = root / 'mission.yaml'
            mission_file.write_text('maps_dir: cartes\nmap: circuit\nlocalization: {mode: slam_toolbox}\n')
            prefix = root / 'cartes' / 'circuit' / 'circuit'
            prefix.parent.mkdir(parents=True)
            for extension in ('.yaml', '.posegraph', '.data'):
                Path(f'{prefix}{extension}').touch()
            mission = Mission(str(mission_file))
            self.assertEqual(mission.localizer(), 'slam_toolbox')
            self.assertEqual(mission.map_path('slam_toolbox'), str(prefix))
            self.assertEqual(mission.map_path('amcl'), f'{prefix}.yaml')
            self.assertEqual(mission.localizer('amcl'), 'amcl')
            Path(f'{prefix}.data').unlink()
            with self.assertRaisesRegex(ValueError, 'circuit.data'):
                mission.map_path('slam_toolbox')


class TestSave(unittest.TestCase):
    def test_refuse_overwrite_and_keep_existing_on_failure(self):
        with TemporaryDirectory() as work:
            directory = Path(work) / 'circuit'
            directory.mkdir()
            old_file = directory / 'circuit.yaml'
            old_file.write_text('carte existante')
            with self.assertRaisesRegex(RuntimeError, r'save_map circuit --overwrite'):
                save(directory, 'circuit', 'both', False, ['circuit'])

            def write_grid(prefix):
                path = prefix.with_suffix('.yaml')
                path.write_text('nouvelle carte')
                return [path]

            with patch('high_level.save_map.save_grid', side_effect=write_grid), patch(
                'high_level.save_map.save_graph', side_effect=RuntimeError('échec du graphe'),
            ):
                with self.assertRaisesRegex(RuntimeError, 'échec du graphe'):
                    save(directory, 'circuit', 'both', True, ['circuit', '--overwrite'])
            self.assertEqual(old_file.read_text(), 'carte existante')
            self.assertEqual(list(directory.iterdir()), [old_file])
