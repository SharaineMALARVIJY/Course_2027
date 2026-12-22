"""Réglages de mission et chemins des cartes sur la machine qui les charge."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml


LOCALIZERS = ('amcl', 'slam_toolbox', 'external')
MAP_EXTENSIONS = ('.yaml', '.yml', '.posegraph', '.data')


def map_name(value):
    if (not isinstance(value, str) or not value.strip() or '/' in value or value.startswith('~')
            or value in ('.', '..') or Path(value).suffix in MAP_EXTENSIONS):
        raise ValueError('Le nom de carte doit être un nom de dossier simple, sans extension de carte')
    return value


class Mission:
    def __init__(self, filename=''):
        self.config_dir = Path(get_package_share_directory('high_level')) / 'config'
        self.path = Path(filename).expanduser().resolve() if filename else (
            self.config_dir / 'mission_parameters.yaml'
        )
        self.config = yaml.safe_load(self.path.read_text())
        if not isinstance(self.config, dict):
            raise ValueError(f'La mission doit être un bloc YAML ({self.path})')
        self.use_sim_time = self.config.get('use_sim_time', False)
        if type(self.use_sim_time) is not bool:
            raise ValueError('use_sim_time doit être un booléen')

    def resolve(self, value):
        if not isinstance(value, str) or not value.strip():
            raise ValueError('Indiquer un chemin non vide dans la mission')
        return (self.path.parent / Path(value).expanduser()).resolve()

    def section(self, *keys):
        section = self.config
        for key in keys:
            section = section.get(key, {})
            if not isinstance(section, dict):
                raise ValueError(f'{".".join(keys)} doit être un bloc YAML')
        return section

    def maps_dir(self, override=''):
        if override:
            return Path(override).expanduser().resolve()
        return self.resolve(self.config.get('maps_dir', '~/ros2_ws/maps'))

    def params_file(self, default, *section, override=''):
        if override:
            path = Path(override).expanduser().resolve()
        else:
            value = self.section(*section).get('params_file')
            path = self.resolve(value) if value else self.config_dir / default
        if not path.is_file():
            raise ValueError(f'Fichier de paramètres introuvable ({path})')
        return str(path)

    def localizer(self, override='', map_override=''):
        mode = override or self.section('localization').get('mode', 'external')
        if mode not in LOCALIZERS:
            raise ValueError(f'Localiseur inconnu ({mode}). Choisir amcl, slam_toolbox ou external.')
        # Conserver le raccourci historique navigation.launch.py map:=/chemin/carte.yaml.
        if not override and map_override and mode == 'external':
            return 'amcl'
        return mode

    def map_path(self, mode, override=''):
        value = override or self.config.get('map')
        if not isinstance(value, str) or not value.strip():
            raise ValueError('Indiquer une carte avec map:=NOM ou dans la mission')
        path = Path(value).expanduser()
        if path.name == value and path.suffix not in MAP_EXTENSIONS:
            name = map_name(value)
            path = self.maps_dir() / name / name
            if mode == 'amcl':
                path = path.parent / f'{name}.yaml'
        else:
            path = path.resolve() if override else self.resolve(value)

        if mode == 'amcl':
            if path.suffix not in ('.yaml', '.yml') or not path.is_file():
                raise ValueError(f'YAML de carte AMCL introuvable ({path})')
        else:
            if path.suffix in ('.posegraph', '.data'):
                path = path.with_suffix('')
            for extension in ('.posegraph', '.data'):
                if not Path(f'{path}{extension}').is_file():
                    raise ValueError(f'Fichier du graphe SLAM Toolbox introuvable ({path}{extension})')
        return str(path)
