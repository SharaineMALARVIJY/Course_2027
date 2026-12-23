"""Chargement des profils ROS et mise à jour ciblée du YAML STM32."""

import os
from pathlib import Path
from stat import S_IMODE
import tempfile

from ament_index_python.packages import get_package_share_directory
from rclpy.parameter import Parameter, parameter_dict_from_yaml_file
import yaml
from yaml.nodes import MappingNode, ScalarNode


ECHELLE_PROFIL = 1_000_000
# Le récepteur accepte jusqu'à huit chiffres décimaux par champ numérique.
PROFIL_MAX_TRANSMISSIBLE = 99_999_999 / ECHELLE_PROFIL
ASSERVISSEMENT_DEFAUT = {
    'anticipation_max': 0.04,
    'anticipation_facteur': 0.16,
    'integrale_max_avant': 1.0,
    'integrale_max_arriere': 0.30,
    'frein': 1.0,
}
OFFSETS_DIRECTION = ('direction_offset_avant_deg', 'direction_offset_arriere_deg')


# Valeurs par défaut des champs omis. Le profil de démarrage embarqué à restaurer
# est lu dans default_stm32.yaml par le bridge.
PROFIL_DEFAUT = {
    'nom_affiche': '--CoVAPSy 2026--',
    'kp_avant': 0.050,
    'kp_arriere': 0.050,
    'ti_avant': 0.4,
    'ti_arriere': 0.2,
    'direction_centre_deg': 0,
    'angle_max_gauche_deg': 25.0,
    'angle_max_droite_deg': -25.0,
    'direction_offset_avant_deg': -2.5,
    'direction_offset_arriere_deg': -8.1,
    'direction_gauche_deg': 30,
    'direction_droite_deg': -30,
    'watchdog_ms': 2000,
    'fourche_filtre_us': 20,
    'sonar_actif': False,
    'telemetrie_debug': False,
    'pwm_min_av_us': 1545,
    'pwm_max_av_us': 1850,
    'pwm_min_ar_us': 1370,
    'pwm_max_ar_us': 1065,
    'pwm_seuil_armement_ar_us': 1425,
    **ASSERVISSEMENT_DEFAUT,
}


def type_profil_valide(nom, valeur):
    if nom in OFFSETS_DIRECTION:
        return type(valeur) in (int, float)
    return type(valeur) is type(PROFIL_DEFAUT[nom])


def chemin_profil(nom_profil, fichier_profil=''):
    """Résoudre le YAML installé ou le fichier source désigné pour la calibration."""
    nom = nom_profil.lower()
    if not nom or Path(nom).name != nom or nom in ('.', '..'):
        raise ValueError(f"Nom de profil invalide : {nom_profil!r}")
    fichier = (Path(fichier_profil).expanduser() if fichier_profil else
               Path(get_package_share_directory('low_level')) / 'config' / f'{nom}.yaml')
    if fichier.name.lower() != f'{nom}.yaml':
        raise ValueError('Le nom du fichier YAML doit correspondre au profil actif')
    if not fichier.is_file():
        raise FileNotFoundError(f"Profil {nom_profil!r} introuvable : {fichier}")
    # En symlink-install, la calibration doit modifier le YAML source.
    return fichier.resolve()


def charger_profil(nom_profil):
    """Lire les paramètres ROS et appliquer les valeurs par défaut."""
    fichier = chemin_profil(nom_profil)
    parametres = parameter_dict_from_yaml_file(str(fichier), target_nodes=['bridge_stm32'])
    valeurs = {nom: Parameter.from_parameter_msg(champ).value for nom, champ in parametres.items()}
    for champ in ('angle_max_gauche_deg', 'angle_max_droite_deg'):
        if type(valeurs.get(champ)) is int:
            valeurs[champ] = float(valeurs[champ])
    return {nom: valeurs.get(nom, defaut) for nom, defaut in PROFIL_DEFAUT.items()}


def entree_yaml(mapping, nom):
    if not isinstance(mapping, MappingNode):
        raise ValueError(f'Bloc YAML manquant avant {nom}')
    correspondances = [(cle, valeur) for cle, valeur in mapping.value
                       if isinstance(cle, ScalarNode) and cle.value == nom]
    if len(correspondances) > 1:
        raise ValueError(f'Clé YAML dupliquée : {nom}')
    return correspondances[0][1] if correspondances else None


def yaml_avec_parametre(texte, champ, valeur_numerique):
    """Mettre à jour une valeur numérique en conservant la mise en forme du profil."""
    document = yaml.compose(texte, Loader=yaml.SafeLoader)
    noeud = entree_yaml(document, 'bridge_stm32')
    parametres = entree_yaml(noeud, 'ros__parameters')
    valeur = entree_yaml(parametres, champ)
    if valeur is not None:
        if not isinstance(valeur, ScalarNode) or valeur.tag not in ('tag:yaml.org,2002:int', 'tag:yaml.org,2002:float'):
            raise ValueError(f'{champ} doit être un nombre dans le YAML')
        debut, fin = valeur.start_mark.index, valeur.end_mark.index
        actuel = yaml.safe_load(texte[debut:fin])
        if type(actuel) is type(valeur_numerique) and actuel == valeur_numerique:
            return texte
        return texte[:debut] + str(valeur_numerique) + texte[fin:]
    if parametres.flow_style:
        index = parametres.end_mark.index - 1
        separateur = ', ' if parametres.value and not texte[:index].rstrip().endswith(',') else ''
        return texte[:index] + f'{separateur}{champ}: {valeur_numerique}' + texte[index:]
    premiere_cle, _ = parametres.value[0]
    index = premiere_cle.start_mark.index - premiere_cle.start_mark.column
    ligne = ' ' * premiere_cle.start_mark.column + f'{champ}: {valeur_numerique}'
    fin_ligne = '\r\n' if '\r\n' in texte else '\n'
    return texte[:index] + ligne + fin_ligne + texte[index:]


def lire_yaml(chemin):
    return chemin.read_bytes().decode('utf-8')


def ecrire_parametres_profil(chemin, avant, parametres):
    if lire_yaml(chemin) != avant:
        raise ValueError('Le profil YAML a été modifié pendant la calibration')
    apres = avant
    for champ, valeur_numerique in parametres.items():
        apres = yaml_avec_parametre(apres, champ, valeur_numerique)
    if apres == avant:
        return avant
    with tempfile.NamedTemporaryFile(
        mode='w', encoding='utf-8', newline='', dir=chemin.parent, delete=False
    ) as fichier:
        temporaire = Path(fichier.name)
        try:
            fichier.write(apres)
            fichier.flush()
            os.fsync(fichier.fileno())
            temporaire.chmod(S_IMODE(chemin.stat().st_mode))
            if lire_yaml(chemin) != avant:
                raise ValueError('Le profil YAML a été modifié pendant la calibration')
            os.replace(temporaire, chemin)
        finally:
            temporaire.unlink(missing_ok=True)
    return apres
