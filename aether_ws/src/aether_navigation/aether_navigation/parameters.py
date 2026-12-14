"""Turn the parameter templates in config/ into parameters for one robot."""

from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
import yaml


def robot_parameters(template, robot, changes=None):
    """Fill in a template from config/ and return the path of the resulting file.

    changes maps node names to parameters that differ from the template.
    """
    source = Path(get_package_share_directory('aether_navigation')) / 'config' / template
    parameters = yaml.safe_load(source.read_text(encoding='utf-8').replace('ROBOT', robot))
    for node, values in (changes or {}).items():
        parameters[node]['ros__parameters'].update(values)
    _use_simulation_time(parameters)
    path = Path(tempfile.mkdtemp(prefix='aether_')) / f'{robot}_{template}'

    class NoAliases(yaml.SafeDumper):
        """ROS 2 cannot read YAML aliases, so repeat shared sections in full."""

        def ignore_aliases(self, data):
            return True

    path.write_text(
        yaml.dump({robot: parameters}, Dumper=NoAliases, sort_keys=False), encoding='utf-8')
    return str(path)


def _use_simulation_time(tree):
    for key, value in tree.items():
        if key == 'ros__parameters':
            value['use_sim_time'] = True
        elif isinstance(value, dict):
            _use_simulation_time(value)
