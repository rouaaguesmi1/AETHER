"""Build an RViz configuration for a fleet of any size."""

import yaml

# RGB, 0 to 255. Same order as the body colours in spawn_robot.launch.py.
_COLORS = ('26; 115; 204', '217; 77; 38', '38; 153; 89', '140; 77; 179', '230; 166; 26')


def _topic(name, durability='Volatile', reliability='Reliable'):
    return {
        'Value': name,
        'Depth': 5,
        'History Policy': 'Keep Last',
        'Reliability Policy': reliability,
        'Durability Policy': durability,
    }


def _robot_displays(name, color):
    return {
        'Class': 'rviz_common/Group',
        'Name': name,
        'Enabled': True,
        'Displays': [
            {
                'Class': 'rviz_default_plugins/RobotModel',
                'Name': 'Model',
                'Enabled': True,
                'Description Source': 'Topic',
                'Description Topic': _topic(f'/{name}/robot_description', 'Transient Local'),
                'TF Prefix': name,
            },
            {
                'Class': 'rviz_default_plugins/LaserScan',
                'Name': 'LiDAR',
                'Enabled': True,
                'Topic': _topic(f'/{name}/scan', reliability='Best Effort'),
                'Color Transformer': 'FlatColor',
                'Color': color,
                'Style': 'Flat Squares',
                'Size (m)': 0.06,
            },
            {
                'Class': 'rviz_default_plugins/Odometry',
                'Name': 'Odometry',
                'Enabled': True,
                'Topic': _topic(f'/{name}/odom'),
                'Keep': 100,
                'Position Tolerance': 0.1,
                'Angle Tolerance': 0.2,
                'Covariance': {'Value': False},
                'Shape': {
                    'Value': 'Arrow', 'Color': color, 'Alpha': 0.6,
                    'Shaft Length': 0.12, 'Shaft Radius': 0.015,
                    'Head Length': 0.06, 'Head Radius': 0.03,
                },
            },
            {
                'Class': 'rviz_default_plugins/Path',
                'Name': 'Planned path',
                'Enabled': True,
                'Topic': _topic(f'/{name}/plan'),
                'Color': color,
                'Line Style': 'Billboards',
                'Line Width': 0.06,
            },
        ],
    }


def build_rviz_config(robot_names):
    """Return the text of an .rviz file showing every named robot in the map frame."""
    robots = [
        _robot_displays(name, _COLORS[index % len(_COLORS)])
        for index, name in enumerate(robot_names)]
    return yaml.safe_dump({
        'Panels': [{'Class': 'rviz_common/Displays', 'Name': 'Displays'}],
        'Visualization Manager': {
            'Class': '',
            'Displays': [
                {
                    'Class': 'rviz_default_plugins/Grid',
                    'Name': 'Grid',
                    'Enabled': True,
                    'Plane Cell Count': 20,
                    'Cell Size': 1,
                },
                {
                    'Class': 'rviz_default_plugins/Map',
                    'Name': 'Map',
                    'Enabled': True,
                    'Topic': _topic('/planning_map', 'Transient Local'),
                    'Alpha': 0.6,
                    'Color Scheme': 'map',
                },
                {
                    'Class': 'rviz_default_plugins/TF',
                    'Name': 'TF',
                    'Enabled': False,
                    'Marker Scale': 0.5,
                },
                *robots,
            ],
            'Global Options': {
                'Fixed Frame': 'map',
                'Background Color': '48; 48; 48',
                'Frame Rate': 30,
            },
            'Tools': [
                {'Class': 'rviz_default_plugins/MoveCamera'},
                {'Class': 'rviz_default_plugins/Select'},
                {'Class': 'rviz_default_plugins/Measure'},
            ],
            'Views': {
                'Current': {
                    'Class': 'rviz_default_plugins/TopDownOrtho',
                    'Name': 'Top down',
                    'Scale': 45,
                    'X': 0,
                    'Y': 0,
                    'Angle': 0,
                },
            },
        },
        'Window Geometry': {'Width': 1200, 'Height': 800},
    }, sort_keys=False)
