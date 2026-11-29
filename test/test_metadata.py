"""Verify YAML matches runtime defaults and the ROS entry point is packaged."""
import ast
from pathlib import Path
import xml.etree.ElementTree as ET
import pytest


ROOT = Path(__file__).resolve().parents[1]


def test_configuration_matches_runtime_defaults():
    yaml = pytest.importorskip('yaml')
    tree = ast.parse((ROOT / 'mpc_controller' / 'configuration.py').read_text())
    defaults = {}
    for n in ast.walk(tree):
        if (isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
                and n.func.attr == 'declare_parameter'):
            key = ast.literal_eval(n.args[0])
            if key not in ('track_csv', 'log_dir'):
                defaults[key] = ast.literal_eval(n.args[1])
    configured = yaml.safe_load((ROOT / 'config' / 'default.yaml').read_text())[
        'mpc_controller']['ros__parameters']
    assert configured == defaults
    assert all(type(configured[k]) is type(defaults[k]) for k in defaults)


def test_package_identity():
    assert ET.parse(str(ROOT / 'package.xml')).getroot().find('name').text == 'mpc_controller'
    assert (ROOT / 'resource' / 'mpc_controller').exists()
    assert 'mpc_controller = mpc_controller.mpc_controller:main' in (ROOT / 'setup.py').read_text()
