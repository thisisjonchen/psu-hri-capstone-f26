"""Real attribute names read from the onboard source, so a renamed or removed attribute
breaks every test double that still uses the old name."""
import ast
import glob
import os
from types import SimpleNamespace
from unittest import mock

SRC = os.path.normpath(os.path.join(os.path.dirname(__file__), '..', 'src'))


def onboard_files():
    """Every onboard Python file: .py modules and extensionless ROS node scripts."""
    paths = []
    for path in sorted(glob.glob(os.path.join(SRC, '**', '*'), recursive=True)):
        if not os.path.isfile(path) or '__pycache__' in path:
            continue
        if path.endswith('.py'):
            paths.append(path)
        elif not os.path.splitext(path)[1]:
            with open(path, errors='ignore') as stream:
                first = stream.readline()
            if first.startswith('#!') and 'python' in first:
                paths.append(path)
    return paths


def parse(path):
    with open(path) as stream:
        return ast.parse(stream.read(), path)


def class_attributes(tree, name):
    """Methods, class attributes and self.<name> assignments of a class and its
    same-module bases. The second value is False if a base lies outside the module."""
    classes = {node.name: node for node in ast.walk(tree) if isinstance(node, ast.ClassDef)}
    node, names, closed = classes[name], set(), True
    for item in node.body:
        if isinstance(item, (ast.FunctionDef, ast.ClassDef)):
            names.add(item.name)
        elif isinstance(item, ast.Assign):
            names.update(n.id for t in item.targets for n in ast.walk(t) if isinstance(n, ast.Name))
    names.update(n.attr for n in ast.walk(node) if isinstance(n, ast.Attribute)
                 and isinstance(n.ctx, ast.Store) and isinstance(n.value, ast.Name) and n.value.id == 'self')
    for base in node.bases:
        if isinstance(base, ast.Name) and base.id in classes:
            inherited, base_closed = class_attributes(tree, base.id)
            names, closed = names | inherited, closed and base_closed
        elif not (isinstance(base, ast.Name) and base.id == 'object'):
            closed = False
    return names, closed


def _action_names():
    tree = parse(os.path.join(SRC, 'flight', 'actions.py'))
    return {item.value.value for node in ast.walk(tree) if isinstance(node, ast.ClassDef)
            for item in node.body if isinstance(item, ast.Assign)
            and any(isinstance(t, ast.Name) and t.id == 'name' for t in item.targets)}


DRONE = class_attributes(parse(os.path.join(SRC, 'flight', 'drone_controller.py')), 'Drone')[0]
# Leader turns any registered action name into a paired block (Leader.__getattr__).
PAIR = class_attributes(parse(os.path.join(SRC, 'flight', 'coordination.py')), 'Leader')[0] | _action_names()


def drone(**attributes):
    """A namespace standing in for Drone that refuses names the real Drone lacks."""
    unknown = sorted(set(attributes) - DRONE)
    if unknown:
        raise AssertionError('Not Drone attributes: %s' % ', '.join(unknown))
    return SimpleNamespace(**attributes)


def strict_mock(names, **attributes):
    """A Mock that raises AttributeError for any name outside names, read or set."""
    spec = type('Spec', (), dict.fromkeys(n for n in names if not n.startswith('__')))
    return mock.Mock(spec_set=spec, **attributes)


def drone_mock(**attributes):
    return strict_mock(DRONE, **attributes)


def pair_mock(**attributes):
    return strict_mock(PAIR, **attributes)
