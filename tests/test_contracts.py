"""Static contracts across onboard modules: attribute names, configuration keys and
the drone's Python 3.5 syntax. These catch renames that mocked unit tests cannot."""
import ast
import glob
import os
import re
import unittest

import yaml

from contracts import DRONE, PAIR, SRC, class_attributes, onboard_files, parse

# Read by third-party drivers (camera, ToF), not by this package's code.
EXTERNAL_PARAMS = {'cam.yaml', 'tof.yaml'}


def relative(path, node):
    return '%s:%d' % (os.path.relpath(path, os.path.dirname(SRC)), node.lineno)


def accesses(tree, owner):
    """Attribute nodes on `owner` (a name, or self.<name> when given as 'self.<name>')."""
    for node in ast.walk(tree):
        if not isinstance(node, ast.Attribute):
            continue
        value = node.value
        if isinstance(value, ast.Name) and value.id == owner:
            yield node
        elif (isinstance(value, ast.Attribute) and isinstance(value.value, ast.Name)
              and 'self.' + value.attr == owner and value.value.id == 'self'):
            yield node


class AttributeContractTest(unittest.TestCase):
    def test_callers_use_only_attributes_the_real_drone_has(self):
        callers = [os.path.join(SRC, 'flight', name) for name in ('actions.py', 'coordination.py')]
        callers += glob.glob(os.path.join(SRC, 'routines', '*.py'))
        missing = ['%s drone.%s' % (relative(path, node), node.attr)
                   for path in callers for owner in ('drone', 'self.drone')
                   for node in accesses(parse(path), owner) if node.attr not in DRONE]
        self.assertEqual(missing, [])

    def test_routines_use_only_real_pair_blocks(self):
        missing = ['%s pair.%s' % (relative(path, node), node.attr)
                   for path in glob.glob(os.path.join(SRC, 'routines', '*.py'))
                   for node in accesses(parse(path), 'pair') if node.attr not in PAIR]
        self.assertEqual(missing, [])

    def test_classes_read_only_attributes_they_define(self):
        missing = []
        for path in onboard_files():
            tree = parse(path)
            stored = {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute) and isinstance(n.ctx, ast.Store)}
            for node in ast.walk(tree):
                if not isinstance(node, ast.ClassDef):
                    continue
                names, closed = class_attributes(tree, node.name)
                if not closed:
                    continue  # a base outside the module may define more
                missing += ['%s %s.%s' % (relative(path, n), node.name, n.attr) for n in accesses(node, 'self')
                            if isinstance(n.ctx, ast.Load) and n.attr not in names | stored
                            and not n.attr.startswith('__')]
        self.assertEqual(missing, [])

    def test_contract_scan_sees_the_drone_and_pair_api(self):
        # Guards the scan itself: an empty or partial name set would make every check pass.
        self.assertTrue({'takeoff_seconds', 'altitude_settle', 'min_start_v', 'room_xy', 'tags',
                         'PAYLOAD_TAG_ID'} <= DRONE)
        self.assertTrue({'takeoff', 'move_to', 'move_to_altitude', 'land', 'wait_for', 'finish'} <= PAIR)
        self.assertNotIn('ALTITUDE_SETTLE_SECONDS', DRONE)


class ConfigContractTest(unittest.TestCase):
    def test_every_setting_is_read_by_the_code(self):
        code = ''
        for path in glob.glob(os.path.join(SRC, '**', '*'), recursive=True):
            if (os.path.isfile(path) and os.sep + 'params' + os.sep not in path and '__pycache__' not in path
                    and not path.endswith(('.pyc', '.png', '.jpg'))):
                with open(path, errors='ignore') as stream:
                    code += stream.read()

        def keys(settings):
            for key, value in settings.items():
                yield key
                if isinstance(value, dict):
                    for nested in keys(value):
                        yield nested
        unread = []
        for path in sorted(glob.glob(os.path.join(SRC, 'params', '*.yaml'))):
            if os.path.basename(path) in EXTERNAL_PARAMS:
                continue
            with open(path) as stream:
                settings = yaml.safe_load(stream) or {}
            unread += ['%s: %s' % (os.path.basename(path), key) for key in keys(settings)
                       if not re.search(r'\b%s\b' % re.escape(str(key)), code)]
        self.assertEqual(unread, [], 'renamed in the code, or no longer used')


class Python35SyntaxTest(unittest.TestCase):
    def test_onboard_code_parses_as_python_3_5(self):
        rejected = []
        for path in onboard_files():
            with open(path) as stream:
                source = stream.read()
            try:
                tree = ast.parse(source, path, feature_version=(3, 5))
            except SyntaxError as error:
                rejected.append('%s:%s %s' % (os.path.relpath(path, SRC), error.lineno, error.msg))
                continue
            # feature_version does not reject f-strings.
            rejected += ['%s f-string' % relative(path, n) for n in ast.walk(tree) if isinstance(n, ast.JoinedStr)]
        self.assertEqual(rejected, [])


if __name__ == '__main__':
    unittest.main()
