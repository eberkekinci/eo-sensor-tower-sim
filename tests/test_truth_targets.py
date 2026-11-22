"""truth_targets.json: target sizes from collision shapes, walked like the Supervisor does."""
import json
import math
import tempfile
import unittest
from pathlib import Path

from eo_debug import target_extent as te


class Field:
    def __init__(self, value):
        self.value = value

    def getSFVec3f(self):
        return list(self.value)

    getSFRotation = getSFVec3f

    def getSFFloat(self):
        return float(self.value)

    def getSFNode(self):
        return self.value

    def getCount(self):
        return len(self.value)

    def getMFNode(self, index):
        return self.value[index]

    def getMFVec3f(self, index):
        return list(self.value[index])


class Node:
    """A Supervisor node: `type_name` is what getTypeName() returns (a PROTO name),
    `base` the base node type. A PROTO's fields are reachable only through
    getBaseNodeField; calling that on a plain node is an error, as Webots reports."""

    def __init__(self, base, type_name=None, **fields):
        self.base, self.type_name, self.fields = base, type_name or base, fields

    def isProto(self):
        return self.type_name != self.base

    def getTypeName(self):
        return self.type_name

    def getBaseTypeName(self):
        return self.base

    def getBaseNodeField(self, name):
        if not self.isProto():
            raise AssertionError(f"getBaseNodeField on plain node {self.base}")
        return Field(self.fields[name]) if name in self.fields else None

    def getField(self, name):  # a plain node's fields; a PROTO exposes none of its internals
        if self.isProto():
            return None
        return Field(self.fields[name]) if name in self.fields else None


def box(size, translation=(0., 0., 0.), rotation=(0., 0., 1., 0.)):
    return Node('Pose', translation=translation, rotation=rotation, children=[Node('Box', size=size)])


class Extents(unittest.TestCase):
    def assertBounds(self, record, lo, hi):
        for got, want in zip(record['bounds_min_m'] + record['bounds_max_m'], [*lo, *hi]):
            self.assertAlmostEqual(got, want, places=6)

    def test_sumo_slot_includes_the_child_car_offset(self):
        # DEF SUMO_VEHICLE0 Solid { translation 10000 0 0.5 children [ BmwX5Simple { translation -2.85 0 0 } ] }
        car = Node('Robot', 'BmwX5Simple', translation=(-2.85, 0., 0.), rotation=(0., 0., 1., 0.),
                   boundingObject=box((4.5, 1.8, 1.6), translation=(1.4, 0., 0.8)), children=[])
        slot = Node('Solid', translation=(10000., 0., .5), rotation=(0., 0., 1., 0.), children=[car])
        record = te.target_record('sumo_vehicle0', 'traffic', te.POSE_YAW, slot)
        # The root's own pose is the truth pose, so it is not applied.
        self.assertBounds(record, (-3.7, -.9, 0.), (.8, .9, 1.6))
        self.assertEqual((record['type'], record['source'], record['collision']['parts']),
                         ('Solid', 'collision', {'Box': 1}))

    def test_mavic_propeller_discs(self):
        def helix(x, y):
            disc = Node('Group', children=[Node('Pose', translation=(0., 0., .015), rotation=(0., 0., 1., 0.),
                                                children=[Node('Cylinder', radius=.12, height=.025)])])
            return Node('Solid', translation=(x, y, .05), rotation=(0., 0., 1., 0.), boundingObject=disc, children=[])
        propellers = [Node('Propeller', fastHelix=helix(x, y), slowHelix=helix(x, y))
                      for x, y in ((.1, .15), (.1, -.15), (-.1, .15), (-.1, -.15))]
        drone = Node('Robot', 'AnimatedMavic', translation=(24., -10., 8.), rotation=(0., 0., 1., 0.),
                     children=[Node('Group', children=[]), *propellers])
        record = te.target_record('single_target', 'fleet', te.POSE_YAW_PITCH_BANK, drone)
        self.assertBounds(record, (-.22, -.27, .0525), (.22, .27, .0775))
        self.assertEqual(record['collision']['parts'], {'Cylinder': 8})
        self.assertEqual(record['source'], 'collision')

    def test_articulated_limb_rotation_and_capsule(self):
        # A joint end point rotated 90 degrees about x turns a vertical capsule horizontal.
        limb = Node('Solid', translation=(0., 0., 1.), rotation=(1., 0., 0., math.pi/2),
                    boundingObject=Node('Capsule', radius=.05, height=.3), children=[])
        body = Node('Solid', translation=(0., 0., 0.), rotation=(0., 0., 1., 0.),
                    boundingObject=box((.3, .2, .6), translation=(0., 0., 1.)),
                    children=[Node('HingeJoint', endPoint=limb)])
        pedestrian = Node('Robot', 'Pedestrian', translation=(5., 5., 1.27), rotation=(0., 0., 1., 0.),
                          children=[body])
        record = te.target_record('pedestrian0', 'pedestrian', te.POSE_YAW, pedestrian)
        self.assertBounds(record, (-.15, -.2, .7), (.15, .2, 1.3))
        self.assertEqual(record['collision']['parts'], {'Box': 1, 'Capsule': 1})

    def test_indexed_face_set_and_unreadable_mesh(self):
        faces = Node('IndexedFaceSet', coord=Node('Coordinate', point=[(0., 0., 0.), (1., 2., 3.)]))
        solid = Node('Solid', boundingObject=Node('Group', children=[
            Node('Shape', geometry=faces), Node('Mesh')]), children=[])
        record = te.node_extent(solid)
        self.assertBounds(record, (0., 0., 0.), (1., 2., 3.))
        self.assertEqual(record['collision']['unreadable'], {'Mesh': 1})
        empty = te.node_extent(Node('Solid', boundingObject=Node('Mesh'), children=[]))
        self.assertIsNone(empty['bounds_min_m'])
        self.assertIsNone(empty['source'])
        self.assertEqual(empty['collision']['unreadable'], {'Mesh': 1})

    def test_collision_first_then_fully_readable_visual(self):
        # A Pedestrian: no collision shapes (enableBoundingObject FALSE), procedural
        # PROTO body parts whose base node is an IndexedFaceSet.
        torso = Node('IndexedFaceSet', 'PedestrianTorso',
                     coord=Node('Coordinate', point=[(-.15, -.25, -.3), (.15, .25, .4)]))
        shoe = Node('Shape', geometry=Node('Box', size=(.1, .1, .1)))
        leg = Node('Solid', translation=(0., .1, -.9), rotation=(0., 0., 1., 0.), children=[shoe])
        pedestrian = Node('Robot', 'Pedestrian', translation=(5., 5., 1.27), rotation=(0., 0., 1., 0.),
                          children=[Node('Solid', children=[Node('Shape', geometry=torso),
                                                            Node('HingeJoint', endPoint=leg)])])
        record = te.target_record('pedestrian0', 'pedestrian', te.POSE_YAW, pedestrian)
        self.assertEqual(record['source'], 'visual')
        self.assertBounds(record, (-.15, -.25, -.95), (.15, .25, .4))
        self.assertIsNone(record['collision']['bounds_min_m'])
        # A car: its collision box wins over visual helper geometry far below the body.
        light = Node('Shape', geometry=Node('IndexedFaceSet', coord=Node('Coordinate', point=[(0., 0., -2.1)])))
        car = Node('Robot', 'BmwX5Simple', children=[light], boundingObject=box((4.5, 1.8, 1.6)))
        record = te.node_extent(car)
        self.assertEqual(record['source'], 'collision')
        self.assertBounds(record, (-2.25, -.9, -.8), (2.25, .9, .8))
        self.assertEqual(record['visual']['bounds_min_m'], [0., 0., -2.1])

    def test_rotation_matrix_and_transform_scale(self):
        r = te.rotation_matrix((0., 0., 1., math.pi/2))
        self.assertAlmostEqual(r[0][1], -1.)
        self.assertAlmostEqual(r[1][0], 1.)
        self.assertEqual(te.rotation_matrix((0., 0., 0., 1.)), te.IDENTITY)
        scaled = Node('Solid', boundingObject=Node('Transform', translation=(0., 0., 0.), rotation=(0., 0., 1., 0.),
                                                   scale=(2., 1., 1.), children=[Node('Box', size=(1., 1., 1.))]),
                      children=[])
        self.assertBounds(te.node_extent(scaled), (-1., -.5, -.5), (1., .5, .5))

    def test_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / te.FILE_NAME
            te.write_truth_targets(path, [{'id': 'a'}], untracked=['sumo_vehicle5'])
            document = json.loads(path.read_text(encoding='utf-8'))
        self.assertEqual(document['schema_version'], te.SCHEMA_VERSION)
        self.assertEqual(document['untracked_targets'], ['sumo_vehicle5'])
        self.assertEqual(document['targets'], [{'id': 'a'}])


class Presence(unittest.TestCase):
    """Parked SUMO slots are absent; respawns split continuous motion."""

    def test_parked_slot_and_respawn(self):
        import numpy as np
        from eo_debug import SUMO_HIDDEN_X_M
        from eo_debug.analysis.truth import TargetTruth, _presence
        step = 0.008
        x = np.array([SUMO_HIDDEN_X_M] * 3 + [5.0, 5.1, 5.2, 40.0, 40.1, SUMO_HIDDEN_X_M])
        position = np.stack([x, 10 * np.ones_like(x), 0.5 * np.ones_like(x)], axis=1)
        present, segment = _presence("traffic", position, step)
        self.assertEqual(present.tolist(), [False] * 3 + [True] * 5 + [False])
        # Appears at row 3; the 34.8 m jump at row 6 is a respawn, not 4350 m/s.
        self.assertEqual(len(set(segment[3:6])), 1)
        self.assertNotEqual(segment[5], segment[6])
        target = TargetTruth("sumo_vehicle0", "traffic", position, np.tile(np.eye(3), (9, 1, 1)),
                             np.zeros(3), None, 0, None, present, segment)
        self.assertEqual(target.continuous(np.array([4, 6, 2, 7]), np.array([3, 5, 3, 8])).tolist(),
                         [True, False, False, False])

    def test_fleet_never_breaks_and_pedestrians_use_their_own_speed(self):
        import numpy as np
        from eo_debug.analysis.truth import _presence
        fast = np.cumsum(np.full((5, 3), 0.4), axis=0)   # 0.69 m per 8 ms step = 87 m/s
        present, segment = _presence("fleet", fast, 0.008)
        self.assertTrue(present.all())
        self.assertEqual(set(segment.tolist()), {0})
        walk = np.cumsum(np.full((5, 3), 0.01), axis=0)  # 2.2 m/s
        self.assertEqual(set(_presence("pedestrian", walk, 0.008)[1].tolist()), {0})
        self.assertGreater(len(set(_presence("pedestrian", fast, 0.008)[1].tolist())), 1)


if __name__ == "__main__":
    unittest.main()
