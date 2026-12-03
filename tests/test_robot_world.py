import math
import tempfile
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
from chess_robot.prepare_robot_world import ROOT,prepare,compact_square

class RobotWorldTests(unittest.TestCase):
    def test_expansion_preserves_names_positions_and_camera(self):
        source=ROOT/'sim/chess_world.sdf';before=source.read_bytes()
        original=ET.parse(source).getroot().find('world')
        with tempfile.TemporaryDirectory() as tmp:
            out=prepare(source,ROOT/'sim/models',Path(tmp)/'world.sdf')
            world=ET.parse(out).getroot().find('world')
            self.assertEqual(world.get('name'),'chess_world')
            self.assertEqual(world.findall('include'),[])
            models={m.get('name'):m for m in world.findall('model')}
            self.assertEqual(len(models),35) # board + 32 pieces + ground + camera
            for inc in original.findall('include'):
                self.assertEqual(models[inc.findtext('name')].findtext('pose'),inc.findtext('pose'))
            cam=models['overhead_camera']
            self.assertEqual(cam.findtext('pose'),original.find("model[@name='overhead_camera']/pose").text)
            self.assertEqual(cam.findtext('link/sensor/topic'),'/chess/camera')
        self.assertEqual(source.read_bytes(),before)
    def test_no_camera_preserves_contact_and_pose_feedback(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = prepare(ROOT/'sim/chess_world.sdf', ROOT/'sim/models',
                          Path(tmp)/'world.sdf', True, True, no_camera=True)
            world = ET.parse(out).getroot().find('world')
            self.assertIsNone(world.find("model[@name='overhead_camera']"))
            self.assertIsNone(world.find("plugin[@filename='gz-sim-sensors-system']"))
            pawn = world.find("model[@name='white_pawn_e2']")
            self.assertEqual(pawn.findtext('link/sensor/contact/topic'), '/chess/grasp_contacts')
            self.assertEqual(pawn.findtext('plugin/topic'), '/chess/grasp_pawn_pose')

    def test_two_pawn_world_has_separate_black_feedback_topics(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = prepare(ROOT/'sim/chess_world.sdf', ROOT/'sim/models',
                          Path(tmp)/'world.sdf', True, True, two_pawn_test=True)
            world = ET.parse(out).getroot().find('world')
            black = world.find("model[@name='black_pawn_d4']")
            self.assertEqual(black.findtext('static'), 'false')
            self.assertEqual([float(v) for v in black.findtext('pose').split()[:3]],
                             [.1725, .0175, .005])
            self.assertEqual(black.findtext('plugin/topic'), '/chess/grasp_pawn_pose/black_pawn_d4')
            self.assertEqual(black.findtext('link/sensor/contact/topic'),
                             '/chess/grasp_contacts/black_pawn_d4')

    def test_compact_board_contains_32_pieces_at_rotated_tile_centers(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = prepare(ROOT/'sim/chess_world.sdf', ROOT/'sim/models',
                          Path(tmp)/'world.sdf', full_board_test=True)
            world = ET.parse(out).getroot().find('world')
            self.assertEqual(world.get('name'), 'chess_full_board_test')
            pieces = [m for m in world.findall('model')
                      if m.get('name').startswith(('white_', 'black_'))]
            self.assertEqual(len(pieces), 32)
            for piece in pieces:
                square = piece.get('name').rsplit('_', 1)[1]
                self.assertEqual(piece.findtext('static'), 'true')
                coords = [float(v) for v in piece.findtext('pose').split()]
                self.assertAlmostEqual(coords[0], compact_square(square)[0])
                self.assertAlmostEqual(coords[1], compact_square(square)[1])
            board = world.find("model[@name='chessboard']")
            self.assertEqual(board.findtext('link/collision/geometry/box/size'),
                             '0.200000 0.200000 0.005000')
            for actual, expected in zip(compact_square('a1'), (.0375, -.0875)):
                self.assertAlmostEqual(actual, expected)
            camera = world.find("model[@name='overhead_camera']")
            self.assertEqual(camera.findtext('link/sensor/update_rate'), '5')

    def test_compact_contact_scene_moves_only_e2_pawn(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = prepare(ROOT/'sim/chess_world.sdf', ROOT/'sim/models',
                          Path(tmp)/'world.sdf', contact_diagnostics=True, full_board_test=True)
            world = ET.parse(out).getroot().find('world')
            pieces = [m for m in world.findall('model')
                      if m.get('name').startswith(('white_', 'black_'))]
            self.assertEqual(len(pieces), 32)
            self.assertEqual([m.get('name') for m in pieces if m.findtext('static') == 'false'],
                             ['white_pawn_e2'])
            pawn = world.find("model[@name='white_pawn_e2']")
            self.assertEqual(pawn.findtext('plugin/topic'), '/chess/grasp_pawn_pose')
            pawns = [m for m in pieces if '_pawn_' in m.get('name')]
            self.assertEqual(len(pawns), 16)
            for model in pawns:
                visual = model.findtext('link/visual/geometry/mesh/uri')
                collision = model.findtext('link/collision/geometry/mesh/uri')
                self.assertEqual(visual, collision)
                self.assertEqual(collision, (Path(tmp)/'compact_piece_meshes/pawn.obj').as_uri())
                self.assertAlmostEqual(float(model.findtext('link/inertial/pose').split()[2]), .0125)
            meshes = list((Path(tmp)/'compact_piece_meshes').glob('*.obj'))
            self.assertEqual(len(meshes), 11)
            for mesh in meshes:
                from collections import Counter
                edges = Counter()
                lines = mesh.read_text().splitlines()
                normals = [tuple(map(float, line.split()[1:])) for line in lines if line.startswith('vn ')]
                self.assertTrue(normals)
                for normal in normals:
                    self.assertAlmostEqual(math.hypot(*normal), 1.)
                for line in lines:
                    if line.startswith('f '):
                        vertices = [tuple(map(int, value.split('//'))) for value in line.split()[1:]]
                        for _, normal_index in vertices:
                            self.assertLessEqual(1, normal_index)
                            self.assertLessEqual(normal_index, len(normals))
                        a, b, c = (vertex for vertex, _ in vertices)
                        for left, right in ((a, b), (b, c), (c, a)):
                            edges[tuple(sorted((left, right)))] += 1
                self.assertTrue(edges)
                self.assertEqual(set(edges.values()), {2})
            for square, offset in (('d2', -.003), ('f2', .003)):
                neighbor = world.find(f"model[@name='white_pawn_{square}']")
                x = float(neighbor.findtext('pose').split()[0])
                self.assertAlmostEqual(x, compact_square(square)[0] + offset)
            king = world.find("model[@name='white_king_e1']")
            self.assertTrue(king.findtext('link/visual/geometry/mesh/uri').endswith('/king.obj'))
            self.assertTrue(king.findtext('link/collision/geometry/mesh/uri').endswith('/king_collision.obj'))
            for collision in (mesh for mesh in meshes if mesh.stem.endswith('_collision')):
                visual = collision.with_name(collision.name.replace('_collision', ''))
                self.assertEqual(visual.read_text().count('\nf '), 2 * collision.read_text().count('\nf '))

    def test_reject_nonlocal_resource(self):
        with tempfile.TemporaryDirectory() as tmp:
            src=Path(tmp)/'source.sdf'
            src.write_text('<sdf><world name="test"><include><uri>https://example.test/model</uri></include></world></sdf>')
            with self.assertRaises(ValueError):prepare(src,ROOT/'sim/models',Path(tmp)/'out.sdf')

if __name__=='__main__':unittest.main()
