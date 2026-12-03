import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from chess_robot.core import Session
from chess_robot.feature_scenes import FEATURES, feature_trial, physical_transfers
from chess_robot.prepare_robot_world import ROOT, prepare


class FeatureSceneTests(unittest.TestCase):
    def test_scene_has_dynamic_models_for_every_physical_transfer(self):
        with tempfile.TemporaryDirectory() as directory:
            for feature in FEATURES:
                with self.subTest(feature=feature):
                    fen, uci = feature_trial(feature)
                    session = Session(fen)
                    self.assertIsNone(session.board.outcome())
                    transfers = physical_transfers(feature, session.plan(uci))
                    world = prepare(ROOT/'sim/chess_world.sdf', ROOT/'sim/models',
                                    Path(directory)/f'{feature}.sdf',
                                    full_board_test=True, contact_diagnostics=True, feature=feature)
                    models = {model.get('name'): model for model in ET.parse(world).findall('world/model')}
                    for action in transfers:
                        model = models[action['entity']]
                        self.assertEqual(model.findtext('static'), 'false')
                        self.assertIsNotNone(model.find('link/sensor'))
                    if feature.startswith('promote-'):
                        self.assertEqual([(t['from'], t['to']) for t in transfers],
                                         [('e7', 'capture_bin'), ('reserve', 'e8')])
                    elif feature == 'en-passant':
                        self.assertEqual([(t['from'], t['to']) for t in transfers],
                                         [('d5', 'capture_bin'), ('e5', 'd6')])
                    elif feature == 'castle':
                        self.assertEqual([(t['from'], t['to']) for t in transfers],
                                         [('e1', 'c1'), ('a1', 'd1')])
