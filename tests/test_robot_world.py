import tempfile
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
from chess_robot.prepare_robot_world import ROOT,prepare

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
    def test_reject_nonlocal_resource(self):
        with tempfile.TemporaryDirectory() as tmp:
            src=Path(tmp)/'source.sdf'
            src.write_text('<sdf><world name="test"><include><uri>https://example.test/model</uri></include></world></sdf>')
            with self.assertRaises(ValueError):prepare(src,ROOT/'sim/models',Path(tmp)/'out.sdf')

if __name__=='__main__':unittest.main()
