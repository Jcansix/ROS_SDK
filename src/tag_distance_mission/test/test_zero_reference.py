import copy
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tag_distance_mission.references import load_calibration, yaml
from tag_distance_mission.reflector import layout_parameters


class ZeroReferenceTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name)/'stations.yaml'
        identity = np.eye(4).tolist()
        self.doc = dict(calibration_verified=True, tag_size_m=.05,
                        image_width=640, image_height=480, camera_frame='camera',
                        camera_matrix=[400.,0.,320.,0.,400.,240.,0.,0.,1.],
                        distortion_coefficients=[0.]*5, base_from_camera=identity,
                        stations={str(t): dict(camera_from_tag=identity, sample_count=30,
                                              recorded_stamp=1., observation_tag_id=t-1)
                                  for t in (16,15,14)})
        self.doc.update(layout_parameters({'reference_mode':'reflector_next_tag',
                                          'reflector_camera_x_m':-.375}))
        self.path.write_text(yaml.safe_dump(self.doc), encoding='utf-8')
        self.samples = []
        for i in range(30):
            matrix = np.eye(4)
            matrix[:3,3] = [.12 + (i%3-1)*.0001, .01, .3]
            self.samples.append((10.+i*.1, matrix))

    def save(self, **kwargs):
        from tag_distance_mission.zero_reference import commit_zero_reference
        return commit_zero_reference(self.path, self.doc, 15, self.samples, **kwargs)

    def test_confirmed_save_updates_one_station_with_backup(self):
        before = self.path.read_bytes()
        backup = self.save(confirmed=True)
        after = load_calibration(self.path)
        self.assertEqual(Path(backup).read_bytes(), before)
        self.assertEqual(after['stations']['16'], self.doc['stations']['16'])
        self.assertEqual(after['stations']['14'], self.doc['stations']['14'])
        entry = after['stations']['15']
        self.assertEqual(entry['observation_tag_id'], 14)
        self.assertEqual(entry['sample_count'], 30)
        np.testing.assert_allclose(np.array(entry['camera_from_tag'])[:3,3], [.12,.01,.3])
        self.assertEqual({k:v for k,v in after.items() if k!='stations'},
                         {k:v for k,v in self.doc.items() if k!='stations'})

    def test_confirmation_is_required(self):
        before = self.path.read_bytes()
        with self.assertRaises(ValueError):
            self.save()
        self.assertEqual(self.path.read_bytes(), before)

    def test_unstable_samples_cannot_replace_reference(self):
        self.samples[-1][1][0,3] += .1
        before = self.path.read_bytes()
        with self.assertRaises(ValueError):
            self.save(confirmed=True)
        self.assertEqual(self.path.read_bytes(), before)

    def test_duplicate_or_discontinuous_samples_cannot_be_saved(self):
        for last_stamp in (self.samples[-2][0], self.samples[-2][0]+1.):
            with self.subTest(stamp=last_stamp):
                samples = list(self.samples)
                samples[-1] = (last_stamp, samples[-1][1])
                from tag_distance_mission.zero_reference import commit_zero_reference
                with self.assertRaises(ValueError):
                    commit_zero_reference(self.path,self.doc,15,samples,confirmed=True)

    def test_concurrent_target_change_is_not_overwritten(self):
        changed = copy.deepcopy(self.doc)
        changed['stations']['15']['recorded_stamp'] = 99.
        self.path.write_text(yaml.safe_dump(changed), encoding='utf-8')
        before = self.path.read_bytes()
        with self.assertRaises(ValueError):
            self.save(confirmed=True)
        self.assertEqual(self.path.read_bytes(), before)

    def test_other_station_concurrent_change_is_preserved(self):
        changed = copy.deepcopy(self.doc)
        changed['stations']['14']['recorded_stamp'] = 99.
        self.path.write_text(yaml.safe_dump(changed), encoding='utf-8')
        self.save(confirmed=True)
        self.assertEqual(load_calibration(self.path)['stations']['14']['recorded_stamp'],99.)

    def test_tag_without_reference_is_not_created(self):
        from tag_distance_mission.zero_reference import commit_zero_reference
        with self.assertRaises(ValueError):
            commit_zero_reference(self.path,self.doc,0,self.samples,confirmed=True)

    def test_wrong_observation_pairing_cannot_write_or_create_backup(self):
        self.doc['stations']['15']['observation_tag_id']=13
        self.path.write_text(yaml.safe_dump(self.doc),encoding='utf-8')
        before=self.path.read_bytes()
        with self.assertRaises(ValueError):
            self.save(confirmed=True)
        self.assertEqual(self.path.read_bytes(),before)
        self.assertFalse(list((self.path.parent/'reference_backups').glob('*')))


if __name__ == '__main__':
    unittest.main()
