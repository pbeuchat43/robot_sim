# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import collections
import json
import hashlib
import math
import re
import unittest
from variable_s import DESIGNS, DESIGN_COURSES, SHUTTLE, course_archive, course_scene, fixtures


class MissingCourseLayout(unittest.TestCase):
    def test_all_long_courses_keep_ids_endpoints_and_independent_rows(self):
        self.assertEqual(len(DESIGN_COURSES), 27)
        manifest = json.loads((DESIGNS / 'missing_cones/manifest.json').read_text())
        self.assertEqual(set(manifest['courses']), set(DESIGN_COURSES))
        for name in DESIGN_COURSES:
            with self.subTest(name=name):
                level = name.rsplit('-', 1)[1]
                base = course_archive(name)['placements'][level]['cones']
                layout = course_archive(name, 'missing')['placements'][level]
                self.assertEqual(layout['wall_cones'], base)
                details = manifest['courses'][name]
                self.assertEqual(details['base_sha256'], hashlib.sha256(course_scene(name).read_bytes()).hexdigest())
                self.assertEqual(details['overlay_sha256'], hashlib.sha256(course_scene(name, 'missing').read_bytes()).hexdigest())
                base_by_row = collections.defaultdict(list)
                for i, c in enumerate(base):
                    base_by_row[c['row']].append(c.get('source_index', i))
                retained = {c['source_index'] for c in layout['cones']}
                removed = set().union(*base_by_row.values()) - retained
                prim_ids = {int(s)-1 for s in re.findall(r'over "Cone(\d+)" \(active = false\)', course_scene(name, 'missing').read_text())}
                self.assertEqual(removed, prim_ids)
                self.assertEqual(len(base), len(layout['cones']) + len(removed))
                self.assertTrue(all(c['class_id'] == 'blue_cone' for c in layout['cones']))
                for label, ids in base_by_row.items():
                    indices = [i for i, source_id in enumerate(ids) if source_id in removed]
                    self.assertFalse({ids[0], ids[-1]} & removed)
                    if len(ids) >= 12:
                        self.assertTrue(indices, label)
                    self.assertTrue(all(5 <= b-a <= 10 for a,b in zip(indices,indices[1:])), (name,label,indices))
                self.assertNotEqual(course_scene(name), course_scene(name, 'missing'))

    def test_jitter_only_stress_variants_have_identical_omissions(self):
        for prefix in fixtures.PREFIX.values():
            masks = []
            for variant in ('stress','j05','j08','j12'):
                data = course_archive(f'{prefix}-{variant}', 'missing')['placements'][variant]
                masks.append({c['source_index'] for c in data['cones']})
            self.assertEqual(masks, [masks[0]] * len(masks))

    def test_split_scorer_keeps_divider_and_walls_in_both_orientations(self):
        import numpy as np
        from split_score import Scene
        for level in ('clean','stress','j08','gap6'):
            name = 'split-rejoin-'+level
            original = course_archive(name)
            layout = course_archive(name,'missing')
            for orientation in ('authored','mirrored'):
                before = Scene(level,orientation,survey=original)
                after = Scene(level,orientation,survey=layout)
                self.assertLess(len(after.cones),len(before.cones))
                for label,line in before.rows.items():
                    np.testing.assert_array_equal(after.rows[label],line)

    def test_independent_regular_seed_retains_dense_arcs_and_redraws_ordinary_cones(self):
        name = "double-turnaround-regular"
        old = course_archive(name, "smooth-outer")["placements"]["regular"]
        fresh = course_archive(name, "seeded-regular")["placements"]["regular"]
        self.assertNotEqual(old["seed"],fresh["seed"])
        def stations(layout, arc):
            return {(c["row"],tuple(c["xy"])) for c in layout["cones"]
                    if (c["density"]=="uniform outer arc")==arc}
        self.assertEqual(stations(fresh,True),stations(old,True))
        self.assertEqual(len(stations(fresh,True)),28)
        self.assertFalse(stations(fresh,False) & stations(old,False))
        omissions = fresh["placement"]["isolated_omissions"]
        self.assertGreater(omissions,0)
        self.assertEqual(omissions,len(fresh["wall_cones"])-len(fresh["cones"]))
        self.assertTrue(all(abs(c["jitter_m"])<=.05 for c in fresh["cones"]))
        for label in ("left outer","right outer"):
            row = [c for c in fresh["cones"] if c["row"]==label]
            self.assertTrue(any(c["long_gap_before"] for c in row))
            self.assertTrue(any(.05<=abs(c["knock_m"])<=.20 for c in row))
        self.assertTrue(course_scene(name,"seeded-regular").is_file())
        with self.assertRaises(ValueError):
            course_scene("double-turnaround-clean","seeded-regular")

    def test_composed_stages_match_every_active_instance_and_its_position(self):
        try:
            from pxr import Usd, UsdGeom
        except ImportError:
            self.skipTest('OpenUSD required')
        cases = [(name, 'missing') for name in DESIGN_COURSES]
        cases.extend((name, 'smooth-outer') for name in SHUTTLE)
        cases.append(('double-turnaround-regular','seeded-regular'))
        for name, layout in cases:
            with self.subTest(name=name, layout=layout):
                stage = Usd.Stage.Open(str(course_scene(name,layout)))
                self.assertFalse(stage.GetCompositionErrors())
                self.assertTrue(stage.GetPrimAtPath('/World/Robot/front_camera_mount/front_camera_optical/Camera'))
                records = course_archive(name, layout)['placements'][name.rsplit('-',1)[1]]['cones']
                ids = {r['source_index']: r['xy'] for r in records}
                children = stage.GetPrimAtPath('/World/Cones').GetChildren()
                self.assertEqual({int(p.GetName()[4:])-1 for p in children},set(ids))
                cache = UsdGeom.XformCache()
                for prim in children:
                    self.assertTrue(prim.IsInstance())
                    xy = ids[int(prim.GetName()[4:])-1]
                    actual = cache.GetLocalToWorldTransform(prim).ExtractTranslation()
                    self.assertLess(math.dist(actual,[*xy,0]),1e-8)
                if name.startswith('split-rejoin-'):
                    from render_drive import mirror_split_scene
                    stage.SetEditTarget(stage.GetSessionLayer())
                    mirror_split_scene(stage)
                    cache.Clear()
                    for prim in children:
                        x,y = ids[int(prim.GetName()[4:])-1]
                        actual = cache.GetLocalToWorldTransform(prim).ExtractTranslation()
                        self.assertLess(math.dist(actual,(x,-y,0)),1e-8)

if __name__ == '__main__':
    unittest.main()
