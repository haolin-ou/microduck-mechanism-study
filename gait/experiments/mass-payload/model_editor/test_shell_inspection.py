import unittest
import numpy as np
import mujoco
from shell_inspection import geometry_map, export_snapshot, format_report, model_signature
from pathlib import Path
import tempfile,json

class InspectionTests(unittest.TestCase):
    def test_world_mesh_transform_and_exclusions(self):
        xml = '<mujoco><asset><mesh name="m" vertex="0 0 0  1 0 0  0 1 0  0 0 1" face="0 2 1 0 1 3 1 2 3 2 0 3"/></asset><worldbody><geom type="plane" size="1 1 .1"/><body name="head_roll" pos=".2 0 .3"><geom type="mesh" mesh="m" group="2"/><geom type="mesh" mesh="m" group="3"/></body><body name="editor_grasp_object"><geom name="editor_grasp_geom" type="mesh" mesh="m" group="2"/></body></worldbody></mujoco>'
        model=mujoco.MjModel.from_xml_string(xml);data=mujoco.MjData(model);mujoco.mj_forward(model,data)
        info=geometry_map(model,[])
        self.assertEqual(list(info),[1]);self.assertEqual(info[1]['region'],'head')
        with tempfile.TemporaryDirectory() as temp:
            path=export_snapshot(model,[],[{'name':'reference','qpos':data.qpos.tolist()}],Path(temp))
            payload=json.loads(path.read_text(encoding='utf-8'))
            with np.load(path.parent/payload['arrays_file']) as arrays:
                mesh=payload['poses'][0]['meshes'][0];vertices=arrays[mesh['vertices']]
                np.testing.assert_allclose(vertices.min(0),[.2,0,.3],atol=1e-6)
                np.testing.assert_allclose(vertices.max(0),[1.2,1,1.3],atol=1e-6)
                self.assertEqual(len(arrays[mesh['faces']]),4)
    def test_shell_uses_real_attachment_not_generated_child_body(self):
        from unittest.mock import patch
        xml='<mujoco><asset><mesh name="m" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/></asset><worldbody><body name="trunk_base"><body name="editor_part_a"><geom type="mesh" mesh="m" group="2"/></body><body name="editor_part_b"><geom type="mesh" mesh="m" group="2"/></body></body></worldbody></mujoco>'
        model=mujoco.MjModel.from_xml_string(xml)
        parts=[{'id':key,'name':key,'parent':'trunk_base'} for key in ('a','b')]
        tags={i:{'region':'torso','layer':'surface','part_id':key} for i,key in enumerate(('a','b'))}
        with patch('shell_inspection.shell_geom_info',return_value=tags):
            info=geometry_map(model,parts)
        self.assertEqual(info[0]['parent'],'trunk_base')
        self.assertEqual(info[0]['parent'],info[1]['parent'])
    def test_signature_ignores_source_path_but_not_dimensions(self):
        with tempfile.TemporaryDirectory() as temp:
            one=Path(temp)/'one.stl';two=Path(temp)/'two.stl'
            one.write_bytes(b'mesh one');two.write_bytes(b'mesh one')
            part={'id':'a','kind':'mesh','mesh_file':str(one),'size_mm':[1,2,3]}
            a=model_signature({},[part],{},{})
            part['mesh_file']=str(two)
            self.assertEqual(a,model_signature({},[part],{},{}))
            part['size_mm'][0]=2
            self.assertNotEqual(a,model_signature({},[part],{},{}))
            part['size_mm'][0]=1;two.write_bytes(b'mesh changed')
            self.assertNotEqual(a,model_signature({},[part],{},{}))
    def test_builtin_parts_with_empty_mesh_paths_can_be_signed(self):
        from parts import new_part
        for kind in ('wing','shell'):
            part=new_part(kind)
            signature=model_signature({},[part],{},{})
            self.assertEqual(len(signature),64)
    def test_report_does_not_treat_a_clear_sample_as_a_fit_certificate(self):
        report={'summary':{'poses_checked':1,'crossing_pairs':0,'near_pairs':0,'worst_pose_index':0},'poses':[{'name':'standing','pairs':[],'regions':{},'envelope_exposure':{}}],'regions':{},'warnings':[]}
        text=format_report(report)
        self.assertIn('未发现面片相交',text)
        self.assertIn('不等于',text)
        self.assertIn('离散',text)
    def test_unavailable_region_is_not_reported_as_zero_exposure(self):
        report={'summary':{'worst_pose_index':0},'poses':[{'name':'standing','pairs':[],
            'envelope_exposure':{'head':{'status':'unavailable','max_excess_mm':None}}}]}
        text=format_report(report,'头部')
        self.assertIn('无法评估外露',text)
        self.assertNotIn('最大外露 0.0',text)

if __name__=='__main__':unittest.main()
