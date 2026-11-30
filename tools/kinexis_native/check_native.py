"""Real native fill -> warped motion -> chronological scene preflight."""
import json
import math
from pathlib import Path
import subprocess
import struct
import sys
import tempfile
import unittest
from stl_fixtures import box,binary_stl

EXE=str(Path(sys.argv.pop(1)).resolve())
FIXTURES=Path(__file__).resolve().parent.parent/'kinexis_sim'/'fixtures'


class NativeInfill(unittest.TestCase):
    def run_case(self,config,extra=()):
        return subprocess.run([EXE,str(FIXTURES/'virtual-bed.machine'),str(config),
                               str(FIXTURES/'coupon.scene'),'--fit',str(FIXTURES/'substrate-fit.cfg'),
                               str(FIXTURES/'substrate-flat-005.gcode'),*extra],capture_output=True,text=True,timeout=45)

    def test_native_geometry_and_variable_dose(self):
        result=self.run_case(FIXTURES/'transition-coupon.cfg')
        self.assertEqual(result.returncode,0,result.stderr)
        r=json.loads(result.stdout)
        self.assertEqual(r['source'],'libslic3r::FillAlignedRectilinear')
        self.assertFalse(r['native_planar_flow_preserved'])
        self.check_geometry_and_variable_dose(r)

    def test_complete_object_geometry_and_flow(self):
        result=self.run_case(FIXTURES/'transition-coupon.cfg',('--object',))
        self.assertEqual(result.returncode,0,result.stderr)
        r=json.loads(result.stdout)
        self.assertEqual(r['source'],'libslic3r::PrintObject')
        self.assertTrue(r['native_planar_flow_preserved'])
        for scale in r['source_flow_scales']:
            self.assertAlmostEqual(scale,1-(1-math.pi/4)*0.2/0.4,places=6)
        self.check_geometry_and_variable_dose(r)

    def test_tapered_object_keeps_actual_layer_paths(self):
        result=self.run_case(FIXTURES/'transition-coupon.cfg',('--object-taper',))
        self.assertEqual(result.returncode,0,result.stderr)
        r=json.loads(result.stdout)
        self.assertTrue(r['native_planar_flow_preserved'])
        layers=r['source_layers']
        self.assertNotEqual(layers[0],layers[-1])
        for old,new in zip(layers,layers[1:]):
            self.assertEqual(len(old),len(new))
            for a,b in zip(old,new):
                self.assertLess(math.hypot(b[2]-b[0],b[3]-b[1]),math.hypot(a[2]-a[0],a[3]-a[1]))
        self.check_geometry_and_variable_dose(r)

    def test_imported_binary_models(self):
        for taper in (1.0,0.8):
            with self.subTest(taper=taper),tempfile.TemporaryDirectory() as folder:
                path=Path(folder)/'input model.stl'
                original=binary_stl(*box(taper))
                path.write_bytes(original)
                result=self.run_case(FIXTURES/'transition-coupon.cfg',('--stl',str(path)))
                self.assertEqual(result.returncode,0,result.stderr)
                r=json.loads(result.stdout)
                self.assertTrue(r['stl_imported'])
                self.assertFalse(r['input_mesh_repaired'])
                self.assertTrue(r['native_planar_flow_preserved'])
                self.check_geometry_and_variable_dose(r)
                if taper<1:
                    first=r['source_layers'][0][0]
                    last=r['source_layers'][-1][0]
                    self.assertAlmostEqual(abs(first[2]-first[0]),19.838,delta=0.02)
                    self.assertAlmostEqual(abs(last[2]-last[0]),16.005,delta=0.02)
                self.assertEqual(path.read_bytes(),original)

    def check_import_rejection(self,data,message):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'invalid.stl'; path.write_bytes(data)
            result=self.run_case(FIXTURES/'transition-coupon.cfg',('--stl',str(path)))
            self.assertNotEqual(result.returncode,0)
            self.assertIn(message,result.stderr)
            self.assertEqual(result.stdout,'')
            self.assertEqual(path.read_bytes(),data)

    def test_invalid_binary_input_rejects(self):
        valid=binary_stl(*box())
        cases=[(b'solid ascii\nendsolid\n','binary STL'),(valid[:-1],'length'),
               (valid+b'trailing','length'),(bytes(80)+struct.pack('<I',10001),'facet limit'),
               (bytes(500085),'byte limit')]
        attributes=bytearray(valid); attributes[84+48]=1
        cases.append((bytes(attributes),'attributes'))
        normal=bytearray(valid); normal[84:88]=struct.pack('<f',math.nan)
        cases.append((bytes(normal),'non-finite'))
        for data,message in cases:
            with self.subTest(message=message): self.check_import_rejection(data,message)

    def test_stl_cli_controls(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'input.stl'; path.write_bytes(binary_stl(*box()))
            for extra,message in [(('--stl',str(Path(folder)/'absent.stl')),'cannot open'),
                                  (('--stl',str(path),'--object'),'unknown'),
                                  (('--stl',str(path),'--connected'),'connected object'),
                                  (('--stl',),'incomplete'),(('--stl',''),'empty')]:
                with self.subTest(extra=extra):
                    result=self.run_case(FIXTURES/'transition-coupon.cfg',extra)
                    self.assertNotEqual(result.returncode,0)
                    self.assertIn(message,result.stderr)
                    self.assertEqual(result.stdout,'')

    def test_invalid_meshes_reject_before_slicing(self):
        vertices,faces=box()
        cases=[]
        cases.append((vertices,faces[:-1],'open'))
        cases.append((vertices,[tuple(reversed(f)) for f in faces],'outward'))
        cases.append((vertices,[tuple(reversed(faces[0])),*faces[1:]],'wound'))
        cases.append((vertices,[(0,0,1),*faces[1:]],'degenerate'))
        cases.append(([(math.nan,-4,0),*vertices[1:]],faces,'non-finite'))
        cases.append(([(-11,-4,0),*vertices[1:]],faces,'XY domain'))
        cases.append(([(x,y,z+1) for x,y,z in vertices],faces,'Z registration'))
        cases.append(([(x,y,z*1.1) for x,y,z in vertices],faces,'height'))
        two=[(x*0.4-5,y,z) for x,y,z in vertices]+[(x*0.4+5,y,z) for x,y,z in vertices]
        cases.append((two,faces+[tuple(i+8 for i in f) for f in faces],'disconnected'))
        pinched=vertices+[(0,0,0),(0,0,0)]
        fans=[(8,0,3),(8,3,2),(8,2,1),(8,1,0),
              (9,4,5),(9,5,6),(9,6,7),(9,7,4),*faces[4:]]
        cases.append((pinched,fans,'vertex fan'))
        crossed=vertices.copy(); crossed[5],crossed[6]=crossed[6],crossed[5]
        cases.append((crossed,faces,'self-intersecting'))
        for points,triangles,message in cases:
            with self.subTest(message=message): self.check_import_rejection(binary_stl(points,triangles),message)

    def check_geometry_and_variable_dose(self,r):
        paths=r['source_paths']
        self.assertGreaterEqual(len(paths),3)
        self.assertEqual(r['layers'],24)
        self.assertEqual(len(r['source_layers']),24)
        source=[(k+1,path) for k,layer in enumerate(r['source_layers']) for path in layer]
        self.assertEqual(len(r['warped_tracks']),len(source))
        self.assertEqual(r['material_tracks'],len(source))
        self.assertTrue(r['centerline_support_checked'])
        self.assertFalse(r['physical_bead_support_validated'])
        self.assertTrue(r['scene_collision_checked'])
        self.assertTrue(r['tip_vs_prior_tracks_checked'])
        self.assertTrue(r['first_interface_fit_checked'])
        self.assertFalse(r['printer_safe'])
        self.assertFalse(r['firmware_exported'])
        self.assertGreaterEqual(r['planned_interlayer_gap_lower_mm'],0.15)
        self.assertLessEqual(r['planned_interlayer_gap_upper_mm'],0.25)
        total=0
        for i,track in enumerate(r['warped_tracks']):
            k,x0,y0,z0,x1,y1,z1,e=track
            expected_layer,path=source[i]
            self.assertEqual(k,expected_layer)
            scale=path[4]
            for observed,expected in zip((x0,y0,x1,y1),path):
                self.assertAlmostEqual(observed,expected,places=10)
            beta=(k-1)/23
            for x,y,z in ((x0,y0,z0),(x1,y1,z1)):
                self.assertAlmostEqual(z,2+k*0.2+beta*(0.005*x*x+0.0025*y*y),places=10)
            dx,dy=x1-x0,y1-y0
            length=math.hypot(dx,dy)
            def density(t):
                x,y=x0+t*dx,y0+t*dy
                gx,gy=beta*0.01*x,beta*0.005*y
                gap=0.2+(0 if k==1 else 1/23)*(0.005*x*x+0.0025*y*y)
                return scale*0.4*gap*math.hypot(length,gx*dx+gy*dy)/math.sqrt(1+gx*gx+gy*gy)
            n=200
            v=(density(0)+density(1)+sum((4 if j%2 else 2)*density(j/n) for j in range(1,n)))/(3*n)
            total+=v
            self.assertAlmostEqual(e*math.pi*1.75**2/4,v,delta=r['volume_error_bound_mm3'])
            if k==1:
                self.assertAlmostEqual(e*math.pi*1.75**2/4,scale*0.4*0.2*length,places=7)
        self.assertAlmostEqual(r['volume_mm3'],total,delta=r['volume_error_bound_mm3'])

    def test_unsupported_complete_object_paths_reject(self):
        for mode,message in [('--object-perimeters','perimeter'),('--object-alternate','centerline support')]:
            with self.subTest(mode=mode):
                result=self.run_case(FIXTURES/'transition-coupon.cfg',(mode,))
                self.assertNotEqual(result.returncode,0)
                self.assertIn(message,result.stderr)
                self.assertEqual(result.stdout,'')

    def test_native_failure_emits_no_success(self):
        original=(FIXTURES/'transition-coupon.cfg').read_text()
        for old,new in [('transition_layers 24','transition_layers 2'),
                        ('material_work_budget 10000000','material_work_budget 1')]:
            with self.subTest(new=new),tempfile.TemporaryDirectory() as folder:
                config=Path(folder)/'coupon.cfg'
                config.write_text(original.replace(old,new))
                result=self.run_case(config)
                self.assertNotEqual(result.returncode,0)
                self.assertEqual(result.stdout,'')

    def test_connected_native_paths_reject(self):
        result=subprocess.run([EXE,str(FIXTURES/'virtual-bed.machine'),
                               str(FIXTURES/'transition-coupon.cfg'),str(FIXTURES/'coupon.scene'),
                               '--connected'],capture_output=True,text=True,timeout=45)
        self.assertNotEqual(result.returncode,0)
        self.assertIn('turns/joins',result.stderr)
        self.assertEqual(result.stdout,'')

    def test_first_interface_failure_rejects(self):
        with tempfile.TemporaryDirectory() as folder:
            fit=Path(folder)/'fit.cfg'
            fit.write_text((FIXTURES/'substrate-fit.cfg').read_text().replace(
                'translation 100 100 0','translation 100 100 1'))
            result=subprocess.run([EXE,str(FIXTURES/'virtual-bed.machine'),
                                   str(FIXTURES/'transition-coupon.cfg'),str(FIXTURES/'coupon.scene'),
                                   '--fit',str(fit),str(FIXTURES/'substrate-flat-005.gcode')],
                                  capture_output=True,text=True,timeout=45)
            self.assertNotEqual(result.returncode,0)
            self.assertIn('first-interface fit',result.stderr)
            self.assertEqual(result.stdout,'')


if __name__=='__main__':
    unittest.main()
