"""Real native fill -> warped motion -> chronological scene preflight."""
import json
import csv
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
            output=Path(folder)/'rejected.csv'
            result=self.run_case(FIXTURES/'transition-coupon.cfg',('--stl',str(path),'--csv',str(output)))
            self.assertNotEqual(result.returncode,0)
            self.assertIn(message,result.stderr)
            self.assertEqual(result.stdout,'')
            self.assertEqual(path.read_bytes(),data)
            self.assertFalse(output.exists())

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

    def test_checked_motion_csv(self):
        with tempfile.TemporaryDirectory() as folder:
            source=Path(folder)/'model.stl'; source.write_bytes(binary_stl(*box(0.8)))
            output=Path(folder)/'checked motion.csv'
            result=self.run_case(FIXTURES/'transition-coupon.cfg',('--stl',str(source),'--csv',str(output)))
            self.assertEqual(result.returncode,0,result.stderr)
            report=json.loads(result.stdout)
            self.assertTrue(report['motion_csv_written'])
            self.assertTrue(report['first_interface_fit_checked'])
            with output.open(newline='') as stream: raw=list(csv.DictReader(stream))
            self.assertEqual(len(raw),report['samples'])
            rows=[{k:v if k=='kind' else float(v) for k,v in row.items()} for row in raw]
            self.assertAlmostEqual(max(row['position_bound'] for row in rows),report['position_error_bound_mm'],places=10)
            volume=0; layers=set()
            for row in rows:
                self.assertTrue(all(math.isfinite(v) for k,v in row.items() if k!='kind'))
                self.assertLessEqual(row['position_bound'],0.01)
                sx,sy=math.tan(math.radians(row['pitch'])),math.tan(math.radians(row['roll']))
                for key,x,y in [('axis_U',-100,-100),('axis_V',100,-100),('axis_W',0,100)]:
                    self.assertAlmostEqual(row[key],100+row['lift']+sx*x+sy*y,places=8)
                n=math.sqrt(1+sx*sx+sy*sy); d=n*(n+1)
                matrix=((1-sx*sx/d,-sx*sy/d,-sx/n),(-sx*sy/d,1-sy*sy/d,-sy/n),(sx/n,sy/n,1/n))
                local=[row[k] for k in ('x','y','z')]
                world=[sum(a*b for a,b in zip(axis,local)) for axis in matrix]; world[2]+=row['lift']
                for key,value in zip(('world_x','world_y','world_z'),world): self.assertAlmostEqual(row[key],value,places=8)
                if row['kind']=='extrusion':
                    k=int(row['layer']); layers.add(k)
                    self.assertAlmostEqual(row['surface_fraction'],(k-1)/23)
                    self.assertAlmostEqual(row['volume_scale'],1-(1-math.pi/4)*0.2/0.4,places=6)
                    self.assertAlmostEqual(row['z'],2+k*0.2+row['surface_fraction']*(0.005*row['x']**2+0.0025*row['y']**2))
            for a,b in zip(rows,rows[1:]):
                dt=b['time']-a['time']; self.assertGreater(dt,0)
                for key,limit in [('world_x',100),('world_y',100),('world_z',30),('axis_U',10),('axis_V',10),('axis_W',10),('e',25)]:
                    self.assertLessEqual(abs(b[key]-a[key])/dt,limit+1e-8)
                if b['kind']=='extrusion': volume+=(b['e']-a['e'])*math.pi*1.75**2/4
            self.assertEqual(layers,set(range(1,25)))
            self.assertAlmostEqual(volume,report['volume_mm3'],places=7)
            self.assertAlmostEqual(volume/(math.pi*1.75**2/4),report['deposited_filament_mm'],places=7)

    def test_csv_rejections_preserve_outputs(self):
        with tempfile.TemporaryDirectory() as folder:
            folder=Path(folder); output=folder/'motion.csv'
            output.write_bytes(b'preserve existing data')
            result=self.run_case(FIXTURES/'transition-coupon.cfg',('--object-taper','--csv',str(output)))
            self.assertNotEqual(result.returncode,0); self.assertEqual(result.stdout,'')
            self.assertEqual(output.read_bytes(),b'preserve existing data')
            result=self.run_case(FIXTURES/'transition-coupon.cfg',('--csv',str(folder)))
            self.assertNotEqual(result.returncode,0); self.assertTrue(folder.is_dir())
            for mode in ('--object-alternate','--object-perimeters'):
                absent=folder/(mode+'.csv')
                result=self.run_case(FIXTURES/'transition-coupon.cfg',(mode,'--csv',str(absent)))
                self.assertNotEqual(result.returncode,0); self.assertEqual(result.stdout,''); self.assertFalse(absent.exists())
            absent=folder/'no-fit.csv'
            result=subprocess.run([EXE,str(FIXTURES/'virtual-bed.machine'),str(FIXTURES/'transition-coupon.cfg'),
                                   str(FIXTURES/'coupon.scene'),'--csv',str(absent)],capture_output=True,text=True,timeout=45)
            self.assertNotEqual(result.returncode,0); self.assertIn('requires --fit',result.stderr); self.assertFalse(absent.exists())
            result=self.run_case(FIXTURES/'transition-coupon.cfg',('--csv',str(folder/'missing'/'motion.csv')))
            self.assertNotEqual(result.returncode,0); self.assertEqual(result.stdout,''); self.assertFalse((folder/'missing').exists())

    def test_concurrent_csv_creation_has_one_winner(self):
        with tempfile.TemporaryDirectory() as folder:
            output=Path(folder)/'one.csv'
            args=[EXE,str(FIXTURES/'virtual-bed.machine'),str(FIXTURES/'transition-coupon.cfg'),str(FIXTURES/'coupon.scene'),
                  '--fit',str(FIXTURES/'substrate-fit.cfg'),str(FIXTURES/'substrate-flat-005.gcode'),'--object-taper','--csv',str(output)]
            processes=[subprocess.Popen(args,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True) for _ in range(2)]
            try:
                results=[p.communicate(timeout=45) for p in processes]
            finally:
                for process in processes:
                    if process.poll() is None: process.kill(); process.communicate()
            self.assertEqual(sorted(p.returncode for p in processes),[0,1])
            for process,(stdout,stderr) in zip(processes,results):
                if process.returncode==0:
                    report=json.loads(stdout); self.assertTrue(report['motion_csv_written'])
                else: self.assertEqual(stdout,''); self.assertIn('exclusively create',stderr)
            with output.open(newline='') as stream: self.assertEqual(len(list(csv.DictReader(stream))),report['samples'])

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
                output=Path(folder)/'rejected.csv'
                result=self.run_case(config,('--csv',str(output)))
                self.assertNotEqual(result.returncode,0)
                self.assertEqual(result.stdout,'')
                self.assertFalse(output.exists())

    def test_connected_native_paths(self):
        result=self.run_case(FIXTURES/'transition-coupon.cfg',('--connected',))
        self.assertEqual(result.returncode,0,result.stderr)
        report=json.loads(result.stdout)
        self.assertGreater(report['permitted_corner_pairs'],0)
        self.assertEqual(report['permitted_seam_pairs'],0)
        self.check_geometry_and_variable_dose(report)

    def test_native_outline_and_continuous_corner_csv(self):
        with tempfile.TemporaryDirectory() as folder:
            output=Path(folder)/'outline.csv'
            result=self.run_case(FIXTURES/'transition-coupon.cfg',('--object-outline','--csv',str(output)))
            self.assertEqual(result.returncode,0,result.stderr)
            report=json.loads(result.stdout)
            self.assertGreater(report['permitted_corner_pairs'],0)
            self.assertGreater(report['permitted_seam_pairs'],0)
            self.assertTrue(report['native_planar_flow_preserved'])
            self.check_geometry_and_variable_dose(report)
            with output.open(newline='') as stream:
                rows=[{k:v if k=='kind' else float(v) for k,v in row.items()} for row in csv.DictReader(stream)]
            turns=0; closed=0
            for a,b in zip(rows,rows[1:]):
                dt=b['time']-a['time']; self.assertGreater(dt,0)
                for key,limit in [('world_x',100),('world_y',100),('world_z',30),('axis_U',10),('axis_V',10),('axis_W',10),('e',25)]:
                    self.assertLessEqual(abs(b[key]-a[key])/dt,limit+1e-8)
                if b['kind']=='extrusion':
                    self.assertGreater(b['e'],a['e'])
                    self.assertLessEqual(math.hypot(b['x']-a['x'],b['y']-a['y']),0.1+1e-9)
                    if a['kind']=='extrusion' and b['leg_id']!=a['leg_id']:
                        turns+=1
                        self.assertEqual(b['path_id'],a['path_id'])
                        self.assertEqual(b['leg_id'],a['leg_id']+1)
                elif a['kind']=='extrusion' and a['closing_leg']:
                    closed+=1
            self.assertEqual(turns,24*3)
            self.assertEqual(closed,24)

    def test_joined_object_infill(self):
        result=self.run_case(FIXTURES/'transition-coupon.cfg',('--object-joined',))
        self.assertEqual(result.returncode,0,result.stderr)
        report=json.loads(result.stdout)
        self.assertTrue(report['native_planar_flow_preserved'])
        self.assertGreater(report['permitted_corner_pairs'],0)
        self.assertEqual(report['permitted_seam_pairs'],0)
        self.check_geometry_and_variable_dose(report)

    def test_mixed_wall_and_infill_csv(self):
        with tempfile.TemporaryDirectory() as folder:
            output=Path(folder)/'mixed.csv'
            result=self.run_case(FIXTURES/'transition-coupon.cfg',('--object-mixed','--csv',str(output)))
            self.assertEqual(result.returncode,0,result.stderr)
            report=json.loads(result.stdout)
            self.assertTrue(report['mixed_profile'])
            self.assertTrue(report['native_planar_flow_preserved'])
            self.assertGreater(report['permitted_wall_pairs'],0)
            self.assertEqual(report['material_tracks'],216)
            self.check_geometry_and_variable_dose(report)
            for layer in report['source_layers']:
                self.assertEqual(len(layer),9)
                self.assertTrue(all(path[7] and not path[8] for path in layer[:4]))
                self.assertTrue(all(path[8] and not path[7] for path in layer[4:]))
            with output.open(newline='') as stream:
                rows=[{k:v if k=='kind' else float(v) for k,v in row.items()} for row in csv.DictReader(stream)]
            completed={}; contacts={}; previous_id=0; seen=set()
            for a,b in zip(rows,rows[1:]):
                if a['kind']=='extrusion' and a['closing_leg'] and b['kind']!='extrusion':
                    completed[a['path_id']]=a['layer']
                fill=b['fill_id']
                if fill:
                    self.assertEqual(completed[b['wall_path_id']],b['layer'])
                    if fill!=previous_id:
                        self.assertNotIn(fill,seen); seen.add(fill)
                    contacts.setdefault(fill,[]).append(b)
                    self.assertIn(b['kind'],('lift','transition','extrusion','retract'))
                    if b['kind']=='extrusion':
                        self.assertEqual(b['path_id'],0)
                        self.assertLessEqual(math.hypot(b['x']-a['x'],b['y']-a['y']),0.1+1e-9)
                    else:
                        self.assertAlmostEqual(a['x'],b['x'],places=10)
                        self.assertAlmostEqual(a['y'],b['y'],places=10)
                        for key in ('pitch','roll','lift'): self.assertAlmostEqual(a[key],b[key],places=10)
                previous_id=fill
            self.assertEqual(len(completed),24)
            self.assertEqual(len(contacts),120)
            for contact in contacts.values():
                kinds=[row['kind'] for row in contact]
                self.assertEqual(kinds[0],'lift')
                self.assertIn('extrusion',kinds)
                self.assertEqual(kinds[-1],'lift')

    def test_invalid_mixed_modifiers(self):
        for extra in (('--mixed',),('--object-mixed','--outline'),('--object-mixed','--joined-infill')):
            result=self.run_case(FIXTURES/'transition-coupon.cfg',extra)
            self.assertNotEqual(result.returncode,0)
            self.assertEqual(result.stdout,'')

    def test_dense_raster_and_import(self):
        with tempfile.TemporaryDirectory() as folder:
            vertices,faces=box()
            source=Path(folder)/'small-box.stl'
            source.write_bytes(binary_stl([(x*0.4,y*0.5,z) for x,y,z in vertices],faces))
            for number,mode in enumerate((('--object-dense',),('--stl',str(source),'--dense'))):
                with self.subTest(mode=mode):
                    output=Path(folder)/('dense-'+str(number)+'.csv')
                    result=self.run_case(FIXTURES/'dense-coupon.cfg',(*mode,'--csv',str(output)))
                    self.assertEqual(result.returncode,0,result.stderr)
                    report=json.loads(result.stdout)
                    self.assertTrue(report['dense_raster_profile'])
                    self.assertTrue(report['native_planar_flow_preserved'])
                    self.assertGreater(report['permitted_adjacent_pairs'],0)
                    self.assertEqual(report['permitted_wall_pairs'],0)
                    self.assertEqual(report['material_tracks'],456)
                    self.check_geometry_and_variable_dose(report)
                    for layer in report['source_layers']:
                        self.assertEqual(len(layer),19)
                        for path in layer: self.assertTrue(path[9])
                        for a,b in zip(layer,layer[1:]):
                            self.assertAlmostEqual(a[0],a[2],places=9)
                            self.assertAlmostEqual(b[0],b[2],places=9)
                            self.assertGreater(abs(b[0]-a[0]),0.35707)
                            self.assertLess(abs(b[0]-a[0]),0.400002)
                    with output.open(newline='') as stream:
                        rows=list(csv.DictReader(stream))
                    self.assertEqual(len(rows),report['samples'])
                    seen=set(); previous=0; counts={}
                    for a,b in zip(rows,rows[1:]):
                        identity=int(b['fill_id'])
                        if identity:
                            if identity!=previous:
                                self.assertNotIn(identity,seen); seen.add(identity)
                            self.assertEqual(int(b['wall_path_id']),0)
                            self.assertEqual(int(b['path_id']),0)
                            counts.setdefault(identity,[]).append(b['kind'])
                            if b['kind']=='extrusion':
                                self.assertLessEqual(math.hypot(float(b['x'])-float(a['x']),float(b['y'])-float(a['y'])),0.1+1e-9)
                            else:
                                for key in ('x','y','pitch','roll','lift'):
                                    self.assertAlmostEqual(float(a[key]),float(b[key]),places=10)
                        previous=identity
                    self.assertEqual(len(seen),456)
                    for kinds in counts.values():
                        self.assertEqual(kinds[0],'lift'); self.assertEqual(kinds[-1],'lift')
                        self.assertIn('extrusion',kinds)

    def test_invalid_dense_modifiers(self):
        for extra in (('--dense',),('--object-dense','--mixed'),('--object-dense','--outline'),
                      ('--object-dense','--joined-infill'),('--object-taper','--dense')):
            result=self.run_case(FIXTURES/'dense-coupon.cfg',extra)
            self.assertNotEqual(result.returncode,0)
            self.assertEqual(result.stdout,'')

    def test_dense_wall_and_import(self):
        with tempfile.TemporaryDirectory() as folder:
            vertices,faces=box()
            source=Path(folder)/'small-box.stl'
            source.write_bytes(binary_stl([(x*0.4,y*0.5,z) for x,y,z in vertices],faces))
            for number,mode in enumerate((('--object-dense-wall',),('--stl',str(source),'--dense-wall'))):
                with self.subTest(mode=mode):
                    output=Path(folder)/('dense-wall-'+str(number)+'.csv')
                    result=self.run_case(FIXTURES/'dense-wall-coupon.cfg',(*mode,'--csv',str(output)))
                    self.assertEqual(result.returncode,0,result.stderr)
                    report=json.loads(result.stdout)
                    self.assertTrue(report['dense_wall_profile'])
                    self.assertTrue(report['native_planar_flow_preserved'])
                    for key in ('permitted_adjacent_pairs','permitted_wall_pairs','permitted_seam_pairs'):
                        self.assertGreater(report[key],0)
                    self.check_geometry_and_variable_dose(report)
                    expected_fills=0
                    for layer in report['source_layers']:
                        self.assertTrue(all(path[7] and not path[8] and not path[9] for path in layer[:4]))
                        self.assertTrue(all(not path[7] and path[8] and path[9] for path in layer[4:]))
                        expected_fills+=len(layer)-4
                    with output.open(newline='') as stream:
                        rows=[{k:v if k=='kind' else float(v) for k,v in row.items()} for row in csv.DictReader(stream)]
                    self.assertEqual(len(rows),report['samples'])
                    completed={}; seen=set(); previous=0
                    for a,b in zip(rows,rows[1:]):
                        if a['kind']=='extrusion' and a['closing_leg'] and b['kind']!='extrusion':
                            completed[a['path_id']]=a['layer']
                        identity=b['fill_id']
                        if identity:
                            self.assertEqual(b['adjacent'],1)
                            self.assertEqual(completed[b['wall_path_id']],b['layer'])
                            self.assertEqual(b['path_id'],0)
                            if identity!=previous:
                                self.assertNotIn(identity,seen); seen.add(identity)
                            if b['kind']=='extrusion':
                                self.assertLessEqual(math.hypot(b['x']-a['x'],b['y']-a['y']),0.1+1e-9)
                            else:
                                for key in ('x','y','pitch','roll','lift'): self.assertAlmostEqual(a[key],b[key],places=10)
                        else: self.assertEqual(b['adjacent'],0)
                        previous=identity
                    self.assertEqual(len(completed),24)
                    self.assertEqual(len(seen),expected_fills)
            config=Path(folder)/'no-work.cfg'
            config.write_text((FIXTURES/'dense-wall-coupon.cfg').read_text().replace('material_work_budget 20000000','material_work_budget 1'))
            output=Path(folder)/'rejected.csv'
            result=self.run_case(config,('--object-dense-wall','--csv',str(output)))
            self.assertNotEqual(result.returncode,0)
            self.assertEqual(result.stdout,'')
            self.assertFalse(output.exists())

    def test_invalid_dense_wall_modifiers(self):
        for extra in (('--dense-wall',),('--object-dense-wall','--mixed'),('--object-dense-wall','--dense'),
                      ('--object-dense-wall','--outline'),('--object-dense-wall','--joined-infill')):
            result=self.run_case(FIXTURES/'dense-coupon.cfg',extra)
            self.assertNotEqual(result.returncode,0)
            self.assertEqual(result.stdout,'')

    def test_imported_outline_and_joined_profiles(self):
        with tempfile.TemporaryDirectory() as folder:
            source=Path(folder)/'box.stl'; source.write_bytes(binary_stl(*box()))
            for profile in ('--outline','--joined-infill','--mixed'):
                with self.subTest(profile=profile):
                    result=self.run_case(FIXTURES/'transition-coupon.cfg',('--stl',str(source),profile))
                    self.assertEqual(result.returncode,0,result.stderr)
                    report=json.loads(result.stdout)
                    self.assertTrue(report['stl_imported'])
                    self.assertTrue(report['native_planar_flow_preserved'])
                    self.assertGreater(report['permitted_corner_pairs'],0)
                    self.check_geometry_and_variable_dose(report)
            result=self.run_case(FIXTURES/'transition-coupon.cfg',('--stl',str(source),'--outline','--joined-infill'))
            self.assertNotEqual(result.returncode,0)
            self.assertIn('mixed perimeter/infill',result.stderr)
            self.assertEqual(result.stdout,'')

    def test_native_solid_role_width_dose_and_csv(self):
        # Native Flow stores both dimensions and the resulting area in float32.
        f32=lambda value: struct.unpack('<f',struct.pack('<f',value))[0]
        native_height=f32(0.2)
        native_area_for=lambda width: f32(width*native_height-(1-math.pi/4)*native_height**2)
        with tempfile.TemporaryDirectory() as folder:
            points,faces=box()
            source=Path(folder)/'solid plate.stl'
            original=binary_stl([(x*0.4,y*0.5,z/24) for x,y,z in points],faces)
            source.write_bytes(original)
            for number,mode in enumerate((('--object-solid',),('--stl',str(source),'--solid'))):
                with self.subTest(mode=mode):
                    output=Path(folder)/('solid-'+str(number)+'.csv')
                    result=self.run_case(FIXTURES/'solid-coupon.cfg',(*mode,'--csv',str(output)))
                    self.assertEqual(result.returncode,0,result.stderr)
                    report=json.loads(result.stdout)
                    self.assertTrue(report['solid_profile'])
                    self.assertTrue(report['native_planar_flow_preserved'])
                    self.assertTrue(report['first_interface_fit_checked'])
                    self.assertFalse(report['printer_safe'])
                    self.assertFalse(report['firmware_exported'])
                    self.assertEqual(report['layers'],1)
                    self.assertEqual(report['material_tracks'],23)
                    self.assertGreater(report['permitted_adjacent_pairs'],0)
                    paths=report['source_layers'][0]
                    total=0
                    for path,warped in zip(paths,report['warped_tracks']):
                        width=path[11]
                        self.assertIn(path[10],(1,2))
                        self.assertGreater(width,0.38)
                        self.assertLessEqual(width,0.4)
                        native_area=native_area_for(width)
                        self.assertAlmostEqual(path[4],native_area/(0.4*0.2),places=6)
                        expected=native_area*math.hypot(path[2]-path[0],path[3]-path[1])
                        self.assertAlmostEqual(warped[-1]*math.pi*1.75**2/4,expected,delta=report['volume_error_bound_mm3']+1e-8)
                        self.assertAlmostEqual(warped[3],2.2)
                        self.assertAlmostEqual(warped[6],2.2)
                        total+=expected
                    self.assertEqual(len(paths),23)
                    self.assertEqual(len(report['warped_tracks']),23)
                    self.assertAlmostEqual(report['volume_mm3'],total,delta=report['volume_error_bound_mm3']+1e-8)
                    with output.open(newline='') as stream:
                        rows=[{k:v if k=='kind' else float(v) for k,v in row.items()} for row in csv.DictReader(stream)]
                    self.assertEqual(len(rows),report['samples'])
                    deposited=0; seen=set(); previous=0
                    for a,b in zip(rows,rows[1:]):
                        dt=b['time']-a['time']; self.assertGreater(dt,0)
                        for key,limit in [('world_x',100),('world_y',100),('world_z',30),('axis_U',10),('axis_V',10),('axis_W',10),('e',25)]:
                            self.assertLessEqual(abs(b[key]-a[key])/dt,limit+1e-8)
                        identity=b['fill_id']
                        if identity:
                            self.assertIn(b['solid_role'],(1,2))
                            self.assertEqual(b['adjacent'],1)
                            self.assertEqual(b['wall_path_id'],0)
                            if identity!=previous:
                                self.assertNotIn(identity,seen); seen.add(identity)
                            if b['kind']=='extrusion':
                                length=math.hypot(b['x']-a['x'],b['y']-a['y'])
                                area=native_area_for(b['source_width'])
                                dose=(b['e']-a['e'])*math.pi*1.75**2/4
                                self.assertAlmostEqual(dose,area*length,delta=1e-8)
                                self.assertLessEqual(length,0.1+1e-9)
                                self.assertEqual(b['pitch'],0); self.assertEqual(b['roll'],0)
                                self.assertAlmostEqual(b['world_z'],b['z']+5)
                                deposited+=dose
                        else:
                            self.assertEqual(b['solid_role'],0); self.assertEqual(b['source_width'],0)
                        previous=identity
                    self.assertEqual(len(seen),23)
                    self.assertAlmostEqual(deposited,total,delta=1e-7)
            self.assertEqual(source.read_bytes(),original)

    def test_solid_profile_rejects_unsupported_geometry_and_width(self):
        original=(FIXTURES/'solid-coupon.cfg').read_text()
        for old,new,message in [('layers 1','layers 2','one planar layer'),
                                ('surface 0 0','surface 0.005 0','one planar layer'),
                                ('bead_width 0.4','bead_width 0.385','width/height')]:
            with self.subTest(new=new),tempfile.TemporaryDirectory() as folder:
                config=Path(folder)/'solid.cfg'; config.write_text(original.replace(old,new))
                output=Path(folder)/'rejected.csv'
                result=self.run_case(config,('--object-solid','--csv',str(output)))
                self.assertNotEqual(result.returncode,0)
                self.assertIn(message,result.stderr)
                self.assertEqual(result.stdout,''); self.assertFalse(output.exists())

    def test_invalid_solid_modifiers(self):
        for extra in (('--solid',),('--object-solid','--dense'),('--object-solid','--dense-wall'),
                      ('--object-solid','--mixed'),('--object-solid','--outline'),('--object-solid','--joined-infill')):
            result=self.run_case(FIXTURES/'solid-coupon.cfg',extra)
            self.assertNotEqual(result.returncode,0)
            self.assertEqual(result.stdout,'')

    def test_native_two_layer_solid_support_and_csv(self):
        f32=lambda value: struct.unpack('<f',struct.pack('<f',value))[0]
        h=f32(0.2)
        with tempfile.TemporaryDirectory() as folder:
            points,faces=box()
            source=Path(folder)/'two-layer plate.stl'
            original=binary_stl([(x*0.4,y*0.5,z/12) for x,y,z in points],faces)
            source.write_bytes(original)
            for number,mode in enumerate((('--object-solid-stack',),('--stl',str(source),'--solid-stack'))):
                with self.subTest(mode=mode):
                    output=Path(folder)/('solid-stack-'+str(number)+'.csv')
                    result=self.run_case(FIXTURES/'solid-stack-coupon.cfg',(*mode,'--csv',str(output)))
                    self.assertEqual(result.returncode,0,result.stderr)
                    report=json.loads(result.stdout)
                    self.assertTrue(report['solid_stack_profile'])
                    self.assertTrue(report['solid_strip_centerline_support_checked'])
                    self.assertFalse(report['physical_bead_support_validated'])
                    self.assertFalse(report['printer_safe'])
                    self.assertEqual(report['layers'],2)
                    self.assertEqual(report['material_tracks'],34)
                    self.assertEqual(report['solid_strip_support_checks'],11)
                    self.assertAlmostEqual(report['solid_support_contraction_mm'],0.020002)
                    lower,upper=report['source_layers']
                    self.assertEqual(len(lower),23); self.assertEqual(len(upper),11)
                    self.assertTrue(all(path[10]==1 for path in lower))
                    self.assertTrue(all(path[10]==2 for path in upper))
                    # Independent fixture-specific proof: bottom vertical strips
                    # cover one continuous X interval and a shared Y interval.
                    e=0.020002
                    strips=sorted((path[0]-path[11]/2+e,path[0]+path[11]/2-e) for path in lower)
                    for a,b in zip(strips,strips[1:]): self.assertLessEqual(b[0],a[1])
                    ymin=max(min(path[1],path[3])+e for path in lower)
                    ymax=min(max(path[1],path[3])-e for path in lower)
                    for path in lower: self.assertAlmostEqual(path[0],path[2],places=6)
                    for path in upper:
                        self.assertAlmostEqual(path[1],path[3],places=6)
                        for x,y in ((path[0],path[1]),(path[2],path[3])):
                            self.assertGreaterEqual(x,strips[0][0]); self.assertLessEqual(x,strips[-1][1])
                            self.assertGreaterEqual(y,ymin); self.assertLessEqual(y,ymax)
                    with output.open(newline='') as stream:
                        rows=[{k:v if k=='kind' else float(v) for k,v in row.items()} for row in csv.DictReader(stream)]
                    self.assertEqual(len(rows),report['samples'])
                    total=0; layers=set(); width_by_layer={}; saw_top=False
                    for a,b in zip(rows,rows[1:]):
                        dt=b['time']-a['time']; self.assertGreater(dt,0)
                        for key,limit in [('world_x',100),('world_y',100),('world_z',30),('axis_U',10),('axis_V',10),('axis_W',10),('e',25)]:
                            self.assertLessEqual(abs(b[key]-a[key])/dt,limit+1e-8)
                        if b['fill_id'] and b['layer']==2: saw_top=True
                        if saw_top and b['fill_id']: self.assertEqual(b['layer'],2)
                        if b['kind']!='extrusion': continue
                        k=int(b['layer']); layers.add(k); width_by_layer[k]=b['source_width']
                        self.assertEqual(b['solid_role'],k)
                        self.assertEqual(b['adjacent'],1)
                        self.assertLessEqual(b['source_width'],0.42)
                        self.assertAlmostEqual(b['z'],2+0.2*k)
                        self.assertAlmostEqual(b['world_z'],b['z']+5)
                        length=math.hypot(b['x']-a['x'],b['y']-a['y'])
                        native_area=f32(b['source_width']*h-(1-math.pi/4)*h*h)
                        dose=(b['e']-a['e'])*math.pi*1.75**2/4
                        self.assertAlmostEqual(dose,native_area*length,delta=1e-8)
                        self.assertLessEqual(length,0.42/4+1e-9)
                        total+=dose
                    self.assertEqual(layers,{1,2})
                    self.assertGreater(width_by_layer[2],0.4)
                    self.assertAlmostEqual(report['volume_mm3'],total,delta=1e-7)
            self.assertEqual(source.read_bytes(),original)

    def test_solid_stack_rejects_unsupported_support_and_schedule(self):
        original=(FIXTURES/'solid-stack-coupon.cfg').read_text()
        for old,new,message in [('layers 2','layers 3','exactly two'),
                                ('layers 2','layers 1','exactly two'),
                                ('surface 0 0','surface 0.005 0','exactly two'),
                                ('position_tolerance 0.01','position_tolerance 0.015','strip support'),
                                ('bead_width 0.42','bead_width 0.4','width/height')]:
            with self.subTest(new=new),tempfile.TemporaryDirectory() as folder:
                config=Path(folder)/'solid-stack.cfg'; config.write_text(original.replace(old,new))
                output=Path(folder)/'rejected.csv'
                result=self.run_case(config,('--object-solid-stack','--csv',str(output)))
                self.assertNotEqual(result.returncode,0)
                self.assertIn(message,result.stderr)
                self.assertEqual(result.stdout,''); self.assertFalse(output.exists())

    def test_invalid_solid_stack_modifiers(self):
        for extra in (('--solid-stack',),('--object-solid-stack','--solid'),('--object-solid-stack','--dense'),
                      ('--object-solid-stack','--dense-wall'),('--object-solid-stack','--outline'),
                      ('--object-solid-stack','--joined-infill')):
            result=self.run_case(FIXTURES/'solid-stack-coupon.cfg',extra)
            self.assertNotEqual(result.returncode,0)
            self.assertEqual(result.stdout,'')

    def test_native_three_layer_full_density_and_csv(self):
        f32=lambda value: struct.unpack('<f',struct.pack('<f',value))[0]
        h=f32(0.2)
        with tempfile.TemporaryDirectory() as folder:
            points,faces=box()
            source=Path(folder)/'three-layer plate.stl'
            original=binary_stl([(x*0.4,y*0.5,z/8) for x,y,z in points],faces)
            source.write_bytes(original)
            for number,mode in enumerate((('--object-solid-volume',),('--stl',str(source),'--solid-volume'))):
                with self.subTest(mode=mode):
                    output=Path(folder)/('solid-volume-'+str(number)+'.csv')
                    result=self.run_case(FIXTURES/'solid-volume-coupon.cfg',(*mode,'--csv',str(output)))
                    self.assertEqual(result.returncode,0,result.stderr)
                    report=json.loads(result.stdout)
                    self.assertTrue(report['solid_volume_profile'])
                    self.assertTrue(report['solid_strip_centerline_support_checked'])
                    self.assertFalse(report['physical_bead_support_validated'])
                    self.assertFalse(report['printer_safe'])
                    self.assertEqual(report['layers'],3)
                    self.assertEqual(report['material_tracks'],57)
                    self.assertEqual(report['solid_strip_support_checks'],34)
                    self.assertAlmostEqual(report['solid_support_contraction_mm'],0.004002)
                    paths=report['source_layers']
                    self.assertEqual([len(layer) for layer in paths],[23,11,23])
                    for layer,role in zip(paths,(1,3,2)):
                        self.assertTrue(all(path[10]==role for path in layer))
                        self.assertTrue(all(not path[5] and not path[6] for path in layer))
                    # Independent complete-rectangle coverage for the fixture's
                    # alternating vertical/horizontal/vertical layer layouts.
                    e=0.004002
                    for index in (1,2):
                        old=paths[index-1]; new=paths[index]
                        along=1 if index==1 else 0; normal=1-along
                        strips=sorted((path[normal]-path[11]/2+e,path[normal]+path[11]/2-e) for path in old)
                        for a,b in zip(strips,strips[1:]): self.assertLessEqual(b[0],a[1])
                        lo=max(min(path[along],path[along+2])+e for path in old)
                        hi=min(max(path[along],path[along+2])-e for path in old)
                        for path in new:
                            for point in (path[:2],path[2:4]):
                                self.assertGreaterEqual(point[normal],strips[0][0]); self.assertLessEqual(point[normal],strips[-1][1])
                                self.assertGreaterEqual(point[along],lo); self.assertLessEqual(point[along],hi)
                    with output.open(newline='') as stream:
                        rows=[{k:v if k=='kind' else float(v) for k,v in row.items()} for row in csv.DictReader(stream)]
                    self.assertEqual(len(rows),report['samples'])
                    roles={1:1,2:3,3:2}; layers=set(); total=0; last_layer=1
                    for a,b in zip(rows,rows[1:]):
                        dt=b['time']-a['time']; self.assertGreater(dt,0)
                        for key,limit in [('world_x',100),('world_y',100),('world_z',30),('axis_U',10),('axis_V',10),('axis_W',10),('e',25)]:
                            self.assertLessEqual(abs(b[key]-a[key])/dt,limit+1e-8)
                        if b['fill_id']:
                            k=int(b['layer'])
                            self.assertGreaterEqual(k,last_layer); last_layer=k
                            self.assertEqual(b['solid_role'],roles[k])
                        if b['kind']!='extrusion': continue
                        k=int(b['layer']); layers.add(k)
                        self.assertAlmostEqual(b['z'],2+k*0.2)
                        self.assertAlmostEqual(b['world_z'],b['z']+5)
                        self.assertLessEqual(b['source_width'],0.42)
                        if k==2: self.assertAlmostEqual(b['source_width'],0.38,places=6)
                        length=math.hypot(b['x']-a['x'],b['y']-a['y'])
                        area=f32(b['source_width']*h-(1-math.pi/4)*h*h)
                        dose=(b['e']-a['e'])*math.pi*1.75**2/4
                        self.assertAlmostEqual(dose,area*length,delta=1e-8)
                        self.assertLessEqual(length,0.105+1e-9)
                        total+=dose
                    self.assertEqual(layers,{1,2,3})
                    self.assertAlmostEqual(report['volume_mm3'],total,delta=1e-7)
            self.assertEqual(source.read_bytes(),original)

    def test_full_density_rejects_unsupported_schedules_and_uncertainty(self):
        original=(FIXTURES/'solid-volume-coupon.cfg').read_text()
        for old,new,message in [('layers 3','layers 4','exactly three'),('layers 3','layers 2','exactly three'),
                                ('surface 0 0','surface 0.005 0','exactly three'),
                                ('position_tolerance 0.002','position_tolerance 0.005','strip support')]:
            with self.subTest(new=new),tempfile.TemporaryDirectory() as folder:
                config=Path(folder)/'solid-volume.cfg'; config.write_text(original.replace(old,new))
                output=Path(folder)/'rejected.csv'
                result=self.run_case(config,('--object-solid-volume','--csv',str(output)))
                self.assertNotEqual(result.returncode,0)
                self.assertIn(message,result.stderr)
                self.assertEqual(result.stdout,''); self.assertFalse(output.exists())

    def test_adaptive_internal_multipaths_reject_without_filtering(self):
        with tempfile.TemporaryDirectory() as folder:
            for existing in (False,True):
                output=Path(folder)/('adaptive-'+str(existing)+'.csv')
                if existing: output.write_bytes(b'preserve existing review')
                result=self.run_case(FIXTURES/'solid-volume-coupon.cfg',('--object-solid-adaptive','--csv',str(output)))
                self.assertNotEqual(result.returncode,0)
                self.assertIn('variable-width/multi-path',result.stderr)
                self.assertIn('geometry checked (3 parts, 25 segments)',result.stderr)
                self.assertIn('preceding-layer source support checked (25 segments)',result.stderr)
                self.assertIn('chronological adaptive contact validation is pending',result.stderr)
                self.assertIn('layer 2',result.stderr)
                self.assertLess(len(result.stderr),2000)
                self.assertEqual(result.stdout,'')
                if existing: self.assertEqual(output.read_bytes(),b'preserve existing review')
                else: self.assertFalse(output.exists())

    def test_adaptive_source_support_rejects_excess_uncertainty(self):
        with tempfile.TemporaryDirectory() as folder:
            config=Path(folder)/'uncertain-adaptive.cfg'
            text=(FIXTURES/'solid-volume-coupon.cfg').read_text()
            self.assertIn('position_tolerance 0.002',text)
            config.write_text(text.replace('position_tolerance 0.002','position_tolerance 0.02'))
            output=Path(folder)/'preserved.csv'
            output.write_bytes(b'preserve adaptive review')
            result=self.run_case(config,('--object-solid-adaptive','--csv',str(output)))
            self.assertNotEqual(result.returncode,0)
            self.assertIn('preceding-layer strip support missing for native part',result.stderr)
            self.assertNotIn('preceding-layer source support checked',result.stderr)
            self.assertEqual(result.stdout,'')
            self.assertEqual(output.read_bytes(),b'preserve adaptive review')

    def test_native_and_imported_adaptive_preflight(self):
        with tempfile.TemporaryDirectory() as folder:
            points,faces=box()
            source=Path(folder)/'adaptive.stl'
            original=binary_stl([(x*.4,y*.5,z/8) for x,y,z in points],faces)
            source.write_bytes(original)
            for flags in (['--object-adaptive-check'],['--stl',str(source),'--adaptive-check']):
                result=subprocess.run([EXE,str(FIXTURES/'virtual-bed.machine'),str(FIXTURES/'solid-volume-coupon.cfg'),
                    str(FIXTURES/'adaptive-preflight.scene'),*flags,'--fit',str(FIXTURES/'substrate-fit.cfg'),
                    str(FIXTURES/'substrate-flat-005.gcode')],capture_output=True,text=True,timeout=45)
                self.assertEqual(result.returncode,0,result.stderr)
                report=json.loads(result.stdout)
                self.assertEqual(report['native_segments'],25)
                self.assertEqual(report['top_source_support_checks'],23)
                self.assertTrue(report['first_interface_fit_checked'])
                self.assertGreater(report['local_contacts'],0);self.assertGreater(report['neighbor_contacts'],0)
                self.assertEqual(report['scene_intervals'],report['samples'])
                self.assertFalse(report['top_layer_deposited']);self.assertFalse(report['motion_csv_written'])
                self.assertFalse(report['firmware_exported']);self.assertFalse(report['printer_safe'])
                doses=[0,0,0];previous=None;segment=0;part=0
                for x,y,u,v,width,flow,p,s in report['source_adaptive']:
                    if previous is not None: self.assertEqual([x,y],previous)
                    if p!=part: self.assertEqual(p,part+1);part=p;segment=0
                    segment+=1;self.assertEqual(s,segment)
                    self.assertAlmostEqual(flow,(width-(1-math.pi/4)*.2)/.42,places=6)
                    doses[p-1]+=flow*.42*.2*math.hypot(u-x,v-y)
                    previous=[u,v]
                self.assertEqual(part,3)
                for expected,actual in zip(doses,report['part_dose_mm3']): self.assertAlmostEqual(expected,actual,places=8)
            self.assertEqual(source.read_bytes(),original)

    def test_adaptive_preflight_rejections_preserve_outputs(self):
        with tempfile.TemporaryDirectory() as folder:
            output=Path(folder)/'keep.csv';output.write_bytes(b'keep review')
            result=self.run_case(FIXTURES/'solid-volume-coupon.cfg',('--object-adaptive-check','--csv',str(output)))
            self.assertNotEqual(result.returncode,0);self.assertEqual(result.stdout,'')
            self.assertIn('cannot write motion CSV',result.stderr);self.assertEqual(output.read_bytes(),b'keep review')
            result=self.run_case(FIXTURES/'solid-volume-coupon.cfg',('--object-adaptive-check',))
            self.assertNotEqual(result.returncode,0);self.assertEqual(result.stdout,'')
            self.assertIn('nonlocal or non-neighbor',result.stderr)
            self.assertNotEqual(self.run_case(FIXTURES/'solid-volume-coupon.cfg',('--adaptive-check',)).returncode,0)

    def test_native_and_imported_adaptive_top_deposition(self):
        with tempfile.TemporaryDirectory() as folder:
            points,faces=box();source=Path(folder)/'adaptive-top.stl'
            original=binary_stl([(x*.4,y*.5,z/8) for x,y,z in points],faces);source.write_bytes(original)
            for flags in (['--object-adaptive-check'],['--stl',str(source),'--adaptive-check']):
                result=subprocess.run([EXE,str(FIXTURES/'virtual-bed.machine'),str(FIXTURES/'solid-volume-coupon.cfg'),
                    str(FIXTURES/'adaptive-preflight.scene'),*flags,'--adaptive-top','--fit',str(FIXTURES/'substrate-fit.cfg'),
                    str(FIXTURES/'substrate-flat-005.gcode')],capture_output=True,text=True,timeout=45)
                self.assertEqual(result.returncode,0,result.stderr)
                r=json.loads(result.stdout)
                self.assertTrue(r['top_layer_deposited']);self.assertTrue(r['first_interface_fit_checked'])
                self.assertEqual(r['top_support_replay_checks'],23);self.assertEqual(len(r['source_top']),23)
                self.assertEqual(len(r['top_path_dose_mm3']),23)
                self.assertGreater(r['top_deposition_intervals'],23);self.assertGreater(r['samples'],3579)
                self.assertEqual(r['samples'],r['scene_intervals'])
                for path,dose in zip(r['source_top'],r['top_path_dose_mm3']):
                    x,y,u,v,width,flow=path
                    self.assertAlmostEqual(flow,(width-(1-math.pi/4)*.2)/.42,places=6)
                    self.assertAlmostEqual(dose,flow*.42*.2*math.hypot(u-x,v-y),places=8)
                self.assertFalse(r['motion_csv_written']);self.assertFalse(r['firmware_exported']);self.assertFalse(r['printer_safe'])
            self.assertEqual(source.read_bytes(),original)

    def test_native_and_imported_adaptive_checked_csv(self):
        with tempfile.TemporaryDirectory() as folder:
            folder=Path(folder);points,faces=box();source=folder/'source.stl'
            original=binary_stl([(x*.4,y*.5,z/8) for x,y,z in points],faces);source.write_bytes(original)
            for index,flags in enumerate((['--object-adaptive-check'],['--stl',str(source),'--adaptive-check'])):
                output=folder/('adaptive '+str(index)+'.csv')
                result=subprocess.run([EXE,str(FIXTURES/'virtual-bed.machine'),str(FIXTURES/'solid-volume-coupon.cfg'),
                    str(FIXTURES/'adaptive-preflight.scene'),*flags,'--adaptive-top','--fit',str(FIXTURES/'substrate-fit.cfg'),
                    str(FIXTURES/'substrate-flat-005.gcode'),'--csv',str(output)],capture_output=True,text=True,timeout=45)
                self.assertEqual(result.returncode,0,result.stderr);report=json.loads(result.stdout)
                self.assertTrue(report['motion_csv_written']);self.assertTrue(report['first_interface_fit_checked'])
                self.assertFalse(report['firmware_exported']);self.assertFalse(report['printer_safe'])
                with output.open(newline='') as stream:
                    rows=[{k:v if k=='kind' else float(v) for k,v in row.items()} for row in csv.DictReader(stream)]
                self.assertEqual(len(rows),report['samples'])
                sources={(int(p),int(s)):(width,flow) for x,y,u,v,width,flow,p,s in report['source_adaptive']}
                groups={};top={};layers=set();area=math.pi*1.75**2/4
                for row in rows:
                    self.assertTrue(all(math.isfinite(v) for k,v in row.items() if k!='kind'))
                    self.assertLessEqual(row['position_bound'],.002)
                    self.assertEqual(row['surface_fraction'],1)
                    self.assertEqual(row['pitch'],0);self.assertEqual(row['roll'],0)
                    self.assertAlmostEqual(row['world_z'],row['z']+row['lift'],places=9)
                    for key in ('axis_U','axis_V','axis_W'): self.assertAlmostEqual(row[key],100+row['lift'],places=9)
                for a,b in zip(rows,rows[1:]):
                    dt=b['time']-a['time'];self.assertGreater(dt,0)
                    for key,limit in [('world_x',100),('world_y',100),('world_z',30),('axis_U',10),('axis_V',10),('axis_W',10),('e',25)]:
                        self.assertLessEqual(abs(b[key]-a[key])/dt,limit+1e-8)
                    if b['kind']!='extrusion': continue
                    layer=int(b['layer']);layers.add(layer)
                    self.assertAlmostEqual(b['z'],2+.2*layer,places=9)
                    dose=(b['e']-a['e'])*area
                    self.assertGreater(dose,0)
                    self.assertAlmostEqual(dose,math.hypot(b['x']-a['x'],b['y']-a['y'])*b['volume_scale']*.42*.2,places=9)
                    if layer==2:
                        key=(int(b['adaptive_part']),int(b['adaptive_segment']))
                        self.assertGreater(key[0],0);self.assertGreater(key[1],0)
                        self.assertEqual(b['path_id'],1);self.assertEqual(b['solid_role'],1)
                        if key not in groups: groups[key]=[a,b,0,b['leg_id']]
                        group=groups[key];group[1]=b;group[2]+=dose
                        self.assertEqual(b['leg_id'],group[3])
                        width,flow=sources[key]
                        self.assertAlmostEqual(b['source_width'],width,places=9);self.assertAlmostEqual(b['volume_scale'],flow,places=9)
                    else:
                        self.assertEqual(b['adaptive_part'],0);self.assertEqual(b['adaptive_segment'],0)
                        if layer==3:
                            self.assertEqual(b['solid_role'],2)
                            top.setdefault(int(b['fill_id']),[a,b,0]);top[int(b['fill_id'])][1]=b;top[int(b['fill_id'])][2]+=dose
                self.assertEqual(layers,{1,2,3});self.assertEqual(len(groups),25);self.assertEqual(len(top),23)
                part_doses=[0,0,0]
                for leg,(key,group) in enumerate(groups.items(),1):
                    a,b,dose,leg_id=group; x,y,u,v,width,flow,part,segment=report['source_adaptive'][leg-1]
                    self.assertEqual(key,(part,segment));self.assertEqual(leg_id,leg)
                    for actual,expected in zip((a['x'],a['y'],b['x'],b['y'],b['source_width'],b['volume_scale']),(x,y,u,v,width,flow)):
                        self.assertAlmostEqual(actual,expected,places=9)
                    self.assertAlmostEqual(dose,flow*.42*.2*math.hypot(u-x,v-y),places=8);part_doses[part-1]+=dose
                for actual,expected in zip(part_doses,report['part_dose_mm3']): self.assertAlmostEqual(actual,expected,places=8)
                self.assertEqual(list(top),list(range(24,47)))
                for (a,b,dose),path,expected in zip(top.values(),report['source_top'],report['top_path_dose_mm3']):
                    x,y,u,v,width,flow=path
                    for actual,value in zip((a['x'],a['y'],b['x'],b['y'],b['source_width'],b['volume_scale']),(x,y,u,v,width,flow)):
                        self.assertAlmostEqual(actual,value,places=9)
                    self.assertAlmostEqual(dose,expected,places=8)
                original_csv=output.read_bytes()
                again=subprocess.run(result.args,capture_output=True,text=True,timeout=45)
                self.assertNotEqual(again.returncode,0);self.assertEqual(again.stdout,'')
                self.assertIn('exclusively create',again.stderr);self.assertEqual(output.read_bytes(),original_csv)
            self.assertEqual(source.read_bytes(),original)

    def test_adaptive_csv_rejections_leave_no_partial_output(self):
        with tempfile.TemporaryDirectory() as folder:
            folder=Path(folder);output=folder/'motion.csv'
            base=[EXE,str(FIXTURES/'virtual-bed.machine'),str(FIXTURES/'solid-volume-coupon.cfg'),str(FIXTURES/'adaptive-preflight.scene'),
                  '--object-adaptive-check','--adaptive-top']
            fit=['--fit',str(FIXTURES/'substrate-fit.cfg'),str(FIXTURES/'substrate-flat-005.gcode')]
            bad_fit=folder/'bad-fit.cfg'
            bad_fit.write_text((FIXTURES/'substrate-fit.cfg').read_text().replace('translation 100 100 0','translation 100 100 1'))
            uncertain=folder/'uncertain.cfg'
            uncertain.write_text((FIXTURES/'solid-volume-coupon.cfg').read_text().replace('position_tolerance 0.002','position_tolerance 0.02'))
            budget=folder/'budget.cfg'
            budget.write_text((FIXTURES/'solid-volume-coupon.cfg').read_text().replace('material_work_budget 10000000','material_work_budget 1'))
            scenarios=[(base,[], 'requires --fit'),
                       (base, ['--fit',str(bad_fit),str(FIXTURES/'substrate-flat-005.gcode')], 'first-interface fit'),
                       ([*base[:3],str(FIXTURES/'coupon.scene'),*base[4:]],fit,'nonlocal or non-neighbor'),
                       ([*base[:2],str(uncertain),*base[3:]],fit,'support'),
                       ([*base[:2],str(budget),*base[3:]],fit,'budget'),
                       (base[:-1],fit,'requires --adaptive-top')]
            for command,fit_flags,reason in scenarios:
                for existing in (False,True):
                    if existing: output.write_bytes(b'preserve review bytes')
                    result=subprocess.run([*command,*fit_flags,'--csv',str(output)],capture_output=True,text=True,timeout=45)
                    self.assertNotEqual(result.returncode,0);self.assertEqual(result.stdout,'');self.assertIn(reason,result.stderr)
                    if existing: self.assertEqual(output.read_bytes(),b'preserve review bytes');output.unlink()
                    else: self.assertFalse(output.exists())
            result=subprocess.run([*base,*fit,'--csv',str(folder/'missing'/'motion.csv')],capture_output=True,text=True,timeout=45)
            self.assertNotEqual(result.returncode,0);self.assertEqual(result.stdout,'');self.assertFalse((folder/'missing').exists())

    def test_adaptive_top_requires_preflight_and_preserves_csv(self):
        result=self.run_case(FIXTURES/'solid-volume-coupon.cfg',('--object-solid-volume','--adaptive-top'))
        self.assertNotEqual(result.returncode,0);self.assertIn('requires adaptive preflight',result.stderr)
        self.assertEqual(result.stdout,'')
        with tempfile.TemporaryDirectory() as folder:
            output=Path(folder)/'existing.csv';output.write_bytes(b'preserve top review')
            result=self.run_case(FIXTURES/'solid-volume-coupon.cfg',('--object-adaptive-check','--adaptive-top','--csv',str(output)))
            self.assertNotEqual(result.returncode,0);self.assertEqual(result.stdout,'')
            self.assertEqual(output.read_bytes(),b'preserve top review')

    def test_invalid_solid_volume_modifiers(self):
        for extra in (('--solid-volume',),('--object-solid-volume','--solid'),('--object-solid-volume','--solid-stack'),
                      ('--object-solid-volume','--dense'),('--object-solid-volume','--outline'),
                      ('--object-solid-volume','--joined-infill')):
            result=self.run_case(FIXTURES/'solid-volume-coupon.cfg',extra)
            self.assertNotEqual(result.returncode,0)
            self.assertEqual(result.stdout,'')

    def test_first_interface_failure_rejects(self):
        with tempfile.TemporaryDirectory() as folder:
            fit=Path(folder)/'fit.cfg'
            fit.write_text((FIXTURES/'substrate-fit.cfg').read_text().replace(
                'translation 100 100 0','translation 100 100 1'))
            output=Path(folder)/'bad-fit.csv'
            result=subprocess.run([EXE,str(FIXTURES/'virtual-bed.machine'),
                                   str(FIXTURES/'transition-coupon.cfg'),str(FIXTURES/'coupon.scene'),
                                   '--fit',str(fit),str(FIXTURES/'substrate-flat-005.gcode'),'--csv',str(output)],
                                  capture_output=True,text=True,timeout=45)
            self.assertNotEqual(result.returncode,0)
            self.assertIn('first-interface fit',result.stderr)
            self.assertEqual(result.stdout,'')
            self.assertFalse(output.exists())


if __name__=='__main__':
    unittest.main()
