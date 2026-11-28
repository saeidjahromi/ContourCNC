import importlib.util
import json
from pathlib import Path
import tempfile
import types
import unittest
import sys

root = Path(sys.argv.pop(1)) if len(sys.argv)>1 and Path(sys.argv[1]).is_dir() else Path(__file__).parents[1]
spec=importlib.util.spec_from_file_location("transfer",root/"integrations/fusion/ContourCNCSend/transfer.py")
t=importlib.util.module_from_spec(spec);spec.loader.exec_module(t)
class Parameter:
    def __init__(self,v):self.value=types.SimpleNamespace(value=v)
    @property
    def expression(self):return json.dumps(self.value.value)
    @expression.setter
    def expression(self,v):self.value.value=json.loads(v)
class Params:
    def __init__(self,**v):self.values={k:Parameter(x) for k,x in v.items()}
    def itemByName(self,k):return self.values.get(k)
class Program:
    operationId=4
    name="Neck back"
    postConfiguration=types.SimpleNamespace(description="Mach3Mill",extension="tap")
    def __init__(self,behavior="ok"):
        self.behavior=behavior
        setup=types.SimpleNamespace(name="Back",operationId=1,stockMode=1,
          parameters=Params(stockXLow=-1,stockXHigh=9,stockYLow=-2,stockYHigh=18,stockZLow=-3,stockZHigh=0,wcs_offset=1),
          workCoordinateSystem=types.SimpleNamespace(asArray=lambda:[1,0,0,2,0,1,0,3,0,0,1,4,0,0,0,1]))
        self.op=types.SimpleNamespace(name="Contour",operationId=2,isSuppressed=False,hasToolpath=True,isToolpathValid=True,
          parentSetup=setup,parameters=Params(tool_number=1,tool_diameter=.8))
        self.operations=[self.op]
        self.parameters=Params(nc_program_filename="neck",nc_program_nc_extension="tap",nc_program_output_folder="F:/original",
          nc_program_openInEditor=True,nc_program_postToFusionTeam=True)
        self.original={k:p.expression for k,p in self.parameters.values.items()}
    def postProcess(self,options):
        folder=Path(self.parameters.itemByName("nc_program_output_folder").value.value)
        (folder/"neck.tap").write_text("G21 G90\nG1 X1 F60\nM30\n")
        if self.behavior=="raise":raise RuntimeError("Post error")
        if self.behavior=="multi":(folder/"sub.tap").write_text("M99\n")
        return self.behavior!="fail"
class Tests(unittest.TestCase):
    def setUp(self):self.temp=tempfile.TemporaryDirectory(prefix="contour-fusion-test-");self.folder=Path(self.temp.name)
    def tearDown(self):self.temp.cleanup()
    def post(self,p):return t.post_transfer(p,types.SimpleNamespace(name="Guitar"),self.folder,object())
    def restored(self,p):self.assertEqual(p.original,{k:v.expression for k,v in p.parameters.values.items()})
    def test_unique_stock_units_hash_restore(self):
        p=Program();m,f=self.post(p);n,_=self.post(p);self.restored(p)
        self.assertNotEqual(m["id"],n["id"])
        self.assertEqual(m,json.loads((f/"manifest.json").read_text(encoding="utf-8")))
        self.assertEqual(m["setups"][0]["dimensions_mm"],[100,200,30])
        self.assertEqual(m["setups"][0]["fusion_wcs_matrix_raw"][3],2)
        self.assertIn("API-native",m["setups"][0]["wcs_matrix_units"])
        self.assertEqual(m["tools"][0]["tool_diameter_mm"],8)
        self.assertEqual(m["sha256"],t.hashlib.sha256((f/"neck.tap").read_bytes()).hexdigest())
    def test_failures_restore_without_publish(self):
        for failure in ("fail","raise","multi"):
            p=Program(failure)
            with self.assertRaises((ValueError,RuntimeError)):self.post(p)
            self.restored(p);self.assertEqual(list(self.folder.iterdir()),[])
    def test_invalid_operations_rejected(self):
        p=Program();p.op.isToolpathValid=False
        with self.assertRaisesRegex(ValueError,"valid toolpath"):self.post(p)
        self.restored(p);self.assertEqual(list(self.folder.iterdir()),[])
    def test_nesting_duplicates_and_suppressed(self):
        p=Program();p.operations=[types.SimpleNamespace(allOperations=[p.op]),p.op]
        self.assertEqual(len(t.operations(p)),1)
        p.op.isSuppressed=True
        with self.assertRaises(ValueError):self.post(p)
    def test_paths_rejected(self):
        for name in ("../x","x/y","x\\y","x:evil",".."):
            p=Program();p.parameters.itemByName("nc_program_filename").value.value=name
            with self.assertRaises(ValueError):self.post(p)
        self.assertEqual(list(self.folder.iterdir()),[])
    def test_unknown_geometry_is_explicit(self):
        p=Program();p.op.parentSetup.stockMode=7;p.op.parentSetup.parameters=Params()
        m,_=self.post(p);self.assertEqual(m["setups"][0]["geometry_kind"],"bounds_only_not_stock_shape")
        self.assertTrue(m["setups"][0]["warnings"])
    def test_missing_required_output_restores(self):
        p=Program();del p.parameters.values["nc_program_postToFusionTeam"];p.original.pop("nc_program_postToFusionTeam")
        with self.assertRaises(ValueError):self.post(p)
        self.restored(p);self.assertEqual(list(self.folder.iterdir()),[])
    def test_default_post_extension(self):
        p=Program();p.parameters.itemByName("nc_program_nc_extension").value.value=""
        p.original["nc_program_nc_extension"]='""'
        meta,_=self.post(p);self.assertEqual(meta["file"],"neck.tap");self.restored(p)
    def test_fusion_operation_vector(self):
        class Vector:
            def __init__(self,op):self.op=op
            def __iter__(self):return iter((self.op,))
        p=Program();p.operations=Vector(p.op)
        meta,_=self.post(p);self.assertEqual(meta["program"],p.name);self.restored(p)
if __name__=="__main__":unittest.main()

