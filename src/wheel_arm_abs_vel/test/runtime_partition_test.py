#!/usr/bin/env python3
"""Regression guards: physical-core collision and unavailable CPUs in runtime_partition."""
import copy, importlib.util, json, tempfile, unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def load(name,path):
    spec=importlib.util.spec_from_file_location(name,str(ROOT/path));m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
partition=load('partition','scripts/runtime_partition.py')
PROFILE=json.loads((ROOT/'config/runtime_partition.json').read_text())
class Regression(unittest.TestCase):
    def test_smt_and_unavailable_cpus_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);(root/'online').write_text('0-15');(root/'isolated').write_text('2,3,7,14,15')
            for cpu in range(16):
                p=root/('cpu%d/topology'%cpu);p.mkdir(parents=True);(p/'thread_siblings_list').write_text(str(cpu))
            partition.validate(PROFILE,root)
            (root/'cpu4/topology/thread_siblings_list').write_text('3,4')
            with self.assertRaisesRegex(ValueError,'physical core shared'):partition.validate(PROFILE,root)
            (root/'cpu4/topology/thread_siblings_list').write_text('4')
            invalid=copy.deepcopy(PROFILE);invalid['mapper_cpus']=[16]
            with self.assertRaisesRegex(ValueError,'unavailable'):partition.validate(invalid,root)
if __name__=='__main__':unittest.main()
