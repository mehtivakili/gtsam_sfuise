import symforce.symbolic as sf
from symforce.codegen import codegen, CppConfig
import os

def my_func(q: sf.V4) -> sf.V1:
    R = sf.Rot3.from_storage(q)
    return sf.V1(R.to_tangent()[0])

cg = codegen.Codegen.function(func=my_func, config=CppConfig())
print(cg.generate_function(skip_directory_nesting=True).generated_files)
