import symforce.symbolic as sf
from symforce.codegen import codegen, CppConfig

def test_func(R: sf.Rot3, epsilon: sf.Scalar) -> sf.V3:
    return sf.V3(R.to_tangent(epsilon=epsilon))

cg = codegen.Codegen.function(func=test_func, config=CppConfig())
cg.generate_function(output_dir="test_epsilon_out", skip_directory_nesting=True)
