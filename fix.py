with open("generate_jacobians.py", "r") as f:
    text = f.read()

text = text.replace("epsilon=epsilon", "")
text = text.replace("d1.to_tangent()", "d1.to_tangent()")

with open("generate_jacobians.py", "w") as f:
    f.write(text)
