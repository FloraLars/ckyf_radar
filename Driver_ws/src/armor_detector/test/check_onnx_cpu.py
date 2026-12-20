"""Check the legacy FP16 armor export on CPU. The model on disk is unchanged."""
import sys

import numpy as np
import onnx
import onnxruntime as ort
from onnx import TensorProto, helper

model = onnx.load(sys.argv[1])
nodes = []
for node in model.graph.node:
    if node.op_type != "Range":
        nodes.append(node)
        continue
    # Opset 20 Range rejects half precision. Keep the original output type.
    original = node.output[0]
    for i, src in enumerate(node.input):
        dst = f"{original}_arg{i}"
        nodes.append(helper.make_node("Cast", [src], [dst], to=TensorProto.FLOAT))
        node.input[i] = dst
    node.output[0] = original + "_float"
    nodes.append(node)
    nodes.append(helper.make_node("Cast", [node.output[0]], [original], to=TensorProto.FLOAT16))
del model.graph.node[:]
model.graph.node.extend(nodes)
net = ort.InferenceSession(model.SerializeToString(), providers=["CPUExecutionProvider"])
image = np.zeros((1, 3, 192, 192), dtype=np.float16)
output = net.run(None, {net.get_inputs()[0].name: image})[0]
assert output.shape == (1, 7, 756) and np.isfinite(output).all()
print("CPU armor output", output.shape)
