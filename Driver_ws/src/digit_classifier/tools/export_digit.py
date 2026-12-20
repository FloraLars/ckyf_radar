"""Export the six-class MobileNetV2 checkpoint for CPU inference."""
import sys
import torch
from torchvision.models import mobilenet_v2

weights = torch.load(sys.argv[1], map_location="cpu", weights_only=True)["model_state_dict"]
model = mobilenet_v2(weights=None, num_classes=6)
model.load_state_dict({key.removeprefix("backbone."): value for key, value in weights.items()})
model.eval()
torch.onnx.export(model, torch.zeros(1, 3, 64, 64), sys.argv[2],
                  input_names=["rgb"], output_names=["logits"], opset_version=11, dynamo=False)
