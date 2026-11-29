"""Export the trained geometry ensemble; requires mlfordcm, torch, onnx and onnxruntime."""

import argparse
import hashlib
from pathlib import Path

import onnx
import torch
from mlfordcm import SOLVERS
from mlfordcm.hybrid_model import HybridConfig, HybridSelector
from onnxruntime.tools.convert_onnx_models_to_ort import (
    OptimizationStyle,
    convert_onnx_models_to_ort,
)
from torch import nn


class SolverSelector(nn.Module):
    def __init__(self, artifact):
        super().__init__()
        self.models = nn.ModuleList()
        for member in artifact["members"]:
            config = HybridConfig(**member["config"])
            if config.use_jacobian:
                raise ValueError("Expected a geometry-only ensemble")
            model = HybridSelector(config)
            model.load_state_dict(member["weights"])
            self.models.append(model.eval())
        for name in ("node", "numerical"):
            for statistic, value in artifact["preprocessor"][name + "_stats"].items():
                self.register_buffer(name + "_" + statistic, value)
        self.policy = artifact["policy"]
        self.temperature = artifact["temperature"]

    def normalize(self, values, name):
        finite = torch.isfinite(values)
        normalized = ((values - getattr(self, name + "_mean"))
                      / getattr(self, name + "_std")).clamp(-20, 20)
        return torch.cat((torch.where(finite, normalized, 0), finite.float()), dim=-1)

    def forward(self, node_values, node_types, edge_index, edge_types, numerical, target):
        node_values = self.normalize(node_values, "node")
        numerical = self.normalize(numerical, "numerical")
        source, destination = edge_index[0], edge_index[1]
        scores, successes = [], []
        for model in self.models:
            nodes = model.geometry_type(node_types) + model.geometry_input(node_values)
            edges = model.geometry_edge(edge_types)
            for layer in model.geometry_layers:
                messages = layer.message(torch.cat((nodes[source], nodes[destination], edges), dim=-1))
                total = torch.zeros_like(nodes).scatter_add(
                    0, destination.unsqueeze(1).expand_as(messages), messages)
                degree = torch.zeros_like(nodes[:, :1]).scatter_add(
                    0, destination.unsqueeze(1), torch.ones_like(messages[:, :1]))
                nodes = layer.norm(layer.update(total / degree.clamp_min(1), nodes))
            geometry = model.geometry_readout(torch.cat((nodes.mean(0, keepdim=True), nodes[target]), -1))
            branches = torch.stack((geometry, torch.zeros_like(geometry), model.numerical(numerical)), 1)
            logits = model.gate(branches.flatten(1))
            logits = logits.masked_fill(torch.tensor([False, True, False]), -torch.inf)
            fused = model.fusion((branches * logits.softmax(1).unsqueeze(-1)).flatten(1))
            scores.append(model.score_head(fused))
            successes.append(model.success_head(fused))
        scores = torch.stack(scores)
        probabilities = (torch.stack(successes).mean(0) / self.temperature).sigmoid()
        relative = scores - scores[:, :, :1]
        advantage = relative.mean(0) - self.policy["uncertainty"] * relative.std(0, unbiased=False)
        advantage = advantage - self.policy["risk_weight"] * (probabilities[:, :1] - probabilities).clamp_min(0)
        eligible = ((probabilities >= self.policy["threshold"]) & torch.isfinite(advantage)
                    & (advantage > self.policy["margin"]))
        eligible = eligible & torch.tensor([False, True, True, True])
        choice = advantage.masked_fill(~eligible, -torch.inf).argmax(1)
        if self.policy["lm_only"]:
            return torch.zeros_like(choice)
        return torch.where(eligible.any(1), choice, 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    artifact = torch.load(args.checkpoint, map_location="cpu", weights_only=True)
    if artifact.get("kind") != "mlfordcm-hybrid-ensemble" or artifact["solvers"] != list(SOLVERS):
        raise ValueError("Unsupported solver ensemble")
    model = SolverSelector(artifact).eval()
    inputs = (torch.zeros(3, 11), torch.zeros(3, dtype=torch.long),
              torch.tensor([[0, 1, 0, 2], [1, 0, 2, 0]]), torch.zeros(4, dtype=torch.long),
              torch.zeros(1, len(artifact["preprocessor"]["numerical_names"])), torch.tensor([0]))
    names = ["node_values", "node_types", "edge_index", "edge_types", "numerical", "target"]
    dynamic = {"node_values": {0: "nodes"}, "node_types": {0: "nodes"},
               "edge_index": {1: "edges"}, "edge_types": {0: "edges"}}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    torch.onnx.export(model, inputs, args.output, input_names=names, output_names=["solver"],
                      dynamic_axes=dynamic, opset_version=18, dynamo=False)
    exported = onnx.load(args.output)
    metadata = {"source_sha256": hashlib.sha256(args.checkpoint.read_bytes()).hexdigest(),
                "solvers": ",".join(SOLVERS), "schema": "mlfordcm-geometry-1"}
    for kind in ("node", "edge"):
        metadata.update({kind + "." + name: str(index)
                         for name, index in artifact["preprocessor"][kind + "_vocab"].items()})
    onnx.helper.set_model_props(exported, metadata)
    onnx.checker.check_model(exported)
    onnx.save(exported, args.output)
    convert_onnx_models_to_ort(args.output, optimization_styles=[OptimizationStyle.Fixed],
                             enable_type_reduction=True)
    config = args.output.with_suffix(".required_operators_and_types.config")
    config.write_text(config.read_text().replace(str(args.output.with_suffix(".ort").resolve()),
                                                args.output.with_suffix(".ort").name))


if __name__ == "__main__":
    main()
