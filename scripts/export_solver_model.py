"""Export the trained cache/graph/QR ensemble; requires mlfordcm, torch, onnx and onnxruntime."""

import argparse
import hashlib
import json
from pathlib import Path

import onnx
import torch
from onnxruntime.tools.convert_onnx_models_to_ort import (
    OptimizationStyle,
    convert_onnx_models_to_ort,
)
from torch import nn

from mlfordcm import SOLVERS
from mlfordcm.cache_graph_model import CacheGraphSelector, create_model


class SolverSelector(nn.Module):
    def __init__(self, artifact):
        super().__init__()
        self.models = nn.ModuleList()
        for member in artifact["members"]:
            if member["config"].get("use_jacobian", False):
                raise ValueError("Expected a geometry-only ensemble")
            model = create_model(member["config"])
            model.load_state_dict(member["weights"])
            self.models.append(model.eval())
        for name in ("node", "numerical"):
            for statistic, value in artifact["preprocessor"][name + "_stats"].items():
                self.register_buffer(name + "_" + statistic, value)
        self.policy = artifact["policy"]
        self.temperature = artifact["temperature"]
        self.selection_kind = artifact.get("selection_kind", "rank")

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
            if isinstance(model, CacheGraphSelector):
                fused = model.numerical(numerical)
                correction = model.geometry_heads(geometry).split(4, dim=-1)
                scores.append(model.score_head(fused) + 0.1 * correction[0])
                successes.append(model.success_head(fused) + 0.1 * correction[1])
            else:
                branches = torch.stack((geometry, torch.zeros_like(geometry), model.numerical(numerical)), 1)
                logits = model.gate(branches.flatten(1))
                logits = logits.masked_fill(torch.tensor([False, True, False]), -torch.inf)
                fused = model.fusion((branches * logits.softmax(1).unsqueeze(-1)).flatten(1))
                scores.append(model.score_head(fused))
                successes.append(model.success_head(fused))
        scores = torch.stack(scores)
        probabilities = (torch.stack(successes).mean(0) / self.temperature).sigmoid()
        original_probabilities = probabilities
        if "success_margin" in self.policy:
            allowed = probabilities >= probabilities[:, :1] + self.policy["success_margin"]
            allowed = allowed | torch.tensor([True, False, False, False])
            probabilities = torch.where(allowed, probabilities, 0)
        relative = scores - scores[:, :, :1]
        advantage = relative.mean(0) - self.policy["uncertainty"] * relative.std(0, unbiased=False)
        advantage = advantage - self.policy["risk_weight"] * (probabilities[:, :1] - probabilities).clamp_min(0)
        eligible = ((probabilities >= self.policy["threshold"]) & torch.isfinite(advantage)
                    & (advantage > self.policy["margin"]))
        eligible = eligible & torch.tensor([False, True, True, True])
        choice = advantage.masked_fill(~eligible, -torch.inf).argmax(1)
        if self.policy["lm_only"]:
            return torch.zeros_like(choice)
        choice = torch.where(eligible.any(1), choice, 0)
        if self.selection_kind == "conditional-rank":
            probability = original_probabilities
            alternative = probability.masked_fill(torch.tensor([True, False, False, False]), -torch.inf).argmax(1)
            confidence = torch.where(probability[:, 1] >= probability[:, 2], probability[:, 1], probability[:, 2])
            confidence = torch.where(confidence >= probability[:, 3], confidence, probability[:, 3])
            prefer = ((torch.tensor(0.5) > probability[:, 0]) & (confidence >= 0.5)
                      & (confidence - probability[:, 0] > self.policy["rescue_margin"]))
            choice = torch.where(prefer, alternative, choice)
        if "maximum_graph_nodes" in self.policy:
            count = (node_types >= 0).to(torch.int64).sum()
            choice = torch.where(count > self.policy["maximum_graph_nodes"], 0, choice)
        return choice


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    artifact = torch.load(args.checkpoint, map_location="cpu", weights_only=True)
    if artifact.get("kind") != "mlfordcm-hybrid-ensemble" or artifact["solvers"] != list(SOLVERS):
        raise ValueError("Unsupported solver ensemble")
    if artifact.get("selection_kind", "rank") not in ("rank", "conditional-rank"):
        raise ValueError("This exporter supports rank policies only")
    if artifact.get("schema") != "dcm-cache-graph-qr-1" or len(artifact["preprocessor"]["numerical_names"]) != 140:
        raise ValueError("Expected the dcm-cache-graph-qr-1 feature schema")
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
                "solvers": ",".join(SOLVERS), "schema": artifact["schema"],
                "training_fingerprint": artifact["fingerprint"],
                "numerical_names": json.dumps(artifact["preprocessor"]["numerical_names"])}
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
