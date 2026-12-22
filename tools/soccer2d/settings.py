"""The robots' own PlayBall settings, as soccer2d arguments.

Which key of PlayBall.yaml sets which field is read from PlayBall.cpp, so there is no second list to keep up to date.
"""

import ast
import math
import os
import re

import yaml

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PLAY_BALL = os.path.join(REPO, "module/strategy/PlayBall")


def number(value):
    """A YAML value as a number. Angles can be written as sums, e.g. 45 * pi / 180."""
    if isinstance(value, bool):
        return float(value)
    if isinstance(value, (int, float)):
        return float(value)
    tree = ast.parse(str(value), mode="eval")
    allowed = (ast.Expression, ast.BinOp, ast.UnaryOp, ast.Constant, ast.Name, ast.operator, ast.unaryop, ast.Load)
    if not all(isinstance(node, allowed) for node in ast.walk(tree)):
        raise ValueError(f"not a number: {value}")
    return float(eval(compile(tree, "yaml", "eval"), {"__builtins__": {}}, {"pi": math.pi}))


def play_ball_settings(path=os.path.join(PLAY_BALL, "data/config/PlayBall.yaml")):
    """{field of play_ball::Config: value} for every number PlayBall.cpp loads"""
    with open(path) as f:
        config = yaml.safe_load(f)
    with open(os.path.join(PLAY_BALL, "src/PlayBall.cpp")) as f:
        source = f.read()
    nodes = dict(re.findall(r'const auto& (\w+)\s*=\s*config\["(\w+)"\];', source))
    settings = {}
    for field, node, key, index in re.findall(
        r'\bc\.([\w.]+)\s*=\s*(\w+)\["(\w+)"\](?:\[(\d)\])?\.as<(?:double|bool)>', source
    ):
        if key not in config.get(nodes[node], {}):
            continue  # a setting an older file doesn't have
        value = config[nodes[node]][key]
        settings[field] = number(value[int(index)] if index else value)
    return settings
