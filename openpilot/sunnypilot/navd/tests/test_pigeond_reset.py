"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import ast
import importlib.util
from pathlib import Path


def pigeond() -> ast.Module:
  return ast.parse(Path(importlib.util.find_spec('openpilot.system.ubloxd').submodule_search_locations[0], 'pigeond.py').read_text())


def test_the_factory_reset_has_what_it_calls():
  # The u-blox on the comma 4 heard no satellites until a factory reset at every start (FACTORY_RESET); that reset clears
  # the chip's configuration and flash backup through TTYPigeon.reset_device, which upstream removed once as unused
  tree = pigeond()
  pigeon = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == 'TTYPigeon')
  assert 'reset_device' in {node.name for node in pigeon.body if isinstance(node, ast.FunctionDef)}
  reset = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == 'factory_reset')
  assert any(isinstance(node, ast.Attribute) and node.attr == 'reset_device' for node in ast.walk(reset))
  assert any(isinstance(node, ast.Assign) and any(getattr(t, 'id', None) == 'FACTORY_RESET' for t in node.targets)
             and getattr(node.value, 'value', None) is True for node in tree.body)
