"""Typed schema of config/*.yaml: one module per YAML file, named after it, plus field_types.

To add a key to config/<name>.yaml, add the field to the dataclass in schema/<name>.py; unknown keys fail at load.
"""
