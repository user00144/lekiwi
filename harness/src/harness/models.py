"""The planner model used when --model is not given.

The planner runs in an isolated Codex home, so ~/.codex/config.toml does not apply; naming the model here also
puts the real name in every run record.
"""
DEFAULT_MODEL = 'gpt-6.3-astra'
