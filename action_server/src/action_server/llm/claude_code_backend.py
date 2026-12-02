"""The claude_code_backend of the planner now lives in llm_client (LLM_PLANNING_DISCUSSION.md 5e, 36c); kept here for the planner's imports"""
from llm_client.claude_code_backend import *  # noqa: F401,F403
from llm_client import claude_code_backend as _moved

globals().update({k: v for k, v in vars(_moved).items() if not k.startswith("__")})
