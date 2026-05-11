from __future__ import annotations
import anthropic
from config import LLM_MODEL, ANTHROPIC_API_KEY


class GlobalPlanGenerator:
    def __init__(self, api_key: str | None = None, model: str = LLM_MODEL):
        self.api_key = api_key or ANTHROPIC_API_KEY
        self.model = model

        if not self.api_key:
            raise ValueError("ANTHROPIC_API_KEY is not set.")

        self.client = anthropic.Anthropic(api_key=self.api_key)

    def generate_raw(self, prompt: str) -> str:
        response = self.client.messages.create(
            model=self.model,
            max_tokens=1024,
            messages=[
                {
                    "role": "user",
                    "content": prompt,
                }
            ],
        )
        content = response.content[0].text
        if not content:
            raise ValueError("LLM returned empty content.")
        return content.strip()
