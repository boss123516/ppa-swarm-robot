import os
import requests


class LLMProvider:
    def __init__(self, model_name="openai/gpt-oss-20b", base_url="http://localhost:8000", api_key=None):
        self.model_name = model_name
        self.base_url = base_url
        self.api_key = api_key
        self.call_count = 0
        self.total_prompt_tokens = 0
        self.total_completion_tokens = 0
        self.total_tokens = 0

    def print_stats(self):
        if self.call_count == 0:
            print("[LLM Stats] No LLM calls made.")
            return
        avg_total = self.total_tokens / self.call_count
        avg_prompt = self.total_prompt_tokens / self.call_count
        avg_completion = self.total_completion_tokens / self.call_count
        print("\n" + "=" * 50)
        print(f"[LLM Stats] Model: {self.model_name}")
        print(f"  Total calls       : {self.call_count}")
        print(f"  Total tokens      : {self.total_tokens:,}")
        print(f"    - prompt        : {self.total_prompt_tokens:,}")
        print(f"    - completion    : {self.total_completion_tokens:,}")
        print(f"  Average per call  : {avg_total:.1f} tokens")
        print(f"    - prompt        : {avg_prompt:.1f}")
        print(f"    - completion    : {avg_completion:.1f}")
        print("=" * 50)

    def generate(self, prompt: str, response_format: str = "json") -> str:
        """response_format: 'json' (default) or 'text' (for XML/free-form output)."""
        try:
            headers = {"Content-Type": "application/json"}
            if self.api_key:
                headers["Authorization"] = f"Bearer {self.api_key}"

            is_reasoning = self.model_name.startswith(("o1", "o3", "o4"))

            payload = {
                "model": self.model_name,
                "messages": [{"role": "user", "content": prompt}],
                "max_completion_tokens": 8192,
            }
            # JSON 강제는 json 모드에서만 (XML 출력 시 비활성화)
            if response_format == "json":
                payload["response_format"] = {"type": "json_object"}
            if not is_reasoning:
                payload["temperature"] = 0
                payload["seed"] = 42

            response = requests.post(
                f"{self.base_url}/v1/chat/completions",
                headers=headers,
                json=payload,
                timeout=300,
            )
            data = response.json()

            if "error" in data:
                err = data["error"]
                print(f"[LLM] API Error: {err.get('message', err)}")
                return ""
            if "choices" not in data:
                print(f"[LLM] Unexpected response: {data}")
                return ""

            usage = data.get("usage", {})
            pt = usage.get('prompt_tokens', 0) or 0
            ct = usage.get('completion_tokens', 0) or 0
            tt = usage.get('total_tokens', 0) or 0
            self.call_count += 1
            self.total_prompt_tokens += pt
            self.total_completion_tokens += ct
            self.total_tokens += tt
            print(f"[LLM] tokens: prompt={pt}, completion={ct}, total={tt}")
            message = data["choices"][0]["message"]
            thinking = (message.get("reasoning_content")
                        or message.get("reasoning")
                        or message.get("thinking") or "")
            if thinking:
                print(f"[LLM thinking]\n{thinking}\n[end thinking]")
            return message["content"]
        except Exception as e:
            print(f"[LLM] Error: {e}")
            return ""


def create_llm_provider(config: dict) -> LLMProvider:
    llm_config = config.get("llm", {})
    model_name = llm_config.get("model_name", "openai/gpt-oss-20b")
    base_url = llm_config.get("base_url", "http://localhost:8000")
    api_key = llm_config.get("api_key") or os.getenv("OPENAI_API_KEY")
    return LLMProvider(model_name=model_name, base_url=base_url, api_key=api_key)
