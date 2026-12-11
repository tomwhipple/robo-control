"""Drive the agent interface with any model behind an OpenAI-compatible Chat Completions endpoint: a local
one (Ollama, llama.cpp's server, LM Studio, vLLM) or a hosted one (docs/agent.md).

    python -m robo.agent.chat --base-url http://localhost:11434/v1 --model qwen3.5:ctx96k \\
        "Drive the rover to 1 m from the wall ahead, then stop." -- --sim

It starts the MCP server (`python -m robo.agent` with the arguments after `--`), offers the model its
tools as functions, runs the tool calls the model makes, and prints the model's final answer. The model
sees camera frames only with --images (a vision model; the frame is sent to the endpoint). Standard
library only.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import urllib.parse
import urllib.request
from typing import Any, Callable

from robo import egress
from robo.agent.client import Client, result_text

SYSTEM = "You control lab robots through the tools you are given. Be brief. Report what you did and what you saw."


def openai_tools(tools: list[dict[str, Any]]) -> list[dict[str, Any]]:
    return [{"type": "function", "function": {"name": t["name"], "description": t.get("description", ""),
                                               "parameters": t.get("inputSchema", {"type": "object"})}}
            for t in tools]


def post(url: str, body: dict[str, Any], api_key: str = "", timeout: float = 600.0) -> dict[str, Any]:
    req = urllib.request.Request(url, data=json.dumps(body).encode(), method="POST",
                                 headers={"Content-Type": "application/json",
                                          **({"Authorization": f"Bearer {api_key}"} if api_key else {})})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read())


def _ollama_root(base_url: str) -> str:
    """`http://host:11434/v1` -> `http://host:11434` (where Ollama's /api/show is)."""
    u = urllib.parse.urlsplit(base_url if "://" in base_url else "http://" + base_url)
    return f"{u.scheme}://{u.netloc}"


def pictures_refusal(base_url: str, model: str) -> str:
    """Why camera pictures may not be shown to `model` at `base_url` ("" when they may): the endpoint must be on the local
    network (or approved) and, for an Ollama, the model must be served by it and not forwarded to a cloud (robo.egress).
    An endpoint that is not an Ollama cannot say, so pictures are not shown to it."""
    try:
        egress.require_pictures_ok(base_url, model, "camera pictures")
    except egress.ImageEgressRefused as e:
        return str(e)
    except egress.VerdictUnavailable as e:
        return f"camera pictures not shown: cannot tell whether the model is local ({e})"
    return ""


def run(client: Client, prompt: str, *, base_url: str, model: str, api_key: str = "", max_turns: int = 40,
        images: bool = False, out: Callable[[str], None] = lambda s: print(s, file=sys.stderr, flush=True)) -> str:
    """The chat loop; returns the model's final text."""
    if images:
        why = pictures_refusal(_ollama_root(base_url), model)
        if why:
            out(f"--images ignored: {why}. The run goes on with text only.")
            images = False
    instructions = client.server.get("instructions", "")
    messages: list[dict[str, Any]] = [{"role": "system", "content": SYSTEM + ("\n\n" + instructions if instructions else "")},
                                      {"role": "user", "content": prompt}]
    tools = openai_tools(client.tools())
    url = base_url.rstrip("/") + "/chat/completions"
    for _ in range(max_turns):
        reply = post(url, {"model": model, "messages": messages, "tools": tools}, api_key)
        msg = reply["choices"][0]["message"]
        calls = msg.get("tool_calls") or []
        messages.append({"role": "assistant", "content": msg.get("content") or "",
                         **({"tool_calls": calls} if calls else {})})
        if not calls:
            return msg.get("content") or ""
        pictures = []
        for tc in calls:
            fn = tc.get("function", {})
            try:
                args = fn.get("arguments") or {}
                args = json.loads(args) if isinstance(args, str) else args
            except ValueError:
                args = None
            if not isinstance(args, dict):
                content = f"error: the arguments of {fn.get('name')} are not a JSON object"
            else:
                out(f"tool {fn.get('name')} {json.dumps(args)}")
                result = client.call(fn.get("name", ""), args, timeout=120)
                content = ("ERROR: " if result.get("isError") else "") + result_text(result)
                for c in result.get("content", []):
                    if c.get("type") == "image":
                        if images:
                            pictures.append(f"data:{c['mimeType']};base64,{c['data']}")
                        else:
                            content += "\n(a camera image was returned; this run does not show images to the model)"
                out("  -> " + content.replace("\n", "\n     "))
            messages.append({"role": "tool", "tool_call_id": tc.get("id", ""), "content": content})
        if pictures:
            messages.append({"role": "user", "content": [{"type": "text", "text": "The camera image(s):"}]
                             + [{"type": "image_url", "image_url": {"url": u}} for u in pictures]})
    return "(stopped after --max-turns model turns)"


def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    server_args: list[str] = []
    if "--" in argv:
        i = argv.index("--")
        argv, server_args = argv[:i], argv[i + 1:]
    ap = argparse.ArgumentParser(prog="python -m robo.agent.chat", description=__doc__.strip().splitlines()[0])
    ap.add_argument("prompt", help="what the agent should do")
    ap.add_argument("--base-url", default="http://localhost:11434/v1",
                    help="OpenAI-compatible API base (default: Ollama on this machine)")
    ap.add_argument("--model", required=True)
    ap.add_argument("--api-key-env", default="OPENAI_API_KEY", help="environment variable holding the API key, "
                                                                    "if the endpoint needs one")
    ap.add_argument("--max-turns", type=int, default=40)
    ap.add_argument("--images", action="store_true", help="show camera frames to the model (a vision model)")
    args = ap.parse_args(argv)
    env = None
    if args.images and not pictures_refusal(_ollama_root(args.base_url), args.model):
        # the model is verified local: the server it starts may return pictures to it (robo.egress.mcp_pictures_allowed)
        env = {**os.environ, egress.LOCAL_CLIENT_ENV: "1"}
    client = Client([sys.executable, "-m", "robo.agent", *server_args], name=f"chat:{args.model}", env=env)
    try:
        print(run(client, args.prompt, base_url=args.base_url, model=args.model,
                  api_key=os.environ.get(args.api_key_env, ""), max_turns=args.max_turns, images=args.images))
    finally:
        client.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
