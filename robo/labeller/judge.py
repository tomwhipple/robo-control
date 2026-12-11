"""The same-item judge: two views in, "are these one physical item?" out (docs/labeller.md, "The judge").

The model call sits behind `JudgeBackend`, so tests and replays use a fake and a later backend (a decision model that
answers a typed yes/no in one forward pass with a probability per option; an embedding model's cosine) is another
class with the same `chat` shape or its own scorer in pairscore.py. `SameItemJudge` turns a backend's reply into a
`Judgement`: the boolean, the model's log-odds when the API returns token log-probabilities for the answer, and the
one-line reason (for the log; the labeller never acts on it). Verdicts are cached per pair of views (a pair is asked
once, whatever the order), and a `Budget` bounds how many requests a consolidation pass may spend so the live
labelling is not starved of the GPU.

Local models only: `OllamaJudgeBackend` refuses what `ollama.Ollama` refuses (a cloud model or endpoint).
"""
from __future__ import annotations

import base64
import json
import math
import time
from dataclasses import dataclass
from typing import Protocol

from robo.labeller import appearance, ollama

PROMPT_CROPS = (
    "Image 1 and image 2 are crops from a small rover's camera, taken from different places, possibly from different "
    "sides of the item. Are they the same single physical item (this very box, this very chair), not merely the same "
    "kind of item? Compare shape, colour, markings, material and apparent size; a different item of the same kind is "
    'a no. Reply with JSON {"same": true or false, "reason": "one short sentence"} and nothing else.')
PROMPT_CONTEXT = (
    "Images 1 and 2 are crops from a small rover's camera, taken from different places, possibly from different sides "
    "of the item. Images 3 and 4 are the whole pictures they were cut from (the crop is outlined in red), for the "
    "surroundings. Are crops 1 and 2 the same single physical item (this very box, this very chair), not merely the "
    "same kind of item? Compare shape, colour, markings, material, apparent size and what stands around it; a "
    'different item of the same kind is a no. Reply with JSON {"same": true or false, "reason": "one short sentence"} '
    "and nothing else.")
SCHEMA = {"type": "object", "properties": {"same": {"type": "boolean"}, "reason": {"type": "string"}},
          "required": ["same", "reason"]}


@dataclass
class BackendReply:
    content: str
    logprobs: list | None = None      # Ollama's per-token list: [{"token", "logprob", "top_logprobs": [...]}]
    seconds: float = 0.0


@dataclass
class Judgement:
    same: bool | None             # None: no usable answer
    logit: float | None = None    # log-odds of "same" from the answer token's probabilities, when given
    reason: str = ""
    seconds: float = 0.0
    cached: bool = False


class JudgeBackend(Protocol):
    name: str

    def chat(self, images: list[bytes], prompt: str, timeout_s: float) -> BackendReply: ...


class OllamaJudgeBackend:
    """A local vision model through Ollama's /api/chat, the answer constrained to the JSON schema."""

    def __init__(self, host: str = ollama.DEFAULT_HOST, model: str = ollama.DEFAULT_MODEL, *,
                 num_ctx: int | None = ollama.DEFAULT_NUM_CTX, keep_alive: str = "2m", logprobs: bool = True,
                 timeout_s: float = 60.0) -> None:
        self.client = ollama.Ollama(host, model, num_ctx=num_ctx, keep_alive=keep_alive, timeout_s=timeout_s)
        self.name = model
        self.logprobs = logprobs

    def chat(self, images: list[bytes], prompt: str, timeout_s: float = 60.0) -> BackendReply:
        c = self.client
        body = {"model": c.model, "stream": False, "think": False, "keep_alive": c.keep_alive, "format": SCHEMA,
                "options": {"temperature": 0, "seed": c.seed, "num_predict": 80,
                            **({"num_ctx": c.num_ctx} if c.num_ctx else {})},
                "messages": [{"role": "user", "content": prompt,
                              "images": [base64.b64encode(i).decode() for i in images]}]}
        if self.logprobs:
            body["logprobs"] = True
            body["top_logprobs"] = 5
        t0 = time.monotonic()
        r = c._post("/api/chat", body, timeout_s)
        return BackendReply(r.get("message", {}).get("content", ""), r.get("logprobs"), time.monotonic() - t0)


def answer_logit(logprobs: list | None) -> float | None:
    """log P(true) - log P(false) at the token that carries the boolean, or None when the reply has no log-probs."""
    if not logprobs:
        return None
    for i, tok in enumerate(logprobs):
        text = str(tok.get("token", "")).strip().lower()
        if text in ("true", "false"):
            # the same word comes as several tokens (' true', 'true'): their probabilities add (not overwrite)
            mass = {"true": 0.0, "false": 0.0}
            alts = [(str(t.get("token", "")).strip().lower(), float(t.get("logprob", -30.0)))
                    for t in tok.get("top_logprobs", [])]
            for word, lpv in alts:
                if word in mass:
                    mass[word] += math.exp(lpv)
            if mass[text] == 0.0:
                mass[text] = math.exp(float(tok.get("logprob", -30.0)))
            yes, no = max(mass["true"], 1e-13), max(mass["false"], 1e-13)
            return max(-12.0, min(12.0, math.log(yes) - math.log(no)))
    return None


def parse(reply: BackendReply) -> Judgement:
    try:
        d = json.loads(reply.content)
        same = d.get("same")
        reason = str(d.get("reason", ""))[:200]
    except (ValueError, AttributeError):
        return Judgement(None, None, "", reply.seconds)
    if not isinstance(same, bool):
        return Judgement(None, None, reason, reply.seconds)
    logit = answer_logit(reply.logprobs)
    if logit is None:
        logit = 2.0 if same else -2.0           # no probabilities from the API: a confident-sounding yes or no
    return Judgement(same, logit, reason, reply.seconds)


class Budget:
    """At most `n` requests per pass; `reset()` starts the next pass."""

    def __init__(self, n: int) -> None:
        self.n, self.left = n, n

    def reset(self) -> None:
        self.left = self.n

    def take(self) -> bool:
        if self.left <= 0:
            return False
        self.left -= 1
        return True


class SameItemJudge:
    def __init__(self, backend: JudgeBackend, *, with_context: bool = False, timeout_s: float = 60.0) -> None:
        self.backend = backend
        self.with_context = with_context
        self.timeout_s = timeout_s
        self.cache: dict[tuple[int, int], Judgement] = {}
        self.asked = 0
        self.failed = 0
        self.seconds = 0.0

    def judge(self, a: appearance.View, b: appearance.View, budget: Budget | None = None) -> Judgement | None:
        """The verdict for two views: from the cache, else asked of the model (None when the budget is spent or the
        model fails: the pair stays undecided)."""
        key = (min(a.uid, b.uid), max(a.uid, b.uid))
        got = self.cache.get(key)
        if got is not None:
            return Judgement(got.same, got.logit, got.reason, got.seconds, cached=True)
        if budget is not None and not budget.take():
            return None
        images = [a.crop_jpeg, b.crop_jpeg]
        prompt = PROMPT_CROPS
        if self.with_context and a.context_jpeg and b.context_jpeg:
            images += [a.context_jpeg, b.context_jpeg]
            prompt = PROMPT_CONTEXT
        try:
            reply = self.backend.chat(images, prompt, self.timeout_s)
        except ollama.ModelError:
            self.failed += 1
            return None
        self.asked += 1
        self.seconds += reply.seconds
        j = parse(reply)
        if j.same is not None:
            self.cache[key] = j
        else:
            self.failed += 1
        return j

    def judge_tracks(self, a_views: list, b_views: list, budget: Budget | None = None) -> Judgement | None:
        """The pair of views, one of each object, that shows the most (the larger crops, the most different
        viewpoints are not looked for here: the first pair the cache or budget allows)."""
        if not a_views or not b_views:
            return None
        va = max(a_views, key=lambda v: v.area)
        vb = max(b_views, key=lambda v: v.area)
        return self.judge(va, vb, budget)


def logit_of_probability(p: float) -> float:
    p = max(1e-6, min(1 - 1e-6, p))
    return math.log(p / (1 - p))
