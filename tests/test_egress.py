"""robo/egress.py: camera pictures go only to a local endpoint and a model Ollama serves itself (docs/privacy.md, #162).

The operator's approval file is a temporary one (ROBO_IMAGE_EGRESS_APPROVED_FILE): nothing here reads or writes the real one.
No test sends a request outside this machine: a host that is not local is refused before any connection is made.
"""
from __future__ import annotations

import json

import pytest

from robo import egress
from robo.agent import chat
from robo.labeller import judge, ollama
from robo.testing.director_stub import StubOllama

JPEG = b"\xff\xd8\xff\xc0\x00\x0b\x08\x01\xe6\x02\x88\x01\x01\x11\x00\xff\xd9"
OUTSIDE = "http://203.0.113.9:11434"          # TEST-NET-3: public address space, never contacted here


@pytest.fixture(autouse=True)
def approvals(tmp_path, monkeypatch):
    path = tmp_path / "approved"
    monkeypatch.setenv(egress.APPROVED_ENV, str(path))
    monkeypatch.delenv(egress.LOCAL_CLIENT_ENV, raising=False)
    egress.forget_verdicts()
    yield path
    egress.forget_verdicts()


@pytest.mark.parametrize("host", ["127.0.0.1", "::1", "[::1]", "localhost", "LOCALHOST", "10.1.2.3", "172.16.0.9", "172.31.255.1",
                                  "192.168.2.5", "169.254.9.9", "100.122.143.78", "100.64.0.1", "100.127.255.254", "fd12:3456::1",
                                  "fe80::1", "::ffff:192.168.1.1", "mira.local", "rover.local", "nas.lan", "mac.tail1234.ts.net",
                                  "mac.tail1234.ts.net."])
def test_local_hosts(host):
    assert egress.local_host(host)


@pytest.mark.parametrize("host", ["", "8.8.8.8", "203.0.113.9", "172.32.0.1", "100.63.255.255", "100.128.0.1", "11.0.0.1",
                                  "2001:db8::1", "example.com", "ollama.com", "mira", "local", "evil.local.example.com",
                                  "foo.ts.net.evil.com", "localhost.example.com", "notlocal"])
def test_hosts_that_are_not_local(host):
    assert not egress.local_host(host)


def test_the_operator_can_approve_a_host(approvals):
    assert not egress.local_host("lab-gpu")
    approvals.write_text("# the lab's other GPU box\nhost lab-gpu  # approved 2026-12-12\nhost 203.0.113.9\nmcp-client-images\n")
    assert egress.local_host("lab-gpu") and egress.local_host("LAB-GPU") and egress.local_host("203.0.113.9")
    assert not egress.local_host("lab-gpu2") and not egress.local_host("example.com")
    assert egress.mcp_client_images_approved()
    approvals.write_text("hostile-host evil\n")
    assert not egress.local_host("evil") and not egress.mcp_client_images_approved()


def test_the_refusal_says_what_to_do_and_names_the_file(approvals):
    with pytest.raises(egress.ImageEgressRefused) as e:
        egress.require_image_endpoint("https://pictures.example.com:11434/v1", "camera pictures")
    msg = str(e.value)
    assert "camera pictures not sent" in msg and "host pictures.example.com" in msg and str(approvals) in msg
    egress.require_image_endpoint("http://127.0.0.1:11434")
    egress.require_image_endpoint("mira.local:11434")
    egress.require_image_endpoint("http://[fd00::5]:11434")
    with pytest.raises(egress.ImageEgressRefused):
        egress.require_image_endpoint("")
    approvals.write_text("host pictures.example.com\n")
    egress.require_image_endpoint("https://pictures.example.com:11434/v1")


def test_a_missing_approval_file_approves_nothing(tmp_path, monkeypatch):
    monkeypatch.setenv(egress.APPROVED_ENV, str(tmp_path / "does-not-exist"))
    assert egress.approvals() == [] and not egress.mcp_client_images_approved()


def test_the_default_approval_file_is_the_operators_config(monkeypatch):
    monkeypatch.delenv(egress.APPROVED_ENV)
    assert egress.approved_file().endswith("/.config/robo-control/image-egress-approved")


def test_a_model_forwarded_to_a_cloud_is_refused_whatever_its_name_and_the_verdict_is_kept():
    stub = StubOllama()
    try:
        egress.require_local_model(stub.url, "qwen3.5:ctx96k")
        egress.require_local_model(stub.url, "qwen3.5:ctx96k")
        assert len(stub.shows) == 1, "kept for the process"
        stub.remote_host = "https://ollama.com:443"
        egress.require_local_model(stub.url, "qwen3.5:ctx96k")            # still the kept verdict
        with pytest.raises(egress.ImageEgressRefused, match="forwarded to https://ollama.com:443"):
            egress.require_local_model(stub.url, "innocent-name:latest")
        with pytest.raises(egress.ImageEgressRefused):
            egress.require_local_model(stub.url, "innocent-name:latest")
        assert len(stub.shows) == 2
        n = len(stub.shows)
        for name in ("kimi-k3:cloud", "deepseek-v4-flash:0731-cloud", "X:CLOUD"):
            with pytest.raises(egress.ImageEgressRefused, match="cloud model"):
                egress.require_local_model(stub.url, name)
        assert len(stub.shows) == n, "a cloud name is refused without a request"
    finally:
        stub.close()


def test_remote_model_alone_also_refuses():
    stub = StubOllama()
    stub.remote_model = "kimi-k3"
    try:
        with pytest.raises(egress.ImageEgressRefused, match="forwarded"):
            egress.require_local_model(stub.url, "alias")
    finally:
        stub.close()


def test_no_answer_from_show_is_not_a_verdict_and_not_cached():
    stub = StubOllama()
    url = stub.url
    stub.close()
    with pytest.raises(egress.VerdictUnavailable):
        egress.require_local_model(url, "qwen3.5:ctx96k")
    with pytest.raises(egress.VerdictUnavailable):
        egress.require_local_model(url, "qwen3.5:ctx96k")
    assert egress._verdicts == {}


# --- every client that sends pictures ---------------------------------------------------------------------------
def test_the_labeller_client_sends_no_picture_before_a_positive_verdict():
    stub = StubOllama(reply=lambda b: json.dumps({"objects": []}))
    try:
        c = ollama.Ollama(stub.url, "qwen3.5:ctx96k")
        stub.remote_host = "https://ollama.com"
        with pytest.raises(ollama.PicturesRefused):
            c.ask(JPEG, 648, 486)
        with pytest.raises(ollama.PicturesRefused):
            c.same_object(JPEG, JPEG)
        assert not stub.chats
        with pytest.raises(ollama.ModelError):                   # a PicturesRefused is the error the service already handles
            c.ask(JPEG, 648, 486)
    finally:
        stub.close()


def test_the_labeller_client_refuses_an_endpoint_outside_the_network_before_connecting():
    c = ollama.Ollama(OUTSIDE, "qwen3.5:ctx96k")
    with pytest.raises(ollama.PicturesRefused, match=r"host 203\.0\.113\.9"):
        c.ask(JPEG, 648, 486)
    with pytest.raises(ollama.PicturesRefused):
        c.same_object(JPEG, JPEG)


def test_the_labeller_client_with_a_local_model_sends_the_picture():
    stub = StubOllama(reply=lambda b: json.dumps({"same": True}))
    try:
        c = ollama.Ollama(stub.url, "qwen3.5:ctx96k")
        assert c.same_object(JPEG, JPEG) is True
        assert len(stub.chats) == 1 and len(stub.chats[0]["messages"][0]["images"]) == 2 and len(stub.shows) == 1
    finally:
        stub.close()


def test_the_judge_sends_no_picture_to_a_forwarded_model_or_a_far_endpoint():
    stub = StubOllama(reply=lambda b: json.dumps({"same": True, "reason": "x"}))
    try:
        backend = judge.OllamaJudgeBackend(stub.url, "qwen3.5:ctx96k")
        assert backend.chat([JPEG, JPEG], "p", 5).content
        assert len(stub.chats) == 1
        stub.remote_host = "https://ollama.com"
        egress.forget_verdicts()
        with pytest.raises(ollama.PicturesRefused):
            backend.chat([JPEG, JPEG], "p", 5)
        assert len(stub.chats) == 1
    finally:
        stub.close()
    with pytest.raises(ollama.PicturesRefused):
        judge.OllamaJudgeBackend(OUTSIDE, "qwen3.5:ctx96k").chat([JPEG], "p", 5)


def test_chat_images_are_refused_for_a_far_endpoint_a_forwarded_model_or_an_endpoint_that_cannot_say():
    assert chat.pictures_refusal("http://127.0.0.1:1", "qwen3.5:ctx96k").startswith("camera pictures not shown: cannot tell")
    assert "not on the local network" in chat.pictures_refusal(OUTSIDE, "m")
    stub = StubOllama()
    try:
        assert chat.pictures_refusal(stub.url, "qwen3.5:ctx96k") == ""
        assert "cloud model" in chat.pictures_refusal(stub.url, "kimi-k3:cloud")
        stub.remote_host = "https://ollama.com"
        assert "forwarded" in chat.pictures_refusal(stub.url, "alias")
        assert chat._ollama_root("http://mira.local:11434/v1") == "http://mira.local:11434"
    finally:
        stub.close()


class _Client:
    """Just enough of an MCP client for chat.run: one tool, whose result carries a picture."""
    server = {"instructions": ""}

    def tools(self):
        return [{"name": "get_camera_frame", "description": "", "inputSchema": {"type": "object"}}]

    def call(self, name, args, timeout=0):
        return {"content": [{"type": "text", "text": "a frame"}, {"type": "image", "mimeType": "image/jpeg", "data": "AAAA"}]}


def test_chat_goes_on_with_text_when_pictures_are_refused(monkeypatch):
    posts = []
    script = iter([{"choices": [{"message": {"content": "", "tool_calls": [
        {"id": "1", "function": {"name": "get_camera_frame", "arguments": "{}"}}]}}]},
        {"choices": [{"message": {"content": "done"}}]}])
    monkeypatch.setattr(chat, "post", lambda url, body, key="": (posts.append(body), next(script))[1])
    said = []
    answer = chat.run(_Client(), "look", base_url=OUTSIDE + "/v1", model="m", images=True, out=said.append)
    assert answer == "done"
    assert any("--images ignored" in s and "not on the local network" in s for s in said)
    assert not any("image_url" in json.dumps(p) for p in posts), "no picture went to the model"
    assert any("does not show images" in s for s in said), "the tool result says the run shows no pictures"


def test_chat_shows_pictures_to_a_verified_local_model(monkeypatch):
    stub = StubOllama()
    posts = []
    script = iter([{"choices": [{"message": {"content": "", "tool_calls": [
        {"id": "1", "function": {"name": "get_camera_frame", "arguments": "{}"}}]}}]},
        {"choices": [{"message": {"content": "done"}}]}])
    monkeypatch.setattr(chat, "post", lambda url, body, key="": (posts.append(body), next(script))[1])
    try:
        assert chat.run(_Client(), "look", base_url=stub.url + "/v1", model="qwen3.5:ctx96k", images=True, out=lambda s: None) == "done"
    finally:
        stub.close()
    assert any("image_url" in json.dumps(p) for p in posts)


def test_mcp_pictures_are_allowed_for_a_local_chat_client_only_through_its_own_variable(monkeypatch, approvals):
    assert not egress.mcp_pictures_allowed()
    monkeypatch.setenv(egress.LOCAL_CLIENT_ENV, "1")
    assert egress.mcp_pictures_allowed()
    monkeypatch.delenv(egress.LOCAL_CLIENT_ENV)
    approvals.write_text("mcp-client-images\n")
    assert egress.mcp_pictures_allowed()
