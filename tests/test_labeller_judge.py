"""The same-item judge (robo/labeller/judge.py): the log-odds of the model's boolean answer."""
import math

from robo.labeller import judge


def tok(token, logprob, tops):
    return {"token": token, "logprob": logprob, "top_logprobs": [{"token": t, "logprob": lp} for t, lp in tops]}


# Ollama's token list for {"same": true, ...}: the boolean is ' true' (with a space) and its top alternatives include the
# same word without the space at a tiny probability, which once overwrote the real one.
def reply(answer_tops, sampled=" true"):
    return [tok('{"', -0.01, [('{"', -0.01)]), tok("same", 0.0, [("same", 0.0)]), tok('":', 0.0, [('":', 0.0)]),
            tok(sampled, answer_tops[0][1], answer_tops)]


def test_a_two_token_true_is_not_overwritten_by_its_unlikely_twin():
    lg = judge.answer_logit(reply([(" true", -0.0), (" false", -12.52), ("true", -17.14)]))
    assert lg is not None and lg > 11.0           # confident yes (it was -10 with the overwrite)


def test_a_false_answer_is_negative():
    lg = judge.answer_logit(reply([(" false", -0.01), (" true", -4.6), ("false", -15.0)], sampled=" false"))
    assert lg is not None and lg < -4.0


def test_the_twins_add_up():
    both = judge.answer_logit(reply([(" true", math.log(0.3)), ("true", math.log(0.3)), (" false", math.log(0.4))]))
    assert abs(both - math.log(0.6 / 0.4)) < 1e-6


def test_no_logprobs_gives_none_and_the_sign_of_the_answer_is_used():
    assert judge.answer_logit(None) is None
    j = judge.parse(judge.BackendReply('{"same": true, "reason": "x"}', None, 0.1))
    assert j.same is True and j.logit == 2.0
    j = judge.parse(judge.BackendReply('{"same": false, "reason": "x"}', None, 0.1))
    assert j.same is False and j.logit == -2.0


def test_the_logit_agrees_with_the_answer():
    r = judge.BackendReply('{"same": true, "reason": "x"}', reply([(" true", -0.0), (" false", -12.5), ("true", -17.0)]), 0.1)
    j = judge.parse(r)
    assert j.same is True and j.logit > 0
