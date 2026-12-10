"""The explore director: a local model chooses which frontier the rover drives to next (robo-control#122;
docs/director.md).

brief.py     the brief the model is given, the answer schema and the validation of a reply (pure functions)
render.py    the small north-up picture of the known map with the candidates numbered
history.py   a run's decisions: what was offered, chosen, by whom, and what became of each leg
ollama.py    the one outside call: the model over Ollama's /api/chat (standard library only)
ask.py       one decision's question to the model, shared by the service, the staging runs and the live test
service.py   the service: offers in, choices out, status, the published DirectorState
goal.py      the operator's goal from a file or argument; instructions.py the goal and hints sent from a console, kept on disk
"""
