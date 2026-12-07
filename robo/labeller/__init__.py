"""The labeller: a local vision model names what the rover's keyframes show and the names go on the map
(robo-control#99; docs/labeller.md).

placement.py  a box's place on the map: bearing, floor distance, occupancy check (pure functions)
reply.py      the prompt, the schema and the reply handling
merge.py      sightings into objects with stable ids; name reconciliation, confidence, fading
ollama.py     the JPEG fetch and the Ollama call (standard library only)
service.py    the service: queue, retries, status, the bus
"""
