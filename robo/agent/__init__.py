"""The agent interface: an MCP server over the bus (docs/agent.md).

    python -m robo.agent --sim          # tools for the running simulator, over stdio

`mcp` is the protocol (stdio JSON-RPC, standard library only), `interface` the tools on the bus,
`client` a minimal MCP client, `chat` a model behind an OpenAI-compatible endpoint driving the tools.
"""
