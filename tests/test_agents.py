import pytest
from chessgame.game import ChessGame
from chessgame.agents import Agent, RandomAgent, load_agent

def test_random_agent_plays_legal_moves():
    g, a = ChessGame(max_plies=60), RandomAgent(seed=0)
    while not g.state.is_over:
        m = a.select_move(g.state); assert m in g.state.legal_moves; g.step(m)

def test_random_agent_seeded_is_deterministic():
    def moves(seed):
        g, a, out = ChessGame(), RandomAgent(seed=seed), []
        for _ in range(10): m = a.select_move(g.state); out.append(m); g.step(m)
        return out
    assert moves(1) == moves(1)

def test_names():
    assert RandomAgent().name == "RandomAgent"

def test_base_agent_select_raises():
    with pytest.raises(NotImplementedError): Agent().select_move(ChessGame().state)

def test_load_agent():
    assert isinstance(load_agent("random"), RandomAgent)
    assert isinstance(load_agent("chessgame.agents:RandomAgent"), RandomAgent)

@pytest.mark.parametrize("spec", ["nope", "no_such_module_xyz:A", "chessgame.agents:Missing", "chessgame.game:IllegalMoveError"])
def test_load_agent_bad_spec(spec):
    with pytest.raises(ValueError): load_agent(spec)

def test_name_can_be_set_in_subclass_init():
    class Named(RandomAgent):
        def __init__(self): super().__init__(); self.name = "Bob"
    assert Named().name == "Bob" and RandomAgent().name == "RandomAgent"
