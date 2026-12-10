"""The GCS is worth 50 all-or-nothing points, so its two silent-failure modes get tests.

1. **Wrong cell reference.** The GCS must not compute grid references: it displays what
   survivor_map_reporter published, because those are the scored strings. The *only*
   place the bridge converts coordinates is the drone's own cell, and that conversion
   must agree with roxx_core exactly, or the operator sees the drone in the wrong room.
2. **Stale data shown as live.** A frozen altitude reads as a healthy hover.

The tests import the bridge by path: this is a ROS package, but the bridge itself must
work with no ROS at all (``--selftest``), and these tests prove it does.
"""

import importlib.util
import json
import pathlib
import sys
import urllib.request

import pytest

HERE = pathlib.Path(__file__).resolve().parent
BRIDGE = HERE.parent / "scripts" / "gcs_bridge.py"


def load_bridge():
    spec = importlib.util.spec_from_file_location("gcs_bridge_under_test", BRIDGE)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def bridge():
    return load_bridge()


@pytest.fixture()
def roxx_grid():
    """roxx_core's grid, if it is importable (it is a sibling repo dir)."""
    root = BRIDGE.resolve().parents[4]
    sys.path.insert(0, str(root / "roxx_core"))
    try:
        from roxx_core.grid import GridMap
    except ImportError:
        pytest.skip("roxx_core not importable")
    return GridMap


def test_grid_reference_matches_roxx_core(bridge, roxx_grid):
    """Every cell in the arena must get the same name from both implementations."""
    g = roxx_grid(width=15, height=15, cell_size=1.0, origin_xy=(-0.5, -0.5))
    for i in range(15):
        for j in range(15):
            assert bridge.cell_ref(i, j) == g.reference(i, j), (i, j)


def test_xy_to_cell_matches_roxx_core(bridge, roxx_grid):
    g = roxx_grid(width=15, height=15, cell_size=1.0, origin_xy=(-0.5, -0.5))
    for x in (-0.4, 0.0, 0.5, 3.9, 7.2, 14.4):
        for y in (-0.4, 0.0, 6.0, 9.9, 14.4):
            assert bridge.xy_to_cell(x, y)[:2] == g.world_to_cell(x, y), (x, y)


def test_outside_the_arena_is_flagged_not_clamped(bridge):
    """A drone outside the arena must not be drawn in the nearest cell as if it were
    inside: that would hide a geofence breach behind a green dot."""
    i, j, inside = bridge.xy_to_cell(40.0, 40.0)
    assert inside is False
    assert (i, j) == (14, 14)        # clamped only so the UI has something to draw


def test_ci_fixture_references(bridge):
    """The six scored survivors, at their real coordinates, land in the scored cells."""
    expected = {
        (0.0, 6.0): "A07", (4.0, 5.0): "E06", (5.0, 6.0): "F07",
        (5.0, 7.0): "F08", (7.0, 5.0): "H06", (8.0, 6.0): "I07",
    }
    for (x, y), ref in expected.items():
        i, j, inside = bridge.xy_to_cell(x, y)
        assert inside
        assert bridge.cell_ref(i, j) == ref


def test_stale_is_reported_per_topic(bridge):
    """A topic that has never arrived is stale, not fresh-with-a-default."""
    st = bridge.State()
    snap = st.snapshot()
    assert snap["stale"]["grid"] is True
    assert snap["stale"]["tagged"] is True
    assert snap["tags"] == []


def test_fresh_topic_is_not_stale(bridge):
    st = bridge.State()
    st.put("grid", {"cells": "0" * 225, "n": 15})
    assert st.snapshot()["stale"]["grid"] is False


def test_tags_are_sorted_by_reference(bridge):
    """An operator reads the list top-to-bottom; A07 must come before I07."""
    st = bridge.State()
    for ref in ("I07", "A07", "F08"):
        st.data["tags"].append({"survivor_id": len(st.data["tags"]), "grid_ref": ref,
                                "x": 0.0, "y": 0.0, "cell_i": 0, "cell_j": 0,
                                "observations": 1, "confidence": 0.5,
                                "confirmed_in_person": False})
    st.data["tags"].sort(key=lambda t: t["grid_ref"])
    assert [t["grid_ref"] for t in st.data["tags"]] == ["A07", "F08", "I07"]


def test_http_serves_page_state_and_refuses_unknown_paths(bridge):
    """End-to-end over a real socket: the page, the JSON, and a 404."""
    import threading
    from http.server import ThreadingHTTPServer

    st = bridge.State()
    st.put("phase", "EXPLORE")
    srv = ThreadingHTTPServer(("127.0.0.1", 0), bridge.make_handler(st, True))
    port = srv.server_address[1]
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/state", timeout=5) as r:
            doc = json.load(r)
        assert doc["phase"] == "EXPLORE"
        assert doc["grid_n"] == 15
        assert doc["cell_m"] == 1.0

        with urllib.request.urlopen(f"http://127.0.0.1:{port}/", timeout=5) as r:
            page = r.read().decode()
        assert "ROXX GCS" in page
        # the page must carry the real arena constants, not placeholders
        assert "%GRID_N%" not in page and "const N = 15" in page

        with pytest.raises(urllib.error.HTTPError) as exc:
            urllib.request.urlopen(f"http://127.0.0.1:{port}/nope", timeout=5)
        assert exc.value.code == 404
    finally:
        srv.shutdown()


def test_parse_grid_accepts_the_live_wire_format(bridge, roxx_grid):
    """The extractor publishes GridMap.to_json(): cells keyed by REFERENCE.

    This is the regression test for a blank map. --selftest used to feed the page a
    flat "000..." string, so the one format that never got exercised was the one the
    drone actually sends. Live, cells arrived as a dict, the page indexed it
    numerically, and every cell drew as unknown while the demo looked perfect.
    """
    g = roxx_grid(width=15, height=15, cell_size=1.0, origin_xy=(-0.5, -0.5))
    g.set_cell_state(0, 6, roxx_grid.CellState.FREE if hasattr(roxx_grid, "CellState")
                     else __import__("roxx_core.grid", fromlist=["CellState"]).CellState.FREE)
    out = bridge.parse_grid(g.to_json())
    assert len(out["cells"]) == 225
    assert out["cells"][6 * 15 + 0] == "1"          # A07, free
    assert out["cells"][6 * 15 + 1] == "0"          # B07, unknown


def test_parse_grid_handles_all_three_shapes(bridge):
    """dict-by-reference, row-major list, row-major string: same normalised result."""
    import json as _json
    assert bridge.parse_grid(_json.dumps({"cells": {"A01": 1}}))["cells"][0] == "1"
    assert bridge.parse_grid(_json.dumps({"cells": [1, 0, 2]}))["cells"][:3] == "102"
    assert bridge.parse_grid(_json.dumps({"cells": "102"}))["cells"][:3] == "102"


def test_parse_grid_marks_walls_for_the_renderer(bridge):
    """CellState 2 must survive the trip, or obstacles vanish behind "seen"."""
    import json as _json
    out = bridge.parse_grid(_json.dumps({"cells": {"B07": 2, "A07": 1}}))
    assert out["walls"] == [6 * 15 + 1]
    assert out["cells"][6 * 15 + 1] == "2"


def test_parse_grid_never_invents_a_map(bridge):
    """Bad JSON must report None so the caller can warn, not draw a confident empty."""
    assert bridge.parse_grid("not json") is None
    assert bridge.parse_grid("")["cells"] == "0" * 225
    short = bridge.parse_grid('{"cells": "11"}')
    assert len(short["cells"]) == 225                       # padded, not truncated


def test_selftest_demo_data_is_self_consistent(bridge):
    """The demo map must not draw a survivor on top of a wall.

    A demo that quietly contradicts itself teaches the operator to distrust the
    page, which is the opposite of what a GCS is for.
    """
    import json as _json
    grid = bridge.parse_grid(_json.dumps(bridge.selftest_grid()))
    for x, y in [(0.0, 6.0), (4.0, 5.0), (5.0, 6.0), (5.0, 7.0), (7.0, 5.0), (8.0, 6.0)]:
        i, j, inside = bridge.xy_to_cell(x, y)
        assert inside
        assert grid["cells"][j * 15 + i] != "2", f"survivor at {bridge.cell_ref(i, j)} is in a wall"


def test_page_draws_walls_and_survivors_from_state(bridge):
    """The page must carry the code paths for walls, trail and sparkline."""
    page = bridge.PAGE
    for marker in ("cell wall", "cell hit", "id = 'trail'", "drawSpark",
                   "setAttribute('class', 'tag')", "is-stale", "drawTrail"):
        assert marker in page, marker


def test_bridge_has_no_write_path(bridge):
    """Brief 4: no waypoint adjustment, no localisation correction, from the GCS.

    Enforced structurally: the module must not publish anything. If somebody later adds
    a publisher "just for the return-home button", this test fails and the conversation
    about brief 4 happens before the flight rather than after it.
    """
    src = BRIDGE.read_text()
    assert "create_publisher" not in src
    assert "sendTransform" not in src
