"""Pure helpers of amr_mission_control/launcher_server.py. Runs without ROS."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import launcher_server as ls  # noqa: E402


def _pgm(w, h, header=None):
    head = header if header is not None else f"P5\n{w} {h}\n255\n".encode()
    return head + bytes(w * h)


def test_pgm_header_plain():
    data = _pgm(3, 2)
    w, h, maxval, off = ls._pgm_header(data)
    assert (w, h, maxval) == (3, 2, 255)
    assert len(data) - off == 6


def test_pgm_header_comments():
    data = _pgm(4, 1, b"P5\n# CREATOR: map_saver.cpp 0.050 m/pix\n4 1\n# c2\n255\n")
    w, h, maxval, off = ls._pgm_header(data)
    assert (w, h, maxval) == (4, 1, 255)
    assert len(data) - off == 4


@pytest.mark.parametrize("data", [
    b"", b"P5", b"P5\n", b"P5\n12", b"P5\n12 3", b"P5\n12 3\n255",   # truncated: used to loop forever
    b"P5\n# only a comment", b"P2\n1 1\n255\n0", b"P55 1 1 255\n\0",
    b"P5\n-1 1\n255\n\0", b"P5\n0 1\n255\n", b"P5\n1 1\n0\n\0", b"P5\n1_0 1\n255\n",
    b"P5\nab 1\n255\n\0",
])
def test_pgm_header_rejects_malformed(data):
    with pytest.raises(ls.ApiError) as e:
        ls._pgm_header(data)
    assert e.value.code == 400


@pytest.mark.parametrize("name,ok", [
    ("Hang1", True), ("a", True), ("A-b_c9", True), ("x" * 40, True),
    ("", False), ("x" * 41, False), ("-a", False), ("_a", False), ("a b", False),
    ("a/b", False), ("..", False), ("a.b", False), ("abc\n", False), ("a;rm", False),
])
def test_check_name(name, ok):
    if ok:
        ls._check_name(name)
    else:
        with pytest.raises(ls.ApiError):
            ls._check_name(name)


@pytest.mark.parametrize("rid,ok", [
    ("AMR-03", True), (" AMR-03 ", True), ("a" * 16, True),
    ("", False), ("-AMR", False), ("a" * 17, False), ("AMR_03", False), ("AMR 03", False),
])
def test_check_robot_id(rid, ok):
    if ok:
        assert ls._check_robot_id(rid) == rid.strip()
    else:
        with pytest.raises(ls.ApiError):
            ls._check_robot_id(rid)


def test_ros_env_carries_the_robot_domain(monkeypatch):
    monkeypatch.setattr(ls, "_robot", lambda: {"domain_id": 7})
    assert ls._ros_env(A="1")["ROS_DOMAIN_ID"] == "7"


@pytest.mark.parametrize("result,ok", [(0, True), (255, False)])
def test_save_map_checks_the_pose_graph_result(tmp_path, monkeypatch, result, ok):
    class Done:
        returncode, stderr = 0, ""
        stdout = f"response:\nslam_toolbox.srv.SerializePoseGraph_Response(result={result})\n"

    seen = []

    def run(cmd, **kw):
        seen.append(kw["env"].get("ROS_DOMAIN_ID"))
        for e in (".yaml", ".pgm", ".posegraph", ".data"):   # an older copy is there when overwriting
            (tmp_path / ("m" + e)).write_text("x")
        return Done()

    monkeypatch.setattr(ls, "MAPS_DIR", str(tmp_path))
    monkeypatch.setattr(ls, "_robot", lambda: {"domain_id": 7})
    monkeypatch.setattr(ls, "_is_running", lambda: True)
    monkeypatch.setitem(ls._proc, "mode", "mapping")
    monkeypatch.setattr(ls, "_map_info", lambda name: {"name": name})
    monkeypatch.setattr(ls.subprocess, "run", run)
    if ok:
        assert ls._save_map("m", True) == {"name": "m"}
        assert seen == ["7", "7"]
    else:
        with pytest.raises(ls.ApiError) as e:
            ls._save_map("m", True)
        assert e.value.code == 500


@pytest.mark.parametrize("orphans", [False, True])
def test_watch_stops_what_a_dead_shell_left(monkeypatch, orphans):
    class Shell:
        pid = 4321

        def wait(self):
            return -9

    shell, killed = Shell(), []
    monkeypatch.setattr(ls, "_group_alive", lambda pgid: orphans)
    monkeypatch.setattr(ls, "_kill_group", lambda p: killed.append((p, ls._proc["stopping"])))
    for k, v in {"popen": shell, "mode": "mapping", "stopping": False}.items():
        monkeypatch.setitem(ls._proc, k, v)
    for k in ("code", "at", "mode"):
        monkeypatch.setitem(ls._last_exit, k, None)
    ls._watch(shell)
    assert killed == ([(shell, True)] if orphans else [])
    assert ls._proc["popen"] is None and ls._proc["stopping"] is False
    assert (ls._last_exit["code"], ls._last_exit["mode"]) == (-9, "mapping")


@pytest.mark.parametrize("trash_id", ["", ".", "..", "a", "a/b__1", "a__1/..", "../a__1"])
def test_restore_rejects_bad_trash_ids(tmp_path, monkeypatch, trash_id):
    (tmp_path / "trash" / "old__1").mkdir(parents=True)
    monkeypatch.setattr(ls, "TRASH_DIR", str(tmp_path / "trash"))
    monkeypatch.setattr(ls, "MAPS_DIR", str(tmp_path / "maps"))
    with pytest.raises(ls.ApiError) as e:
        ls._restore(trash_id)
    assert e.value.code == 400
    assert (tmp_path / "trash" / "old__1").is_dir()


@pytest.mark.parametrize("header", ["-1", "abc", "1.5"])
def test_bad_content_length(header):
    h = ls.Handler.__new__(ls.Handler)
    h.headers = {"Content-Length": header}
    with pytest.raises(ls.ApiError) as e:
        h._length()
    assert e.value.code == 400
