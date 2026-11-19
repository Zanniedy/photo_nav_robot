"""建图时记录点：/api/mapping/points 记当前位姿，保存地图时合并进新地图的点位"""
import os
import pytest
from fastapi.testclient import TestClient
import annot_store, auth, main, maps, process_mgr, runtime
from fakes import FakeNav, make_map
from task_runner import RunnerConfig

SAVE_OK = {"rc": 0, "output": "SaveMap_Response(result=0)", "timed_out": False}


@pytest.fixture
def env(clean, monkeypatch):
    running = {"base", "slam"}
    monkeypatch.setattr(process_mgr, "is_running", lambda n: n in running)
    monkeypatch.setattr(process_mgr, "start", lambda name, cmd: running.add(name))
    monkeypatch.setattr(process_mgr, "stop", lambda name: running.discard(name))
    monkeypatch.setattr(process_mgr, "run_once", lambda args, timeout=10.0: SAVE_OK)
    nav = FakeNav()
    runtime.install(nav, RunnerConfig())
    c = TestClient(main.app)
    c.post("/api/auth/login", json={"username": auth.AUTH_USER, "password": auth.AUTH_PASSWORD})
    return c, nav, running


def test_record_uses_current_pose_and_auto_names(env):
    c, nav, _ = env
    nav.robot_pose = (1.5, -2.0, 0.7)
    a = c.post("/api/mapping/points", json={}).json()
    assert (a["name"], a["x"], a["y"], a["yaw"]) == ("点1", 1.5, -2.0, 0.7)
    b = c.post("/api/mapping/points", json={"name": "门口", "note": "大门"}).json()
    assert b["name"] == "门口" and b["note"] == "大门"
    assert c.post("/api/mapping/points", json={}).json()["name"] == "点2"
    names = [p["name"] for p in c.get("/api/mapping/points").json()["points"]]
    assert names == ["点1", "门口", "点2"]


def test_record_errors(env):
    c, nav, running = env
    c.post("/api/mapping/points", json={"name": "A"})
    assert c.post("/api/mapping/points", json={"name": "A"}).status_code == 400   # 重名
    nav.robot_pose = None
    assert c.post("/api/mapping/points", json={}).status_code == 503
    running.discard("slam")
    assert c.post("/api/mapping/points", json={}).status_code == 409


def test_delete_recorded_point(env):
    c, _, _ = env
    p = c.post("/api/mapping/points", json={}).json()
    assert c.delete(f"/api/mapping/points/{p['id']}").status_code == 200
    assert c.delete(f"/api/mapping/points/{p['id']}").status_code == 404
    assert c.get("/api/mapping/points").json()["points"] == []


def test_save_merges_points_into_new_map(env):
    c, nav, _ = env
    nav.robot_pose = (1.0, 2.0, 0.5)
    c.post("/api/mapping/points", json={"name": "门口"})
    r = c.post("/api/mapping/save", json={"name": "office"}).json()
    assert r["ok"] and r["points"] == 1 and r["points_error"] is None
    map_id = os.path.abspath(maps.save_prefix("office") + ".yaml")
    pts = annot_store.list_points(map_id)
    assert [(p["name"], p["x"], p["y"], p["yaw"]) for p in pts] == [("门口", 1.0, 2.0, 0.5)]
    # 草稿还在：再存一次同名地图，坐标更新、不重复
    nav.robot_pose = (3.0, 4.0, 0.0)
    c.post("/api/mapping/points", json={"name": "厨房"})
    c.post("/api/mapping/save", json={"name": "office"})
    assert sorted(p["name"] for p in annot_store.list_points(map_id)) == ["厨房", "门口"]


def test_save_keeps_existing_points_and_overwrites_same_name(env):
    c, nav, _ = env
    y = make_map("office")
    keep = annot_store.create_point(y, "老点", 9, 9)
    old = annot_store.create_point(y, "门口", 0, 0)
    nav.robot_pose = (1.0, 1.0, 0.0)
    c.post("/api/mapping/points", json={"name": "门口"})
    c.post("/api/mapping/save", json={"name": "office"})
    pts = {p["name"]: p for p in annot_store.list_points(os.path.abspath(y))}
    assert pts["老点"] == keep
    assert pts["门口"]["id"] == old["id"] and (pts["门口"]["x"], pts["门口"]["y"]) == (1.0, 1.0)


def test_mapping_start_clears_draft(env):
    c, _, running = env
    c.post("/api/mapping/points", json={})
    running.discard("slam")
    assert c.post("/api/mapping/start").status_code == 200
    assert c.get("/api/mapping/points").json()["points"] == []
