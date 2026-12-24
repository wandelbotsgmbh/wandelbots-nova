import textwrap

import pytest
from fastapi.testclient import TestClient

from novax import cli
from novax.novax import Novax


@pytest.fixture
def served(monkeypatch):
    calls = []

    def fake_serve(self, **kwargs):
        calls.append((self._programs_dir, kwargs))

    monkeypatch.setattr(Novax, "serve", fake_serve)
    # Set (not delete) so the environment wins over a developer's .env
    monkeypatch.setenv("BASE_PATH", "")
    monkeypatch.setenv("DEV_RELOAD", "false")
    return calls


def test_serve_defaults(served):
    cli.main(["serve"])

    assert served == [
        ("programs", {"host": "0.0.0.0", "port": 3000, "root_path": "", "static_dir": "static"})
    ]


def test_serve_arguments_and_base_path(served, monkeypatch):
    monkeypatch.setenv("BASE_PATH", "/cell/my-app")

    cli.main(
        [
            "serve",
            "--no-reload",
            "--programs-dir",
            "robot_programs",
            "--host",
            "127.0.0.1",
            "--port",
            "8080",
            "--static-dir",
            "assets",
        ]
    )

    assert served == [
        (
            "robot_programs",
            {
                "host": "127.0.0.1",
                "port": 8080,
                "root_path": "/cell/my-app",
                "static_dir": "assets",
            },
        )
    ]


def test_serve_reload_runs_the_app_factory(tmp_path, monkeypatch):
    import uvicorn

    runs = []
    monkeypatch.setattr(uvicorn, "run", lambda app, **kwargs: runs.append((app, kwargs)))
    # setenv records the variables, so the values cli.main writes are undone after the test
    monkeypatch.setenv("NOVAX_PROGRAMS_DIR", "")
    monkeypatch.setenv("NOVAX_STATIC_DIR", "")
    progs = str(tmp_path)

    cli.main(["serve", "--reload", "--programs-dir", progs, "--static-dir", "assets"])

    app, kwargs = runs[0]
    assert app == "novax.cli:create_app"
    assert kwargs["factory"] is True
    assert kwargs["reload_dirs"] == [progs]
    assert cli.os.environ["NOVAX_PROGRAMS_DIR"] == progs
    assert cli.os.environ["NOVAX_STATIC_DIR"] == "assets"


def test_dev_reload_without_programs_dir_fails_clearly(served, tmp_path, monkeypatch):
    monkeypatch.setenv("DEV_RELOAD", "true")

    with pytest.raises(SystemExit):
        cli.main(["serve", "--programs-dir", str(tmp_path / "missing")])


def test_invalid_dev_reload_only_matters_without_a_flag(served, monkeypatch):
    monkeypatch.setenv("DEV_RELOAD", "on-change")

    cli.main(["serve", "--no-reload"])
    assert len(served) == 1

    with pytest.raises(SystemExit):
        cli.main(["serve"])


def test_created_app_serves_programs_and_app_icon(tmp_path, monkeypatch):
    programs = tmp_path / "programs"
    programs.mkdir()
    (programs / "hello.py").write_text(
        textwrap.dedent(
            """
            import nova

            @nova.program(id="cli_hello")
            async def hello(ctx: nova.ProgramContext):
                pass
            """
        )
    )
    static = tmp_path / "static"
    static.mkdir()
    (static / "app_icon.png").write_bytes(b"\x89PNG icon")
    monkeypatch.setenv("NOVAX_PROGRAMS_DIR", str(programs))
    monkeypatch.setenv("NOVAX_STATIC_DIR", str(static))
    monkeypatch.setenv("BASE_PATH", "/cell/my-app")

    app = cli.create_app()

    assert app.root_path == "/cell/my-app"
    client = TestClient(app)
    assert "cli_hello" in [p["program"] for p in client.get("/programs").json()]
    assert client.get("/app_icon.png").content == b"\x89PNG icon"


def test_build_app_twice_returns_the_same_app():
    novax = Novax()

    app = novax.build_app()

    assert novax.build_app() is app
    assert len(app.user_middleware) == 1
