"""malloc.tune_malloc: a no-op off Linux glibc and when turned off; ENV_LINES match its values."""

import platform

import pytest

from ramms_ui_tools import malloc


@pytest.fixture
def fresh(monkeypatch):
    monkeypatch.setattr(malloc, "_done", None)
    yield
    malloc._done = None


def test_it_does_nothing_off_linux(fresh, monkeypatch):
    monkeypatch.setattr(platform, "system", lambda: "Darwin")
    monkeypatch.delenv("RAMMS_UI_TUNE_MALLOC", raising=False)
    assert malloc.tune_malloc() is False


def test_it_can_be_turned_off(fresh, monkeypatch):
    monkeypatch.setenv("RAMMS_UI_TUNE_MALLOC", "0")
    assert malloc.tune_malloc() is False


def test_the_first_result_is_kept(fresh, monkeypatch):
    monkeypatch.setenv("RAMMS_UI_TUNE_MALLOC", "0")
    assert malloc.tune_malloc() is False
    monkeypatch.delenv("RAMMS_UI_TUNE_MALLOC")
    assert malloc.tune_malloc() is False


@pytest.mark.skipif(
    platform.system() != "Linux" or platform.libc_ver()[0] != "glibc", reason="glibc only"
)
def test_glibc_takes_the_values(fresh, monkeypatch):
    monkeypatch.delenv("RAMMS_UI_TUNE_MALLOC", raising=False)
    assert malloc.tune_malloc() is True


def test_the_env_lines_are_the_values():
    env = dict(kv.split("=") for kv in malloc.ENV_LINES.split())
    assert env == {
        "MALLOC_MMAP_THRESHOLD_": str(malloc.MMAP_THRESHOLD),
        "MALLOC_TRIM_THRESHOLD_": str(malloc.TRIM_THRESHOLD),
        "MALLOC_TOP_PAD_": str(malloc.TOP_PAD),
    }
    assert malloc.MMAP_THRESHOLD == 33554432
