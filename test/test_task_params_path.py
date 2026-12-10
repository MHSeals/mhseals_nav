"""run_task --params finds the package's file wherever it starts (the help's examples)."""
from pathlib import Path

from mhseals_nav.tasks.params import config_path, load_params, resolve
import pytest


def test_package_relative_from_elsewhere(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    assert resolve('config/tasks/mission_2026.yaml') == config_path('mission_2026.yaml')
    assert 'nav_channel' in load_params('mission', 'config/tasks/mission_2026.yaml')['tasks']


def test_bare_name_and_local_file(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    assert resolve('mission_2026.yaml') == config_path('mission_2026.yaml')
    Path('mine.yaml').write_text('mark: red_buoy\n')
    assert resolve('mine.yaml') == 'mine.yaml'     # a file here wins


def test_missing_names_where_it_looked(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    with pytest.raises(FileNotFoundError, match='config/tasks'):
        resolve('config/tasks/nope.yaml')
