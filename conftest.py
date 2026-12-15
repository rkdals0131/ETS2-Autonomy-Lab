"""Save local pytest results unless the caller already chose an XML destination."""
from pathlib import Path
import pytest


@pytest.hookimpl(tryfirst=True)
def pytest_configure(config):
    if config.option.collectonly or getattr(config.option, 'xmlpath', None) or hasattr(config, 'workerinput'):
        return
    from tools.run_history import filename
    report = filename('pytest', '.xml')
    config.option.xmlpath = str(report.with_suffix('.pending'))
    config._local_report = report


def pytest_unconfigure(config):
    report = getattr(config, '_local_report', None)
    if report:
        pending = Path(config.option.xmlpath)
        if pending.is_file():
            pending.replace(report)
